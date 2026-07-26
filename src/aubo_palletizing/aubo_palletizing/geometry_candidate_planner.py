"""Deterministic single-layer pick-order and placement candidate planner.

The planner owns all continuous geometry.  It jointly explores which remaining
SKU to pick next and where to place it, then exposes only globally near-optimal
placements for the selected SKU to the VLM.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import hashlib
import json
import math
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple


YAW_0 = 0.0
YAW_90 = math.pi / 2


@dataclass(frozen=True)
class Rect:
    """Axis-aligned occupied rectangle in world XY."""

    box_id: str
    x_lo: float
    x_hi: float
    y_lo: float
    y_hi: float
    yaw: float
    length: float
    width: float

    @property
    def x(self) -> float:
        return (self.x_lo + self.x_hi) / 2

    @property
    def y(self) -> float:
        return (self.y_lo + self.y_hi) / 2

    @property
    def eff_length(self) -> float:
        return self.x_hi - self.x_lo

    @property
    def eff_width(self) -> float:
        return self.y_hi - self.y_lo

    @property
    def area(self) -> float:
        return self.eff_length * self.eff_width


@dataclass
class SearchAction:
    pick_id: str
    x: float
    y: float
    yaw: float
    length: float
    width: float
    contact_length: float = 0.0
    contact_edges: Tuple[str, ...] = field(default_factory=tuple)
    pick_motion_cost: float = 0.0

    def as_dict(self) -> Dict[str, Any]:
        return {
            'pick_id': self.pick_id,
            'x': round(self.x, 6),
            'y': round(self.y, 6),
            'yaw': round(self.yaw, 6),
            'length': self.length,
            'width': self.width,
        }


@dataclass
class EvaluatedRoot:
    action: SearchAction
    completion: List[SearchAction]
    final_bbox_area: float
    final_compactness: float
    anchor_gap: float
    boundary_coverage: float
    bbox_unused_area: float
    final_bbox_width: float
    final_bbox_height: float
    total_motion_cost: float
    score: Tuple[Any, ...]


class SingleLayerCandidatePlanner:
    """Joint dynamic pick-order and single-layer placement planner."""

    SCHEMA_VERSION = 'topk_candidate_v1'

    def __init__(
        self,
        safe_gap: float = 0.004,
        contact_tolerance: float = 0.006,
        top_k: int = 8,
        near_optimal_area_ratio: float = 1.03,
        pick_order_geometry_tie_ratio: float = 1.01,
        beam_width: int = 160,
        max_candidates_per_item: int = 28,
        max_search_nodes: int = 350000,
        pick_workspace_radius: float = 0.88,
    ) -> None:
        self.safe_gap = float(safe_gap)
        self.contact_tolerance = float(contact_tolerance)
        self.top_k = max(1, int(top_k))
        self.near_optimal_area_ratio = max(
            1.0, float(near_optimal_area_ratio))
        self.pick_order_geometry_tie_ratio = max(
            1.0, float(pick_order_geometry_tie_ratio))
        self.beam_width = max(10, int(beam_width))
        self.max_candidates_per_item = max(
            4, int(max_candidates_per_item))
        self.max_search_nodes = max(1000, int(max_search_nodes))
        self.pick_workspace_radius = float(pick_workspace_radius)
        self.last_search_nodes = 0
        self.last_search_truncated = False

    def plan(
        self,
        placed: Sequence[Dict[str, Any]],
        remaining: Sequence[Dict[str, Any]],
        place_area: Dict[str, Any],
        selected_pick_id: Optional[str] = None,
        request_id: Optional[str] = None,
        excluded_root_ids: Optional[Iterable[str]] = None,
    ) -> Dict[str, Any]:
        """Return a deterministic CandidateSet JSON-compatible dictionary.

        When ``selected_pick_id`` is None, all currently reachable remaining
        SKUs compete and the planner dynamically selects the next pick.  When
        it is supplied (after PRE_GRASP), only placements for that already
        locked pick are returned, while future pick order remains optimized.
        """
        if not remaining:
            raise ValueError('remaining must not be empty')

        bounds = self._area_bounds(place_area)
        fixed = [self._placed_to_rect(p) for p in placed]
        items = [dict(r) for r in remaining]
        by_id = {str(r.get('id')): r for r in items}
        if selected_pick_id is not None and selected_pick_id not in by_id:
            raise ValueError(
                f'selected_pick_id={selected_pick_id!r} not in remaining')

        excluded = set(excluded_root_ids or [])
        eligible = [
            item for item in items
            if self._pick_workspace_reachable(item) and
            item.get('id') not in excluded
        ]
        if selected_pick_id is not None:
            eligible = [
                item for item in eligible
                if item.get('id') == selected_pick_id]
        if not eligible:
            raise RuntimeError('no workspace-reachable remaining SKU')

        self.last_search_nodes = 0
        self.last_search_truncated = False
        roots: List[Tuple[SearchAction, Rect]] = []
        anchor_required = not fixed
        for item in eligible:
            generated = self._enumerate_item_candidates(
                item, fixed, bounds, anchor_required=anchor_required)
            roots.extend(generated[:self.max_candidates_per_item])
        if not roots:
            raise RuntimeError('no legal root placement candidate')

        evaluated: List[EvaluatedRoot] = []
        for root_action, root_rect in roots:
            left = [r for r in items if r.get('id') != root_action.pick_id]
            root_motion = self._motion_cost(
                root_action, by_id[root_action.pick_id], None)
            root_action.pick_motion_cost = root_motion
            completion = self._best_completion(
                fixed + [root_rect], left, bounds,
                [root_action], root_motion)
            if completion is None:
                continue
            actions, final_rects, motion_cost = completion
            evaluated.append(self._evaluate_root(
                root_action, actions, final_rects, bounds, motion_cost))

        if not evaluated:
            raise RuntimeError(
                'no root candidate permits a complete single-layer layout')

        evaluated.sort(key=lambda e: e.score)
        if selected_pick_id is None:
            selected_pick_id = self._select_pick_group(evaluated)
        selected = [
            e for e in evaluated
            if e.action.pick_id == selected_pick_id]
        if not selected:
            raise RuntimeError(
                f'no complete layout for selected pick {selected_pick_id}')
        selected.sort(key=lambda e: e.score)

        best_area = selected[0].final_bbox_area
        near = [
            e for e in selected
            if e.final_bbox_area <= (
                best_area * self.near_optimal_area_ratio + 1e-12)
        ]
        near = self._diversify(near)[:self.top_k]

        state_hash = self._state_hash(
            placed, remaining, place_area, selected_pick_id)
        rid = request_id or f'step_{len(placed) + 1:02d}_{state_hash[:8]}'
        candidates = []
        for index, entry in enumerate(near, start=1):
            cid = f'c{index:02d}'
            candidates.append(self._candidate_dict(
                cid, rid, state_hash, place_area, entry))

        return {
            'schema_version': self.SCHEMA_VERSION,
            'request_id': rid,
            'plan_revision': len(placed) + 1,
            'state_hash': state_hash,
            'selected_pick_id': selected_pick_id,
            'geometry_best_candidate_id': candidates[0]['candidate_id'],
            'search_nodes': self.last_search_nodes,
            'search_truncated': self.last_search_truncated,
            'candidate_count': len(candidates),
            'candidates': candidates,
        }

    def _best_completion(
        self,
        rectangles: List[Rect],
        left: List[Dict[str, Any]],
        bounds: Tuple[float, float, float, float],
        sequence: List[SearchAction],
        motion_cost: float,
    ) -> Optional[Tuple[List[SearchAction], List[Rect], float]]:
        """Beam-search the remaining dynamic pick order and placements."""
        states = [(rectangles, left, sequence, motion_cost)]
        while states and states[0][1]:
            expanded = []
            for rects, remaining, actions, cost in states:
                previous_xy = (
                    (actions[-1].x, actions[-1].y) if actions else None)
                for item in remaining:
                    if not self._pick_workspace_reachable(item):
                        continue
                    generated = self._enumerate_item_candidates(
                        item, rects, bounds, anchor_required=False)
                    for action, rect in generated[:self.max_candidates_per_item]:
                        self.last_search_nodes += 1
                        if self.last_search_nodes > self.max_search_nodes:
                            self.last_search_truncated = True
                            break
                        step_cost = self._motion_cost(
                            action, item, previous_xy)
                        action.pick_motion_cost = step_cost
                        rest = [r for r in remaining if r is not item]
                        expanded.append((
                            rects + [rect], rest, actions + [action],
                            cost + step_cost))
                    if self.last_search_truncated:
                        break
                if self.last_search_truncated:
                    break
            if not expanded:
                return None
            dedup: Dict[Tuple[Any, ...], Tuple[Any, ...]] = {}
            for state in expanded:
                signature = self._state_signature(state[0], state[1])
                current = dedup.get(signature)
                if current is None or self._partial_score(state) < \
                        self._partial_score(current):
                    dedup[signature] = state
            states = sorted(
                dedup.values(), key=self._partial_score)[:self.beam_width]

        complete = [s for s in states if not s[1]]
        if not complete:
            return None
        best = min(complete, key=self._complete_state_score)
        return best[2], best[0], best[3]

    def _enumerate_item_candidates(
        self,
        item: Dict[str, Any],
        placed: Sequence[Rect],
        bounds: Tuple[float, float, float, float],
        anchor_required: bool,
    ) -> List[Tuple[SearchAction, Rect]]:
        x_min, x_max, y_min, y_max = bounds
        box_id = str(item.get('id'))
        length = float(item.get('length', 0.06))
        width = float(item.get('width', 0.06))
        orientations = [(YAW_0, length, width)]
        if abs(length - width) > 1e-9:
            orientations.append((YAW_90, width, length))

        result: List[Tuple[SearchAction, Rect]] = []
        for yaw, eff_l, eff_w in orientations:
            if anchor_required:
                x_values = {x_min}
                y_values = {y_min}
            else:
                x_values = {x_min, x_max - eff_l}
                y_values = {y_min, y_max - eff_w}
                for other in placed:
                    x_values.update({
                        other.x_lo,
                        other.x_hi - eff_l,
                        other.x_hi + self.safe_gap,
                        other.x_lo - eff_l - self.safe_gap,
                    })
                    y_values.update({
                        other.y_lo,
                        other.y_hi - eff_w,
                        other.y_hi + self.safe_gap,
                        other.y_lo - eff_w - self.safe_gap,
                    })

            for x_lo in sorted({round(v, 6) for v in x_values}):
                for y_lo in sorted({round(v, 6) for v in y_values}):
                    rect = Rect(
                        box_id=box_id,
                        x_lo=x_lo, x_hi=x_lo + eff_l,
                        y_lo=y_lo, y_hi=y_lo + eff_w,
                        yaw=yaw, length=length, width=width)
                    if not self._in_bounds(rect, bounds):
                        continue
                    if self._overlaps(rect, placed):
                        continue
                    edges, contact_length = self._contacts(
                        rect, placed, bounds)
                    if placed and not any(e.startswith('box:') for e in edges):
                        continue
                    action = SearchAction(
                        pick_id=box_id,
                        x=rect.x, y=rect.y, yaw=yaw,
                        length=length, width=width,
                        contact_length=contact_length,
                        contact_edges=tuple(edges))
                    result.append((action, rect))

        result.sort(key=lambda pair: self._root_partial_score(
            pair[1], placed, bounds, pair[0]))
        unique: Dict[Tuple[int, int, int], Tuple[SearchAction, Rect]] = {}
        for action, rect in result:
            key = (
                round(action.x * 1000), round(action.y * 1000),
                1 if abs(action.yaw - YAW_90) < 1e-3 else 0)
            unique.setdefault(key, (action, rect))
        return list(unique.values())

    def _pick_workspace_reachable(self, item: Dict[str, Any]) -> bool:
        px = item.get('pick_x')
        py = item.get('pick_y')
        if px is None or py is None:
            return True
        px = float(px)
        py = float(py)
        if abs(px) < 0.01 and abs(py) < 0.01:
            return False
        return math.hypot(px, py) <= self.pick_workspace_radius

    def _motion_cost(
        self,
        action: SearchAction,
        item: Dict[str, Any],
        previous_xy: Optional[Tuple[float, float]],
    ) -> float:
        px = float(item.get('pick_x', action.x))
        py = float(item.get('pick_y', action.y))
        start = previous_xy or (0.45, -0.10)
        return (
            math.hypot(px - start[0], py - start[1]) +
            math.hypot(action.x - px, action.y - py))

    def _evaluate_root(
        self,
        root: SearchAction,
        actions: List[SearchAction],
        rectangles: List[Rect],
        bounds: Tuple[float, float, float, float],
        motion_cost: float,
    ) -> EvaluatedRoot:
        bx0, bx1, by0, by1 = self._bbox(rectangles)
        bw, bh = bx1 - bx0, by1 - by0
        bbox_area = bw * bh
        material = sum(r.area for r in rectangles)
        compactness = material / max(bbox_area, 1e-12)
        x_min, _, y_min, _ = bounds
        anchor_gap = max(0.0, bx0 - x_min) + max(0.0, by0 - y_min)
        coverage = self._boundary_coverage(rectangles, bounds)
        unused = max(0.0, bbox_area - material)
        score = (
            round(bbox_area, 12),
            round(anchor_gap, 12),
            round(unused, 12),
            round(max(bw, bh), 12),
            round(bw + bh, 12),
            -round(coverage, 12),
            -round(root.contact_length, 12),
            round(motion_cost, 12),
            root.pick_id,
            round(root.yaw, 6),
            round(root.x, 6),
            round(root.y, 6),
        )
        return EvaluatedRoot(
            action=root,
            completion=list(actions),
            final_bbox_area=bbox_area,
            final_compactness=compactness,
            anchor_gap=anchor_gap,
            boundary_coverage=coverage,
            bbox_unused_area=unused,
            final_bbox_width=bw,
            final_bbox_height=bh,
            total_motion_cost=motion_cost,
            score=score)

    def _select_pick_group(self, evaluated: Sequence[EvaluatedRoot]) -> str:
        best_by_pick: Dict[str, EvaluatedRoot] = {}
        for entry in evaluated:
            current = best_by_pick.get(entry.action.pick_id)
            if current is None or entry.score < current.score:
                best_by_pick[entry.action.pick_id] = entry
        global_best_area = min(
            e.final_bbox_area for e in best_by_pick.values())
        eligible = [
            e for e in best_by_pick.values()
            if e.final_bbox_area <= (
                global_best_area * self.pick_order_geometry_tie_ratio + 1e-12)
        ]
        chosen = min(
            eligible,
            key=lambda e: (
                -round(e.action.length * e.action.width, 12),
                round(e.total_motion_cost, 12), e.score,
                e.action.pick_id))
        return chosen.action.pick_id

    def _candidate_dict(
        self,
        candidate_id: str,
        request_id: str,
        state_hash: str,
        place_area: Dict[str, Any],
        entry: EvaluatedRoot,
    ) -> Dict[str, Any]:
        action = entry.action
        return {
            'candidate_id': candidate_id,
            'request_id': request_id,
            'state_hash': state_hash,
            'pick_id': action.pick_id,
            'x': round(action.x, 4),
            'y': round(action.y, 4),
            'z': float(place_area.get('z', 0.03)),
            'yaw': round(action.yaw, 4),
            'contact_edges': list(action.contact_edges),
            'contact_length_mm': round(action.contact_length * 1000, 1),
            'predicted_final_bbox_area': round(
                entry.final_bbox_area, 8),
            'predicted_final_bbox_size': [
                round(entry.final_bbox_width, 4),
                round(entry.final_bbox_height, 4),
            ],
            'predicted_final_compactness': round(
                entry.final_compactness, 6),
            'anchor_gap_mm': round(entry.anchor_gap * 1000, 1),
            'anchored_boundary_coverage_mm': round(
                entry.boundary_coverage * 1000, 1),
            'bbox_unused_area': round(entry.bbox_unused_area, 8),
            'motion_cost': round(entry.total_motion_cost, 6),
            'predicted_pick_order': [
                a.pick_id for a in entry.completion],
            'completion_plan': [a.as_dict() for a in entry.completion],
        }

    def _diversify(
        self, entries: Sequence[EvaluatedRoot]
    ) -> List[EvaluatedRoot]:
        result = []
        for entry in entries:
            duplicate = False
            for kept in result:
                same_yaw = abs(
                    entry.action.yaw - kept.action.yaw) < 1e-3
                close = math.hypot(
                    entry.action.x - kept.action.x,
                    entry.action.y - kept.action.y) < 0.01
                if same_yaw and close:
                    duplicate = True
                    break
            if not duplicate:
                result.append(entry)
        return result

    def _partial_score(self, state: Tuple[Any, ...]) -> Tuple[Any, ...]:
        rects, left, _, motion = state
        bx0, bx1, by0, by1 = self._bbox(rects)
        area = (bx1 - bx0) * (by1 - by0)
        material = sum(r.area for r in rects)
        return (
            round(max(0.0, area - material), 10),
            -round(material, 10),
            round(area, 10),
            len(left),
            round(max(bx1 - bx0, by1 - by0), 10),
            round(motion, 10),
        )

    def _complete_state_score(self, state: Tuple[Any, ...]) -> Tuple[Any, ...]:
        rects, _, _, motion = state
        bx0, bx1, by0, by1 = self._bbox(rects)
        bw, bh = bx1 - bx0, by1 - by0
        return (
            round(bw * bh, 12),
            round(max(bw, bh), 12),
            round(bw + bh, 12),
            round(motion, 12),
        )

    def _root_partial_score(
        self,
        rect: Rect,
        placed: Sequence[Rect],
        bounds: Tuple[float, float, float, float],
        action: SearchAction,
    ) -> Tuple[Any, ...]:
        rects = list(placed) + [rect]
        bx0, bx1, by0, by1 = self._bbox(rects)
        area = (bx1 - bx0) * (by1 - by0)
        material = sum(r.area for r in rects)
        x_min, _, y_min, _ = bounds
        return (
            round(area, 10),
            round(max(0.0, area - material), 10),
            round((bx0 - x_min) + (by0 - y_min), 10),
            -round(action.contact_length, 10),
            action.pick_id,
            round(action.yaw, 6),
            round(action.x, 6),
            round(action.y, 6),
        )

    def _state_signature(
        self,
        rectangles: Sequence[Rect],
        left: Sequence[Dict[str, Any]],
    ) -> Tuple[Any, ...]:
        geom = tuple(sorted(
            (r.box_id, round(r.x_lo, 4), round(r.y_lo, 4),
             round(r.yaw, 3)) for r in rectangles))
        ids = tuple(sorted(str(r.get('id')) for r in left))
        return geom + (ids,)

    def _contacts(
        self,
        rect: Rect,
        placed: Sequence[Rect],
        bounds: Tuple[float, float, float, float],
    ) -> Tuple[List[str], float]:
        edges: List[str] = []
        length = 0.0
        tol = self.contact_tolerance
        for other in placed:
            y_overlap = max(
                0.0, min(rect.y_hi, other.y_hi) -
                max(rect.y_lo, other.y_lo))
            x_overlap = max(
                0.0, min(rect.x_hi, other.x_hi) -
                max(rect.x_lo, other.x_lo))
            if y_overlap > 1e-6 and (
                    abs(rect.x_lo - other.x_hi - self.safe_gap) <= tol or
                    abs(other.x_lo - rect.x_hi - self.safe_gap) <= tol):
                edges.append(f'box:{other.box_id}:vertical')
                length += y_overlap
            if x_overlap > 1e-6 and (
                    abs(rect.y_lo - other.y_hi - self.safe_gap) <= tol or
                    abs(other.y_lo - rect.y_hi - self.safe_gap) <= tol):
                edges.append(f'box:{other.box_id}:horizontal')
                length += x_overlap
        x_min, x_max, y_min, y_max = bounds
        if abs(rect.x_lo - x_min) <= tol:
            edges.append('area:left')
        if abs(rect.x_hi - x_max) <= tol:
            edges.append('area:right')
        if abs(rect.y_lo - y_min) <= tol:
            edges.append('area:bottom')
        if abs(rect.y_hi - y_max) <= tol:
            edges.append('area:top')
        return edges, length

    def _overlaps(self, rect: Rect, placed: Sequence[Rect]) -> bool:
        tol = 1e-7
        for other in placed:
            separated = (
                rect.x_hi + self.safe_gap <= other.x_lo + tol or
                other.x_hi + self.safe_gap <= rect.x_lo + tol or
                rect.y_hi + self.safe_gap <= other.y_lo + tol or
                other.y_hi + self.safe_gap <= rect.y_lo + tol)
            if not separated:
                return True
        return False

    @staticmethod
    def _in_bounds(
        rect: Rect,
        bounds: Tuple[float, float, float, float],
    ) -> bool:
        x_min, x_max, y_min, y_max = bounds
        tol = 1e-8
        return (
            rect.x_lo >= x_min - tol and rect.x_hi <= x_max + tol and
            rect.y_lo >= y_min - tol and rect.y_hi <= y_max + tol)

    def _boundary_coverage(
        self,
        rectangles: Sequence[Rect],
        bounds: Tuple[float, float, float, float],
    ) -> float:
        x_min, _, y_min, _ = bounds
        bottom = [
            (r.x_lo, r.x_hi) for r in rectangles
            if abs(r.y_lo - y_min) <= self.contact_tolerance]
        left = [
            (r.y_lo, r.y_hi) for r in rectangles
            if abs(r.x_lo - x_min) <= self.contact_tolerance]
        return self._merged_length(bottom) + self._merged_length(left)

    def _merged_length(self, intervals: Iterable[Tuple[float, float]]) -> float:
        sorted_intervals = sorted(intervals)
        if not sorted_intervals:
            return 0.0
        merged = [list(sorted_intervals[0])]
        for lo, hi in sorted_intervals[1:]:
            if lo <= merged[-1][1] + self.contact_tolerance:
                merged[-1][1] = max(merged[-1][1], hi)
            else:
                merged.append([lo, hi])
        return sum(hi - lo for lo, hi in merged)

    @staticmethod
    def _bbox(rectangles: Sequence[Rect]) -> Tuple[float, float, float, float]:
        return (
            min(r.x_lo for r in rectangles),
            max(r.x_hi for r in rectangles),
            min(r.y_lo for r in rectangles),
            max(r.y_hi for r in rectangles),
        )

    @staticmethod
    def _area_bounds(
        place_area: Dict[str, Any]
    ) -> Tuple[float, float, float, float]:
        cx, cy = place_area.get('center', [0.45, 0.21])
        width, height = place_area.get('size', [0.28, 0.30])
        return (
            float(cx) - float(width) / 2,
            float(cx) + float(width) / 2,
            float(cy) - float(height) / 2,
            float(cy) + float(height) / 2,
        )

    @staticmethod
    def _placed_to_rect(item: Dict[str, Any]) -> Rect:
        yaw = float(item.get('yaw', 0.0))
        length = float(item.get('length', 0.06))
        width = float(item.get('width', 0.06))
        if abs(yaw - YAW_90) < 1e-3:
            eff_l, eff_w = width, length
        else:
            eff_l, eff_w = length, width
            yaw = YAW_0
        x = float(item.get('x', 0.0))
        y = float(item.get('y', 0.0))
        return Rect(
            box_id=str(item.get('id')),
            x_lo=x - eff_l / 2, x_hi=x + eff_l / 2,
            y_lo=y - eff_w / 2, y_hi=y + eff_w / 2,
            yaw=yaw, length=length, width=width)

    @staticmethod
    def _state_hash(
        placed: Sequence[Dict[str, Any]],
        remaining: Sequence[Dict[str, Any]],
        place_area: Dict[str, Any],
        selected_pick_id: str,
    ) -> str:
        payload = {
            'placed': sorted(
                [dict(p) for p in placed], key=lambda p: str(p.get('id'))),
            'remaining': sorted(
                [dict(r) for r in remaining], key=lambda r: str(r.get('id'))),
            'place_area': place_area,
            'selected_pick_id': selected_pick_id,
        }
        raw = json.dumps(
            payload, ensure_ascii=False, sort_keys=True,
            separators=(',', ':'), default=float)
        return hashlib.sha256(raw.encode('utf-8')).hexdigest()[:16]
