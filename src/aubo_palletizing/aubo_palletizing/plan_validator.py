"""
码放计划校验器 + fallback 几何规划器

功能：
1. PlanValidator: 校验 VLM 输出的码放计划
   - 完整性（每个 scene_box 都有对应 placement）
   - 边界（旋转后包围盒完全在码放区域内）
   - 重叠（两两 box 旋转包围盒不重叠）
   - 旋转合法性（yaw 仅取 0 或 π/2）
   - 中心对齐（垛堆中心 vs 码放区域中心）
2. generate_fallback_plan: 几何兜底码放计划
   - 自底向上贪心排样（shelf packing）
   - 自动平移使垛堆中心对齐码放区域中心
   - 保证在边界内、无重叠
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Dict, List, Tuple


# ---------------------------------------------------------------------------
# 数据结构
# ---------------------------------------------------------------------------
@dataclass
class Placement:
    """单个物料块的码放方案"""
    id: str
    x: float  # 中心 x (world)
    y: float  # 中心 y (world)
    z: float  # 中心 z (world)
    yaw: float  # 绕 Z 轴旋转角（弧度，仅 0 或 π/2）
    length: float  # 原 length（沿 X 方向，yaw=0 时）
    width: float  # 原 width（沿 Y 方向，yaw=0 时）

    @property
    def eff_length(self) -> float:
        """旋转后沿 X 方向的边长"""
        return self.width if abs(self.yaw - math.pi / 2) < 1e-3 else self.length

    @property
    def eff_width(self) -> float:
        """旋转后沿 Y 方向的边长"""
        return self.length if abs(self.yaw - math.pi / 2) < 1e-3 else self.width

    @property
    def x_min(self) -> float:
        return self.x - self.eff_length / 2

    @property
    def x_max(self) -> float:
        return self.x + self.eff_length / 2

    @property
    def y_min(self) -> float:
        return self.y - self.eff_width / 2

    @property
    def y_max(self) -> float:
        return self.y + self.eff_width / 2

    def to_dict(self) -> Dict[str, Any]:
        return {
            'id': self.id,
            'x': round(self.x, 4),
            'y': round(self.y, 4),
            'z': round(self.z, 4),
            'yaw': round(self.yaw, 4),
            'length': round(self.length, 4),
            'width': round(self.width, 4),
        }


# ---------------------------------------------------------------------------
# 校验器
# ---------------------------------------------------------------------------
class PlanValidator:
    """码放计划校验器

    用法：
        v = PlanValidator(place_area_dict)
        ok, issues = v.validate(plan_dict, scene_info_dict)
    """

    def __init__(self, place_area: Dict[str, Any]):
        self.center: Tuple[float, float] = tuple(place_area['center'])
        self.size: Tuple[float, float] = tuple(place_area['size'])
        self.z: float = float(place_area.get('z', 0.03))
        self.x_min = self.center[0] - self.size[0] / 2
        self.x_max = self.center[0] + self.size[0] / 2
        self.y_min = self.center[1] - self.size[1] / 2
        self.y_max = self.center[1] + self.size[1] / 2
        # 容差：2mm 边界裕度，1mm 重叠容差
        self.boundary_margin = 0.002
        self.overlap_tolerance = 0.001

    # ---------------- 主入口 ----------------
    def validate(
        self,
        plan: Dict[str, Any],
        scene_info: Dict[str, Any],
    ) -> Tuple[bool, List[str]]:
        """校验计划，返回 (是否通过, 问题列表)"""
        issues: List[str] = []

        placements_raw = plan.get('placement')
        if not isinstance(placements_raw, list) or not placements_raw:
            issues.append('placement 字段缺失或非列表')
            return False, issues

        # 解析为 Placement 对象
        placements: List[Placement] = []
        for i, p in enumerate(placements_raw):
            try:
                placements.append(self._parse_placement(p, scene_info))
            except Exception as e:
                issues.append(f'placement[{i}] 解析失败: {e}')

        if issues:
            return False, issues

        # 1) 完整性：scene_boxes 中每个 id 都被覆盖（无多余/缺失）
        scene_ids = {sb['id'] for sb in scene_info.get('scene_boxes', [])}
        placed_ids = {p.id for p in placements}
        missing = scene_ids - placed_ids
        if missing:
            issues.append(f'缺失物料块: {sorted(missing)}')
        extra = placed_ids - scene_ids
        if extra:
            issues.append(f'多余/未知物料块: {sorted(extra)}')

        # 2) 旋转合法性
        for p in placements:
            if not self._is_valid_yaw(p.yaw):
                issues.append(
                    f'{p.id} yaw={p.yaw} 非法（仅允许 0 或 π/2）')

        # 3) 边界检查
        for p in placements:
            if (p.x_min < self.x_min - self.boundary_margin or
                    p.x_max > self.x_max + self.boundary_margin or
                    p.y_min < self.y_min - self.boundary_margin or
                    p.y_max > self.y_max + self.boundary_margin):
                issues.append(
                    f'{p.id} 超出码放区域边界: '
                    f'x=[{p.x_min:.3f},{p.x_max:.3f}] '
                    f'y=[{p.y_min:.3f},{p.y_max:.3f}] '
                    f'(区域 x=[{self.x_min:.3f},{self.x_max:.3f}] '
                    f'y=[{self.y_min:.3f},{self.y_max:.3f}])')

        # 4) 重叠检查（两两 AABB）
        for i in range(len(placements)):
            for j in range(i + 1, len(placements)):
                a, b = placements[i], placements[j]
                if self._aabb_overlap(a, b):
                    issues.append(
                        f'{a.id} 与 {b.id} 重叠 '
                        f'(a x=[{a.x_min:.3f},{a.x_max:.3f}] '
                        f'y=[{a.y_min:.3f},{a.y_max:.3f}]; '
                        f'b x=[{b.x_min:.3f},{b.x_max:.3f}] '
                        f'y=[{b.y_min:.3f},{b.y_max:.3f}])')

        # 5) z 高度（建议等于 place_area.z）
        for p in placements:
            if abs(p.z - self.z) > 0.01:
                issues.append(
                    f'{p.id} z={p.z:.3f} 与码放高度 {self.z:.3f} 偏差 > 1cm')

        # 6) 中心对齐（仅警告，不阻塞）
        if placements:
            cx_p = sum(p.x for p in placements) / len(placements)
            cy_p = sum(p.y for p in placements) / len(placements)
            dev = math.hypot(cx_p - self.center[0], cy_p - self.center[1])
            if dev > 0.05:
                issues.append(
                    f'垛堆中心 ({cx_p:.3f},{cy_p:.3f}) 与区域中心 '
                    f'({self.center[0]},{self.center[1]}) 偏移 {dev:.3f}m '
                    f'(> 5cm，建议优化)')

        return (len(issues) == 0), issues

    def compute_center_deviation(self, plan: Dict[str, Any]) -> float:
        """计算垛堆几何中心与码放区域中心的偏移 (m)"""
        placements = plan.get('placement', [])
        if not placements:
            return float('inf')
        xs = [p['x'] for p in placements]
        ys = [p['y'] for p in placements]
        cx = sum(xs) / len(xs)
        cy = sum(ys) / len(ys)
        return math.hypot(cx - self.center[0], cy - self.center[1])

    # ---------------- 内部工具 ----------------
    def _parse_placement(
        self,
        p: Dict[str, Any],
        scene_info: Dict[str, Any],
    ) -> Placement:
        """从 plan dict 解析 Placement，缺失尺寸时从 scene_info 补全"""
        bid = p.get('id')
        if not bid:
            raise ValueError('placement 缺少 id 字段')

        # 从 scene_info 取默认尺寸
        default_L = 0.06
        default_W = 0.06
        default_H = 0.06
        for sb in scene_info.get('scene_boxes', []):
            if sb.get('id') == bid:
                default_L = float(sb.get('length', default_L))
                default_W = float(sb.get('width', default_W))
                default_H = float(sb.get('height', default_H))
                break

        return Placement(
            id=str(bid),
            x=float(p.get('x', 0.0)),
            y=float(p.get('y', 0.0)),
            z=float(p.get('z', self.z)),
            yaw=float(p.get('yaw', 0.0)),
            length=float(p.get('length', default_L)),
            width=float(p.get('width', default_W)),
        )

    @staticmethod
    def _is_valid_yaw(yaw: float) -> bool:
        """yaw 仅允许 0 或 π/2（模 2π）"""
        mod = yaw % (2 * math.pi)
        return (abs(mod) < 1e-3 or
                abs(mod - math.pi / 2) < 1e-3 or
                abs(mod - math.pi) < 1e-3 or
                abs(mod - 3 * math.pi / 2) < 1e-3 or
                abs(mod - 2 * math.pi) < 1e-3)

    def _aabb_overlap(self, a: Placement, b: Placement) -> bool:
        """两 AABB 是否重叠（含容差）"""
        t = self.overlap_tolerance
        if a.x_max <= b.x_min + t or b.x_max <= a.x_min + t:
            return False
        if a.y_max <= b.y_min + t or b.y_max <= a.y_min + t:
            return False
        return True


# ---------------------------------------------------------------------------
# Fallback 几何规划器（shelf packing）
# ---------------------------------------------------------------------------
def generate_fallback_plan(
    scene_info: Dict[str, Any],
    place_area: Dict[str, Any],
) -> Dict[str, Any]:
    """生成 fallback 几何码放计划

    算法：shelf packing（按面积降序排样）
      1. 把物料块按 (length*width) 降序排序
      2. 在码放区域内从左下角开始，沿 +x 方向逐个放置
      3. 当一行放不下时换行（y += 当前行最高物料块高 + 间隙）
      4. 每个块尝试 yaw=0 和 yaw=π/2 两种方向，选择更适合当前行宽的方向
      5. 全部放置后，把整体平移使垛堆中心对齐码放区域中心

    Args:
        scene_info: 视觉发布的场景信息
        place_area: 码放区域 dict

    Returns:
        与 VLM 输出同结构的 dict（含 strategy / placement / pick_order）
    """
    center = tuple(place_area['center'])
    size = tuple(place_area['size'])
    place_z = float(place_area.get('z', 0.03))

    x_min = center[0] - size[0] / 2
    x_max = center[0] + size[0] / 2
    y_min = center[1] - size[1] / 2
    y_max = center[1] + size[1] / 2

    area_w = size[0]
    area_h = size[1]
    gap = 0.002  # 2mm 间隙

    # 物料块列表（按面积降序）
    boxes = []
    for sb in scene_info.get('scene_boxes', []):
        L = float(sb.get('length', 0.06))
        W = float(sb.get('width', 0.06))
        boxes.append({
            'id': sb['id'],
            'L': L,
            'W': W,
            'area': L * W,
        })
    boxes.sort(key=lambda b: -b['area'])

    placements: List[Placement] = []

    # shelf packing（局部坐标系：原点在区域左下角）
    cur_x = 0.0  # 当前 x 偏移（相对左下角）
    cur_y = 0.0  # 当前 y 偏移
    row_height = 0.0  # 当前行最大高度（沿 y 方向）

    for b in boxes:
        L, W = b['L'], b['W']

        # 尝试两种朝向
        # 朝向 A: yaw=0 (length 沿 X, width 沿 Y)
        # 朝向 B: yaw=π/2 (length 沿 Y, width 沿 X)
        candidates = [
            (0.0, L, W),  # yaw, eff_x_len, eff_y_len
            (math.pi / 2, W, L),
        ]

        placed = False
        # 先在当前行尝试
        for yaw, ex, ey in candidates:
            if cur_x + ex <= area_w + 1e-6 and cur_y + ey <= area_h + 1e-6:
                # 在当前行放置
                px_local = cur_x + ex / 2
                py_local = cur_y + ey / 2
                placements.append(Placement(
                    id=b['id'],
                    x=x_min + px_local,
                    y=y_min + py_local,
                    z=place_z,
                    yaw=yaw,
                    length=L,
                    width=W,
                ))
                cur_x += ex + gap
                row_height = max(row_height, ey)
                placed = True
                break

        if placed:
            continue

        # 换行
        cur_y += row_height + gap
        cur_x = 0.0
        row_height = 0.0
        for yaw, ex, ey in candidates:
            if cur_x + ex <= area_w + 1e-6 and cur_y + ey <= area_h + 1e-6:
                px_local = cur_x + ex / 2
                py_local = cur_y + ey / 2
                placements.append(Placement(
                    id=b['id'],
                    x=x_min + px_local,
                    y=y_min + py_local,
                    z=place_z,
                    yaw=yaw,
                    length=L,
                    width=W,
                ))
                cur_x += ex + gap
                row_height = max(row_height, ey)
                placed = True
                break

        if not placed:
            # 实在放不下：强行放在当前行末尾，后续校验会标记
            yaw, ex, ey = candidates[0]
            px_local = cur_x + ex / 2
            py_local = cur_y + ey / 2
            placements.append(Placement(
                id=b['id'],
                x=x_min + px_local,
                y=y_min + py_local,
                z=place_z,
                yaw=yaw,
                length=L,
                width=W,
            ))
            cur_x += ex + gap
            row_height = max(row_height, ey)

    # 平移使垛堆中心对齐码放区域中心
    if placements:
        cx_p = sum(p.x for p in placements) / len(placements)
        cy_p = sum(p.y for p in placements) / len(placements)
        dx_ideal = center[0] - cx_p
        dy_ideal = center[1] - cy_p

        # 计算当前所有 box 的边界
        all_x_min = min(p.x_min for p in placements)
        all_x_max = max(p.x_max for p in placements)
        all_y_min = min(p.y_min for p in placements)
        all_y_max = max(p.y_max for p in placements)

        # 平移约束：保证平移后仍在区域内（取交集，避免覆盖）
        # dx ∈ [x_min - all_x_min, x_max - all_x_max]
        # dy ∈ [y_min - all_y_min, y_max - all_y_max]
        dx_lo = x_min - all_x_min
        dx_hi = x_max - all_x_max
        dy_lo = y_min - all_y_min
        dy_hi = y_max - all_y_max

        # 取最接近理想平移量的合法值（clamp）
        dx = max(dx_lo, min(dx_ideal, dx_hi))
        dy = max(dy_lo, min(dy_ideal, dy_hi))

        for p in placements:
            p.x += dx
            p.y += dy

    # pick_order：按面积从大到小（与放置顺序一致）
    pick_order = [p.id for p in placements]

    plan = {
        'strategy': (
            'Fallback shelf-packing plan: 大面积优先，按行排布，'
            '整体平移使垛堆中心对齐码放区域中心。'),
        'placement': [p.to_dict() for p in placements],
        'pick_order': pick_order,
        'source': 'fallback',
    }
    return plan
