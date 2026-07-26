#!/usr/bin/env python3
"""
VLM 码放规划节点（Step 4 核心实现）

订阅：
  /palletizing/marked_image  (sensor_msgs/Image, BGR8)  — SoM 标注图
  /palletizing/scene_info    (std_msgs/String, JSON)    — 物料块尺寸 + 码放区域

发布：
  /palletizing/pallet_plan   (std_msgs/String, JSON)    — 码放计划

行为：
  1. 同步等待 marked_image + scene_info 第一帧
  2. 异步调用 VLM（GLM-4.6V）生成码放计划
  3. 用 PlanValidator 校验，失败则触发 fallback shelf-packing 计划
  4. 发布到 /palletizing/pallet_plan，并 latched 缓存（新订阅者立即获取）
  5. 后续帧忽略（VLM 规划只做一次，避免重复消耗 API 额度）

参考：/home/cyw/桌面/OWG-main/owg/visual_prompt.py（异步调用 + JSON 解析）
"""
from __future__ import annotations

import json
import math
import os
import threading
import time
from typing import Any, Dict, Optional

import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String

from aubo_palletizing.pallet_positions import PLACE_AREA
from aubo_palletizing.vlm_client import (
    PalletVLMClient,
    DEFAULT_MODEL,
    DEFAULT_API_KEY,
)
from aubo_palletizing.plan_validator import (
    PlanValidator,
    generate_fallback_plan,
)
from aubo_palletizing.geometry_candidate_planner import (
    SingleLayerCandidatePlanner,
)


class VlmPlannerNode(Node):
    """VLM 码放规划主节点"""

    def __init__(self) -> None:
        super().__init__('vlm_planner_node')

        # ---------- 参数 ----------
        self.declare_parameter('model', DEFAULT_MODEL)
        self.declare_parameter('temperature', 0.01)
        self.declare_parameter('max_tokens', 4096)
        self.declare_parameter('timeout', 120)
        self.declare_parameter('use_vlm', True)  # False 时直接走 fallback
        self.declare_parameter('plan_latch', True)
        self.declare_parameter('enable_legacy_full_plan', False)
        self.declare_parameter('planning_mode', 'topk_vlm')
        self.declare_parameter('top_k', 8)
        self.declare_parameter('near_optimal_area_ratio', 1.03)
        self.declare_parameter('pick_order_geometry_tie_ratio', 1.01)
        self.declare_parameter('candidate_beam_width', 160)
        self.declare_parameter('candidate_max_search_nodes', 350000)
        # API KEY / BASE 可通过 ROS2 参数覆盖（优先级最高）
        self.declare_parameter('api_key', '')
        self.declare_parameter('api_base', '')

        self._model = self.get_parameter('model').value
        self._temperature = float(self.get_parameter('temperature').value)
        self._max_tokens = int(self.get_parameter('max_tokens').value)
        self._timeout = int(self.get_parameter('timeout').value)
        self._use_vlm = bool(self.get_parameter('use_vlm').value)
        self._plan_latch = bool(self.get_parameter('plan_latch').value)
        self._enable_legacy_full_plan = bool(
            self.get_parameter('enable_legacy_full_plan').value)
        self._planning_mode = str(
            self.get_parameter('planning_mode').value)
        self._api_key = str(self.get_parameter('api_key').value)
        self._api_base = str(self.get_parameter('api_base').value)
        self._candidate_planner = SingleLayerCandidatePlanner(
            top_k=int(self.get_parameter('top_k').value),
            near_optimal_area_ratio=float(
                self.get_parameter('near_optimal_area_ratio').value),
            pick_order_geometry_tie_ratio=float(
                self.get_parameter('pick_order_geometry_tie_ratio').value),
            beam_width=int(
                self.get_parameter('candidate_beam_width').value),
            max_search_nodes=int(
                self.get_parameter('candidate_max_search_nodes').value),
        )

        # ---------- 客户端 / 校验器 ----------
        self._vlm_client: Optional[PalletVLMClient] = None
        if self._use_vlm:
            try:
                client_kwargs = dict(
                    model=self._model,
                    temperature=self._temperature,
                    max_tokens=self._max_tokens,
                    timeout=self._timeout,
                )
                # 显式参数 > 环境变量 > 代码默认值
                if self._api_key:
                    client_kwargs['api_key'] = self._api_key
                if self._api_base:
                    client_kwargs['api_base'] = self._api_base
                self._vlm_client = PalletVLMClient(**client_kwargs)
                # 脱敏显示 API KEY（仅显示前 8 位 + 后 4 位）
                key_display = self._mask_key(self._resolve_api_key())
                self.get_logger().info(
                    f'VLM 客户端已初始化: model={self._model}, '
                    f'temp={self._temperature}, max_tokens={self._max_tokens}, '
                    f'api_key={key_display}')
            except Exception as e:
                self.get_logger().warn(
                    f'VLM 客户端初始化失败 ({e})，将仅使用 fallback 计划')
                self._use_vlm = False

        self._validator = PlanValidator(PLACE_AREA)

        # ---------- 状态 ----------
        self._latest_marked: Optional[np.ndarray] = None
        self._latest_scene: Optional[Dict[str, Any]] = None
        self._latest_scene_stamp: Optional[float] = None
        self._latest_image_stamp: Optional[float] = None
        self._latest_place_rgbd: Optional[np.ndarray] = None
        self._latest_place_rgbd_stamp: Optional[float] = None

        self._plan_generated = False
        self._plan_lock = threading.Lock()
        self._worker: Optional[threading.Thread] = None

        # 缓存的最终 plan（用于 latch 重复发布）
        self._cached_plan_json: Optional[str] = None

        # ---------- 订阅 / 发布 ----------
        # QoS: best-effort + 深度 5（与 vision_node 一致）
        from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
        qos_sensor = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )

        self._marked_sub = self.create_subscription(
            Image, '/palletizing/marked_image',
            self._marked_callback, qos_sensor)
        self._place_rgbd_sub = self.create_subscription(
            Image, '/palletizing/place_rgbd_image',
            self._place_rgbd_callback, qos_sensor)
        self._scene_sub = self.create_subscription(
            String, '/palletizing/scene_info',
            self._scene_callback, 1)
        # Step 6.2：重规划请求订阅
        self._replan_sub = self.create_subscription(
            String, '/palletizing/replan_request',
            self._replan_callback, 1)

        # 逐块闭环规划：订阅单步请求 + 发布单步动作
        self._next_action_req_sub = self.create_subscription(
            String, '/palletizing/next_action_request',
            self._next_action_request_cb, 1)
        self._next_action_pub = self.create_publisher(
            String, '/palletizing/next_action', 1)
        self._candidate_set_pub = self.create_publisher(
            String, '/palletizing/candidate_set', 1)
        self._candidate_overlay_pub = self.create_publisher(
            Image, '/palletizing/candidate_overlay', 1)
        self._single_step_lock = threading.Lock()
        self._single_step_worker: Optional[threading.Thread] = None

        self._plan_pub = self.create_publisher(
            String, '/palletizing/pallet_plan', 1)

        # 周期性检查同步 + 重发 latch（10Hz）
        self._sync_timer = self.create_timer(0.1, self._sync_check)
        self._latch_timer = self.create_timer(2.0, self._latch_republish)

        self.get_logger().info(
            f'VlmPlannerNode 启动完成。use_vlm={self._use_vlm}, '
            f'legacy_full_plan={self._enable_legacy_full_plan}, '
            f'码放区域 center={PLACE_AREA["center"]}, '
            f'size={PLACE_AREA["size"]}')
        # 检查 API KEY 是否就绪
        resolved_key = self._resolve_api_key()
        if not resolved_key:
            self.get_logger().warn(
                '未配置 API KEY（vlm_client.py DEFAULT_API_KEY 为空，'
                '且环境变量 OPENAI_API_KEY / ZHIPU_API_KEY 也未设置），'
                'VLM 调用将失败，自动 fallback 到几何计划。')

    @staticmethod
    def _mask_key(key: str) -> str:
        """API KEY 脱敏显示：前 8 位 + *** + 后 4 位"""
        if not key or len(key) < 12:
            return '(空)' if not key else '(过短)'
        return f'{key[:8]}***{key[-4:]}'

    def _resolve_api_key(self) -> str:
        """解析最终使用的 API KEY（仅用于日志显示）"""
        if self._api_key:
            return self._api_key
        env_key = (os.environ.get('OPENAI_API_KEY', '') or
                   os.environ.get('ZHIPU_API_KEY', ''))
        if env_key:
            return env_key
        return DEFAULT_API_KEY

    # =====================================================================
    # 订阅回调
    # =====================================================================
    def _marked_callback(self, msg: Image) -> None:
        if self._plan_generated:
            return
        try:
            # cv_bridge 在 humble 中可用，但避免依赖，手工解析 BGR8
            if msg.encoding not in ('bgr8', 'rgb8'):
                self.get_logger().warn(
                    f'不支持编码 {msg.encoding}，期望 bgr8/rgb8',
                    throttle_duration_sec=5.0)
                return
            arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(
                msg.height, msg.width, -1)
            if msg.encoding == 'rgb8':
                arr = arr[:, :, ::-1].copy()  # → BGR
            self._latest_marked = arr
            self._latest_image_stamp = msg.header.stamp.sec + \
                msg.header.stamp.nanosec * 1e-9
            self.get_logger().debug(
                f'Received marked_image {msg.width}x{msg.height}')
        except Exception as e:
            self.get_logger().warn(f'marked_image 解析失败: {e}')

    def _scene_callback(self, msg: String) -> None:
        if self._plan_generated:
            return
        try:
            data = json.loads(msg.data)
            self._latest_scene = data
            self._latest_scene_stamp = time.time()
            n = len(data.get('scene_boxes', []))
            self.get_logger().debug(f'Received scene_info: {n} boxes')
        except Exception as e:
            self.get_logger().warn(f'scene_info JSON 解析失败: {e}')

    def _place_rgbd_callback(self, msg: Image) -> None:
        """持续缓存最新 Place RGB-D 组合图，供每轮单步 VLM 使用。"""
        try:
            if msg.encoding not in ('bgr8', 'rgb8'):
                self.get_logger().warn(
                    f'Place RGB-D encoding {msg.encoding} is unsupported',
                    throttle_duration_sec=5.0)
                return
            arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(
                msg.height, msg.width, -1)
            if msg.encoding == 'rgb8':
                arr = arr[:, :, ::-1].copy()
            else:
                arr = arr.copy()
            self._latest_place_rgbd = arr
            self._latest_place_rgbd_stamp = (
                msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)
        except Exception as e:
            self.get_logger().warn(f'Place RGB-D image parse failed: {e}')

    # =====================================================================
    # 同步检查 + 触发规划
    # =====================================================================
    def _sync_check(self) -> None:
        """周期检查是否同时有 marked_image + scene_info，触发规划"""
        # 逐块闭环是当前唯一执行路径。关闭旧整场自动规划，避免它在物料
        # 尚未生成完时抢先调用 VLM，并与 /next_action 请求争抢 API 配额。
        if not self._enable_legacy_full_plan:
            return
        if self._plan_generated:
            return
        if self._worker is not None and self._worker.is_alive():
            return  # 规划线程在跑

        if self._latest_marked is None or self._latest_scene is None:
            return

        scene = self._latest_scene
        if not scene.get('scene_boxes'):
            return

        # 同步时间窗：3 秒内（marked_image 是低频 ~1Hz，scene_info 也是低频）
        # 这里只检查是否都有数据，不做严格时间对齐
        with self._plan_lock:
            if self._plan_generated:
                return
            # 标记为「规划中」，避免重复触发
            self._worker = threading.Thread(
                target=self._generate_plan_worker,
                args=(self._latest_marked.copy(), dict(scene)),
                daemon=True,
            )
            self._worker.start()

    def _generate_plan_worker(
        self,
        marked_image: np.ndarray,
        scene_info: Dict[str, Any],
    ) -> None:
        """工作线程：调用 VLM + 校验 + fallback + 发布"""
        try:
            self.get_logger().info(
                f'=== 开始 VLM 码放规划 (scene boxes: '
                f'{len(scene_info.get("scene_boxes", []))}) ===')

            plan: Optional[Dict[str, Any]] = None
            source = 'unknown'

            # ---------- 1) 尝试 VLM ----------
            if self._use_vlm and self._vlm_client is not None:
                try:
                    t0 = time.time()
                    plan = self._vlm_client.plan_palletizing(
                        marked_image, scene_info)
                    elapsed = time.time() - t0
                    source = 'vlm'
                    self.get_logger().info(
                        f'VLM 调用成功 ({elapsed:.1f}s)，原始 plan: '
                        f'{len(plan.get("placement", []))} 个 placement')
                except Exception as e:
                    self.get_logger().error(
                        f'VLM 调用失败: {e}，将 fallback 到几何计划')
                    plan = None

            # ---------- 2) 校验 VLM 输出 ----------
            if plan is not None:
                ok, issues = self._validator.validate(plan, scene_info)
                if ok:
                    self.get_logger().info('VLM plan 校验通过 ✓')
                    dev = self._validator.compute_center_deviation(plan)
                    self.get_logger().info(
                        f'垛堆中心偏移: {dev*100:.1f}cm')
                else:
                    self.get_logger().warn(
                        f'VLM plan 校验失败 ({len(issues)} 个问题):')
                    for s in issues[:10]:
                        self.get_logger().warn(f'  - {s}')
                    # 校验失败 → fallback
                    plan = None

            # ---------- 3) Fallback ----------
            if plan is None:
                self.get_logger().info('生成 fallback 几何计划...')
                plan = generate_fallback_plan(scene_info, PLACE_AREA)
                source = 'fallback'
                ok, issues = self._validator.validate(plan, scene_info)
                if ok:
                    self.get_logger().info('Fallback plan 校验通过 ✓')
                else:
                    self.get_logger().warn(
                        f'Fallback plan 仍有 {len(issues)} 个问题:')
                    for s in issues:
                        self.get_logger().warn(f'  - {s}')

            # ---------- 4) 标记 source + 发布 ----------
            plan['source'] = source
            plan['timestamp'] = time.time()
            plan['place_area'] = {
                'center': list(PLACE_AREA['center']),
                'size': list(PLACE_AREA['size']),
                'z': PLACE_AREA['z'],
            }

            dev = self._validator.compute_center_deviation(plan)
            plan['center_deviation_m'] = round(dev, 4)

            plan_json = json.dumps(plan, ensure_ascii=False, indent=2)
            self._publish_plan(plan_json)

            with self._plan_lock:
                self._plan_generated = True
                self._cached_plan_json = plan_json

            self.get_logger().info(
                f'=== 码放规划完成 (source={source}, '
                f'中心偏移={dev*100:.1f}cm) ===')
            self.get_logger().info(
                f'Plan JSON:\n{plan_json}')

        except Exception as e:
            self.get_logger().error(
                f'规划线程异常: {e}', exc_info=True)
        finally:
            # 清理 worker 引用（允许下次重试，虽然正常情况下不会再触发）
            with self._plan_lock:
                if self._worker is not None and not self._worker.is_alive():
                    self._worker = None

    # =====================================================================
    # 发布 / Latch
    # =====================================================================
    def _publish_plan(self, plan_json: str) -> None:
        msg = String()
        msg.data = plan_json
        self._plan_pub.publish(msg)
        self.get_logger().info(
            f'已发布到 /palletizing/pallet_plan '
            f'({len(plan_json)} 字节)')

    # =====================================================================
    # Step 6.2：重规划请求处理
    # =====================================================================
    def _replan_callback(self, msg: String) -> None:
        """收到 palletizing_task_node 的重规划请求

        请求 JSON: {
            "failed_blocks": ["box_2", ...],   # 失败物料
            "placed_blocks": ["box_0", ...],   # 已成功放置
            "reason": "max_retries_exceeded"
        }

        策略：
          1. 从缓存 plan 中剔除 placed_blocks + failed_blocks
          2. 对剩余 blocks 用 fallback 几何算法重新排列
          3. 发布新 plan，task_node 重置 _vlm_plan_received 后会接收新 plan
        """
        try:
            req = json.loads(msg.data)
        except Exception as e:
            self.get_logger().error(f'replan_request JSON 解析失败: {e}')
            return

        failed = req.get('failed_blocks', [])
        placed = req.get('placed_blocks', [])
        reason = req.get('reason', 'unknown')
        self.get_logger().warn(
            f'=== 收到重规划请求 (reason={reason}) ===\n'
            f'  failed_blocks={failed}\n'
            f'  placed_blocks={placed}')

        with self._plan_lock:
            cached = self._cached_plan_json
        if cached is None:
            self.get_logger().error('无缓存 plan，无法重规划')
            return

        try:
            old_plan = json.loads(cached)
        except Exception as e:
            self.get_logger().error(f'缓存 plan 解析失败: {e}')
            return

        # 剔除已放置和失败的物料
        exclude = set(failed) | set(placed)
        remaining = [p for p in old_plan.get('placement', [])
                     if p.get('id') not in exclude]
        self.get_logger().info(
            f'重规划: 原 {len(old_plan.get("placement", []))} 个, '
            f'剔除 {len(exclude)} 个, 剩余 {len(remaining)} 个')

        if not remaining:
            self.get_logger().warn('重规划后无剩余物料，不发布新 plan')
            return

        # 重新用 fallback 几何算法排列剩余物料
        # 构造简化 scene_info（仅含剩余物料的尺寸信息）
        scene_info = self._build_replan_scene(remaining)
        new_plan = generate_fallback_plan(scene_info, PLACE_AREA)
        new_plan['source'] = 'replan_fallback'
        new_plan['timestamp'] = time.time()
        new_plan['place_area'] = {
            'center': list(PLACE_AREA['center']),
            'size': list(PLACE_AREA['size']),
            'z': PLACE_AREA['z'],
        }
        new_plan['replan_reason'] = reason
        new_plan['replan_excluded'] = list(exclude)

        try:
            ok, issues = self._validator.validate(new_plan, scene_info)
            if ok:
                self.get_logger().info('重规划 plan 校验通过 ✓')
            else:
                self.get_logger().warn(
                    f'重规划 plan 校验有 {len(issues)} 个问题:')
                for s in issues[:5]:
                    self.get_logger().warn(f'  - {s}')
        except Exception as e:
            self.get_logger().warn(f'重规划 plan 校验异常: {e}')

        plan_json = json.dumps(new_plan, ensure_ascii=False, indent=2)
        self._publish_plan(plan_json)

        with self._plan_lock:
            self._cached_plan_json = plan_json
        self.get_logger().info(f'=== 重规划完成，已发布新 plan ===\n{plan_json}')

    def _build_replan_scene(self, remaining: list) -> Dict[str, Any]:
        """根据剩余 placement 构造简化 scene_info 用于 fallback 重排"""
        scene_boxes = []
        for p in remaining:
            scene_boxes.append({
                'id': p.get('id'),
                'length': p.get('length', 0.06),
                'width': p.get('width', 0.06),
                'height': p.get('height', 0.06),
            })
        return {
            'scene_boxes': scene_boxes,
            'place_area': {
                'center': list(PLACE_AREA['center']),
                'size': list(PLACE_AREA['size']),
                'z': PLACE_AREA['z'],
            },
        }

    # =====================================================================
    # 逐块闭环规划：单步决策（每次放完一个 box 后调用）
    # =====================================================================
    def _next_action_request_cb(self, msg: String) -> None:
        """收到 task_node 的单步规划请求

        请求 JSON: {
            "placed": [{"id":"box_0","x":0.35,"y":0.15,"yaw":0.0,
                        "length":0.06,"width":0.06}, ...],
            "remaining": [{"id":"box_1","length":0.10,"width":0.06}, ...],
            "place_area": {"center":[0.45,0.21],"size":[0.28,0.30],"z":0.03}
        }

        输出 JSON（发布到 /palletizing/next_action）:
            {"pick_id":"box_1","x":0.45,"y":0.20,"yaw":0.0,
             "source":"vlm"/"fallback","reason":"..."}
        """
        try:
            req = json.loads(msg.data)
        except Exception as e:
            self.get_logger().error(f'next_action_request JSON 解析失败: {e}')
            return

        placed = req.get('placed', [])
        remaining = req.get('remaining', [])
        place_area = req.get('place_area', {
            'center': list(PLACE_AREA['center']),
            'size': list(PLACE_AREA['size']),
            'z': PLACE_AREA['z'],
        })
        force_fallback = bool(req.get('force_fallback', False))
        selected_pick_id = (
            req.get('selected_pick_id') or req.get('required_pick_id'))
        request_id = req.get('request_id')

        if not remaining:
            self.get_logger().warn('单步规划请求无剩余物料，忽略')
            return

        self.get_logger().info(
            f'=== 收到单步规划请求 ===\n'
            f'  placed={len(placed)} 个, remaining={len(remaining)} 个, '
            f'place_rgbd={"ready" if self._latest_place_rgbd is not None else "missing"}, '
            f'selected_pick_id={selected_pick_id}, '
            f'force_fallback={force_fallback}')

        with self._single_step_lock:
            if self._single_step_worker is not None and \
                    self._single_step_worker.is_alive():
                self.get_logger().warn('单步规划线程仍在运行，忽略新请求')
                return
            self._single_step_worker = threading.Thread(
                target=self._generate_single_step_worker,
                args=(
                    list(placed), list(remaining), dict(place_area),
                    None if self._latest_place_rgbd is None else
                    self._latest_place_rgbd.copy(),
                    force_fallback,
                    selected_pick_id,
                    request_id,
                ),
                daemon=True,
            )
            self._single_step_worker.start()

    def _generate_single_step_worker(
        self,
        placed: list,
        remaining: list,
        place_area: dict,
        place_rgbd_image: Optional[np.ndarray],
        force_fallback: bool = False,
        selected_pick_id: Optional[str] = None,
        request_id: Optional[str] = None,
    ) -> None:
        """Generate Top-K geometry, let VLM select an ID, then publish pose."""
        try:
            if not selected_pick_id:
                raise ValueError('single-step request missing selected_pick_id')
            t0 = time.time()
            candidate_set = self._candidate_planner.plan(
                placed=placed,
                remaining=remaining,
                place_area=place_area,
                selected_pick_id=selected_pick_id,
                request_id=request_id,
            )
            geometry_elapsed = time.time() - t0
            self.get_logger().info(
                '=== Top-K 单层几何候选 ===\n'
                f'  request_id={candidate_set["request_id"]}, '
                f'state_hash={candidate_set["state_hash"]}, '
                f'selected_pick_id={candidate_set["selected_pick_id"]}\n'
                f'  candidates={candidate_set["candidate_count"]}, '
                f'nodes={candidate_set["search_nodes"]}, '
                f'truncated={candidate_set["search_truncated"]}, '
                f'elapsed={geometry_elapsed:.3f}s\n'
                f'  {json.dumps(candidate_set["candidates"], ensure_ascii=False)}')

            candidates = candidate_set['candidates']
            candidate_msg = String()
            candidate_msg.data = json.dumps(
                candidate_set, ensure_ascii=False)
            self._candidate_set_pub.publish(candidate_msg)
            selected_candidate = candidates[0]
            source = 'geometry_best'
            selection_reason = 'geometry c01 deterministic best'

            if force_fallback:
                source = 'geometry_recovery'
                selection_reason = 'robot rejected previous action; use c01'
            elif (self._planning_mode == 'topk_vlm' and self._use_vlm and
                    self._vlm_client is not None):
                try:
                    overlay = self._render_candidate_overlay(
                        placed, candidate_set, place_area)
                    self._publish_candidate_overlay(overlay)
                    images = [place_rgbd_image, overlay]
                    selection = self._vlm_client.select_candidate(
                        candidate_set, placed, remaining, place_area, images)
                    visual = selection.get('visual_assessment', {})
                    scene_consistent = visual.get('scene_consistent', True)
                    anomaly = (
                        visual.get('placed_drift', False) or
                        visual.get('tilt_or_stack_anomaly', False) or
                        visual.get('unknown_obstacle', False))
                    if not scene_consistent or anomaly:
                        source = 'geometry_override_visual'
                        selection_reason = (
                            'VLM reported scene/anomaly; use geometry c01: ' +
                            str(selection.get('reason', '')))
                    else:
                        cid = selection['candidate_id']
                        selected_candidate = next(
                            c for c in candidates
                            if c['candidate_id'] == cid)
                        source = 'vlm_candidate'
                        selection_reason = str(selection.get('reason', ''))
                        self.get_logger().info(
                            f'VLM Top-K 选择成功: candidate_id={cid}, '
                            f'confidence={selection.get("confidence", "N/A")}')
                except Exception as e:
                    source = 'api_fallback'
                    selection_reason = f'VLM candidate selection failed: {e}'
                    self.get_logger().error(
                        f'{selection_reason}; executing geometry c01')
            elif self._planning_mode == 'geometry_best':
                source = 'geometry_best'
            else:
                source = 'geometry_no_vlm'

            if not (self._planning_mode == 'topk_vlm' and self._use_vlm and
                    self._vlm_client is not None):
                self._publish_candidate_overlay(
                    self._render_candidate_overlay(
                        placed, candidate_set, place_area))

            action = {
                'pick_id': selected_candidate['pick_id'],
                'x': selected_candidate['x'],
                'y': selected_candidate['y'],
                'yaw': selected_candidate['yaw'],
                'candidate_id': selected_candidate['candidate_id'],
                'request_id': candidate_set['request_id'],
                'state_hash': candidate_set['state_hash'],
                'plan_revision': candidate_set['plan_revision'],
                'geometry_metrics': {
                    key: selected_candidate.get(key) for key in (
                        'predicted_final_bbox_area',
                        'predicted_final_bbox_size',
                        'predicted_final_compactness', 'anchor_gap_mm',
                        'anchored_boundary_coverage_mm', 'bbox_unused_area',
                        'contact_length_mm', 'predicted_pick_order')
                },
                'reason': selection_reason,
            }
            ok, issues = self._validate_single_step(
                action, placed, remaining, place_area)
            if not ok:
                raise RuntimeError(
                    'geometry candidate failed final validation: ' +
                    '; '.join(issues))

            action['source'] = source
            action['timestamp'] = time.time()
            if self._vlm_client is not None:
                self._vlm_client.commit_candidate_result(
                    candidate_set, selected_candidate)
            msg = String()
            msg.data = json.dumps(action, ensure_ascii=False)
            self._next_action_pub.publish(msg)
            self.get_logger().info(
                f'=== 单步规划完成 (source={source}) ===\n'
                f'  {msg.data}')

        except Exception as e:
            self.get_logger().error(
                f'单步规划线程异常: {e}', exc_info=True)
        finally:
            with self._single_step_lock:
                if self._single_step_worker is not None and \
                        not self._single_step_worker.is_alive():
                    self._single_step_worker = None

    @staticmethod
    def _render_candidate_overlay(
        placed: list,
        candidate_set: Dict[str, Any],
        place_area: dict,
    ) -> np.ndarray:
        """Render a deterministic top-down candidate map for the VLM."""
        width, height = 640, 640
        margin = 55
        canvas = np.full((height, width, 3), 245, dtype=np.uint8)
        cx, cy = place_area.get('center', [0.45, 0.21])
        aw, ah = place_area.get('size', [0.28, 0.30])
        x_min, x_max = cx - aw / 2, cx + aw / 2
        y_min, y_max = cy - ah / 2, cy + ah / 2

        def pixel(x, y):
            u = margin + int((x - x_min) / aw * (width - 2 * margin))
            v = height - margin - int(
                (y - y_min) / ah * (height - 2 * margin))
            return u, v

        cv2.rectangle(
            canvas, pixel(x_min, y_max), pixel(x_max, y_min),
            (0, 0, 220), 3)
        cv2.putText(
            canvas, 'WORLD XY TOP-K CANDIDATES', (18, 30),
            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (20, 20, 20), 2)
        cv2.putText(
            canvas, 'anchor: LEFT + BOTTOM', (18, 55),
            cv2.FONT_HERSHEY_SIMPLEX, 0.52, (30, 30, 30), 1)

        for item in placed:
            yaw = float(item.get('yaw', 0.0))
            length = float(item.get('length', 0.06))
            box_width = float(item.get('width', 0.06))
            if abs(yaw - math.pi / 2) < 1e-3:
                length, box_width = box_width, length
            x, y = float(item['x']), float(item['y'])
            p0 = pixel(x - length / 2, y + box_width / 2)
            p1 = pixel(x + length / 2, y - box_width / 2)
            cv2.rectangle(canvas, p0, p1, (100, 100, 100), -1)
            cv2.rectangle(canvas, p0, p1, (30, 30, 30), 2)
            cv2.putText(
                canvas, str(item.get('id')), (p0[0] + 3, p0[1] + 18),
                cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)

        colors = [
            (255, 80, 40), (40, 160, 255), (80, 200, 80),
            (200, 80, 200), (0, 190, 220), (180, 130, 40),
            (80, 80, 220), (150, 150, 0),
        ]
        for index, candidate in enumerate(candidate_set.get('candidates', [])):
            yaw = float(candidate.get('yaw', 0.0))
            pick_id = candidate.get('pick_id')
            # CandidateSet does not repeat dimensions; recover them from the
            # first completion action, which always represents this root.
            first = (candidate.get('completion_plan') or [{}])[0]
            length = float(first.get('length', 0.06))
            box_width = float(first.get('width', 0.06))
            if abs(yaw - math.pi / 2) < 1e-3:
                length, box_width = box_width, length
            x, y = float(candidate['x']), float(candidate['y'])
            p0 = pixel(x - length / 2, y + box_width / 2)
            p1 = pixel(x + length / 2, y - box_width / 2)
            color = colors[index % len(colors)]
            overlay = canvas.copy()
            cv2.rectangle(overlay, p0, p1, color, -1)
            cv2.addWeighted(overlay, 0.20, canvas, 0.80, 0, canvas)
            cv2.rectangle(canvas, p0, p1, color, 3)
            cv2.putText(
                canvas,
                f'{candidate["candidate_id"]}:{pick_id}',
                (p0[0] + 2, max(75, p0[1] - 5)),
                cv2.FONT_HERSHEY_SIMPLEX, 0.48, color, 2)

        cv2.putText(
            canvas, '+X ->', (width - 110, height - 18),
            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (20, 20, 20), 1)
        cv2.putText(
            canvas, '+Y', (12, 90),
            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (20, 20, 20), 1)
        return canvas

    def _publish_candidate_overlay(self, overlay: np.ndarray) -> None:
        msg = Image()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.height, msg.width = overlay.shape[:2]
        msg.encoding = 'bgr8'
        msg.is_bigendian = False
        msg.step = msg.width * 3
        msg.data = overlay.tobytes()
        self._candidate_overlay_pub.publish(msg)

    def _validate_single_step(
        self,
        action: Dict[str, Any],
        placed: list,
        remaining: list,
        place_area: dict,
    ) -> tuple:
        """校验单步动作：pick_id 有效、位置在区域内、不与已放重叠、yaw 合法

        Returns:
            (ok: bool, issues: list[str])
        """
        issues = []

        # 1. pick_id 必须在 remaining 中
        pick_id = action.get('pick_id')
        remaining_ids = [r.get('id') for r in remaining]
        if pick_id not in remaining_ids:
            issues.append(
                f'pick_id={pick_id} 不在剩余列表 {remaining_ids} 中')
            return False, issues

        # 2. yaw 合法（0 或 π/2）
        yaw = float(action.get('yaw', 0.0))
        if abs(yaw) > 1e-3 and abs(yaw - math.pi / 2) > 1e-3:
            issues.append(f'yaw={yaw:.4f} 不合法（应为 0 或 1.5708）')
            return False, issues

        # 3. 位置在码放区域内
        x = float(action.get('x', 0.0))
        y = float(action.get('y', 0.0))
        cx, cy = place_area.get('center', [0.45, 0.21])
        aw, ah = place_area.get('size', [0.28, 0.30])
        x_min, x_max = cx - aw / 2, cx + aw / 2
        y_min, y_max = cy - ah / 2, cy + ah / 2

        # 获取该 box 的尺寸
        box_info = next(
            (r for r in remaining if r.get('id') == pick_id), {})
        L = float(box_info.get('length', 0.06))
        W = float(box_info.get('width', 0.06))
        # yaw=π/2 时长宽交换
        if abs(yaw - math.pi / 2) < 1e-3:
            eff_L, eff_W = W, L
        else:
            eff_L, eff_W = L, W

        # 包围盒边界检查（严格 0mm 越界，防止物料超出码放区域炸开已放物料）
        half_L = eff_L / 2
        half_W = eff_W / 2
        if x - half_L < x_min or x + half_L > x_max:
            issues.append(
                f'x={x:.3f} 超出区域 [{x_min:.3f},{x_max:.3f}]'
                f'（box x 范围 [{x-half_L:.3f},{x+half_L:.3f}]）')
        if y - half_W < y_min or y + half_W > y_max:
            issues.append(
                f'y={y:.3f} 超出区域 [{y_min:.3f},{y_max:.3f}]'
                f'（box y 范围 [{y-half_W:.3f},{y+half_W:.3f}]）')

        # 4. 不与已放置 box 重叠（严格 0mm 容差，必须完全分离）
        touches_placed = False
        contact_tol = 0.006  # 含 fallback 的 4mm 安全间隙和浮点误差
        for p in placed:
            p_yaw = float(p.get('yaw', 0.0))
            p_L = float(p.get('length', 0.06))
            p_W = float(p.get('width', 0.06))
            if abs(p_yaw - math.pi / 2) < 1e-3:
                p_eff_L, p_eff_W = p_W, p_L
            else:
                p_eff_L, p_eff_W = p_L, p_W
            p_x = float(p.get('x', 0.0))
            p_y = float(p.get('y', 0.0))

            # AABB 重叠检测（严格 0mm 容差，必须完全分离）
            dx = abs(x - p_x)
            dy = abs(y - p_y)
            min_dx = (eff_L + p_eff_L) / 2
            min_dy = (eff_W + p_eff_W) / 2
            if dx < min_dx and dy < min_dy:
                issues.append(
                    f'与已放置 {p.get("id")} 重叠: '
                    f'dx={dx:.3f}<{min_dx:.3f}, dy={dy:.3f}<{min_dy:.3f}')

            x_overlap = dx < min_dx - 1e-6
            y_overlap = dy < min_dy - 1e-6
            if (abs(dx - min_dx) <= contact_tol and y_overlap) or \
                    (abs(dy - min_dy) <= contact_tol and x_overlap):
                touches_placed = True

        # 除首块外必须与现有垛体相连。仅贴远端区域边界仍是孤岛，会
        # 快速扩大包围盒并切碎剩余空间。
        if placed and not touches_placed:
            issues.append(
                '孤岛放置：未在 6mm 容差内紧贴任何已放物料，'
                '应由几何监督吸附到当前垛体边缘')

        return (len(issues) == 0), issues

    def _corrective_supervise(
        self,
        action: Dict[str, Any],
        placed: list,
        remaining: list,
        place_area: dict,
    ) -> Optional[Dict[str, Any]]:
        """修正式几何监督层：对 VLM 坐标做最小修正使其合法

        修正策略：
        1. 越界修正：沿违法方向 clamp 到边界内
        2. 重叠修正：计算与每个已放物料的重叠量，沿最小推开方向
           移动至刚好不重叠（保留 4mm 安全裕度）
        3. 迭代修正：修正后可能与其他物料产生新重叠，迭代直到稳定
        4. 最终校验：修正后仍违法则返回 None（调用者走 fallback）

        示例：box2 与 box3 在 x 轴重合 10mm
          → 沿 x 轴向空位置方向推开 10mm + 4mm 裕度
          → 使 box2 稳定放入空位置

        Returns:
            修正后的 action dict（source='vlm_corrected'），或 None（修正失败）
        """
        pick_id = action.get('pick_id')
        yaw = float(action.get('yaw', 0.0))
        x = float(action.get('x', 0.0))
        y = float(action.get('y', 0.0))

        # 获取 box 尺寸
        box_info = next((r for r in remaining if r.get('id') == pick_id), {})
        L = float(box_info.get('length', 0.06))
        W = float(box_info.get('width', 0.06))
        if abs(yaw - math.pi / 2) < 1e-3:
            eff_L, eff_W = W, L
        else:
            eff_L, eff_W = L, W

        # 码放区域边界
        cx, cy = place_area.get('center', [0.45, 0.21])
        aw, ah = place_area.get('size', [0.28, 0.30])
        x_min, x_max = cx - aw / 2, cx + aw / 2
        y_min, y_max = cy - ah / 2, cy + ah / 2

        safe_gap = 0.004  # 4mm 安全裕度，防止 ODE 数值穿透和接触弹开
        max_iterations = 20  # 最大迭代次数，防止死循环

        original_x, original_y = x, y  # 记录原始坐标用于日志

        # ===== 1. 越界修正：clamp 到边界内 =====
        if x - eff_L / 2 < x_min:
            x = x_min + eff_L / 2
        if x + eff_L / 2 > x_max:
            x = x_max - eff_L / 2
        if y - eff_W / 2 < y_min:
            y = y_min + eff_W / 2
        if y + eff_W / 2 > y_max:
            y = y_max - eff_W / 2

        # ===== 2. 重叠修正：迭代推开 =====
        # 策略改进：推开前先检查目标是否越界，若越界则尝试反方向；
        # 若两个方向都越界，说明此方向无法修正，放弃后走 fallback，
        # 避免"推开→clamp→仍重叠→再推开"的死循环。
        history = []  # 记录历史位置，检测周期性振荡
        for iteration in range(max_iterations):
            overlap_found = False
            corrections = []
            # 记录本帧无法修正的重叠（两个方向都越界）
            unresolvable = []

            for p in placed:
                p_yaw = float(p.get('yaw', 0.0))
                p_L = float(p.get('length', 0.06))
                p_W = float(p.get('width', 0.06))
                if abs(p_yaw - math.pi / 2) < 1e-3:
                    p_eff_L, p_eff_W = p_W, p_L
                else:
                    p_eff_L, p_eff_W = p_L, p_W
                p_x = float(p.get('x', 0.0))
                p_y = float(p.get('y', 0.0))

                dx = abs(x - p_x)
                dy = abs(y - p_y)
                min_dx = (eff_L + p_eff_L) / 2
                min_dy = (eff_W + p_eff_W) / 2

                if dx < min_dx and dy < min_dy:
                    overlap_found = True
                    overlap_x = min_dx - dx  # x 方向重叠量
                    overlap_y = min_dy - dy  # y 方向重叠量

                    # 计算两个方向的正/反推开目标
                    # x 方向：正方向（远离 p 向 +x）和反方向（向 -x）
                    if x >= p_x:
                        x_pos = p_x + min_dx + safe_gap  # 向 +x 推
                        x_neg = p_x - min_dx - safe_gap  # 向 -x 推
                    else:
                        x_pos = p_x - min_dx - safe_gap
                        x_neg = p_x + min_dx + safe_gap
                    # y 方向同理
                    if y >= p_y:
                        y_pos = p_y + min_dy + safe_gap
                        y_neg = p_y - min_dy - safe_gap
                    else:
                        y_pos = p_y - min_dy - safe_gap
                        y_neg = p_y + min_dy + safe_gap

                    # 判断各推开目标是否越界
                    x_pos_ok = (x_min + eff_L / 2) <= x_pos <= (x_max - eff_L / 2)
                    x_neg_ok = (x_min + eff_L / 2) <= x_neg <= (x_max - eff_L / 2)
                    y_pos_ok = (y_min + eff_W / 2) <= y_pos <= (y_max - eff_W / 2)
                    y_neg_ok = (y_min + eff_W / 2) <= y_neg <= (y_max - eff_W / 2)

                    # 选择推开距离较小且不越界的方向
                    # 优先选择重叠量较小的方向（最小修正原则）
                    chosen = None
                    if overlap_x <= overlap_y:
                        # 优先 x 方向
                        if x_pos_ok:
                            chosen = ('x', x_pos, overlap_x, p.get('id'))
                        elif x_neg_ok:
                            chosen = ('x', x_neg, overlap_x, p.get('id'))
                        elif y_pos_ok:
                            chosen = ('y', y_pos, overlap_y, p.get('id'))
                        elif y_neg_ok:
                            chosen = ('y', y_neg, overlap_y, p.get('id'))
                    else:
                        # 优先 y 方向
                        if y_pos_ok:
                            chosen = ('y', y_pos, overlap_y, p.get('id'))
                        elif y_neg_ok:
                            chosen = ('y', y_neg, overlap_y, p.get('id'))
                        elif x_pos_ok:
                            chosen = ('x', x_pos, overlap_x, p.get('id'))
                        elif x_neg_ok:
                            chosen = ('x', x_neg, overlap_x, p.get('id'))

                    if chosen is not None:
                        corrections.append(chosen)
                    else:
                        # 两个方向都越界，记录为不可解决
                        unresolvable.append((p.get('id'), overlap_x, overlap_y))

            if not overlap_found:
                break

            # 若存在不可解决的重叠，立即放弃修正，避免死循环
            if unresolvable:
                unresolvable_desc = ', '.join(
                    f'{pid}(ox={ox*1000:.1f}mm, oy={oy*1000:.1f}mm)'
                    for pid, ox, oy in unresolvable)
                self.get_logger().warn(
                    f'修正迭代 {iteration + 1}: 检测到不可解决的重叠 '
                    f'(两个推开方向均越界): {unresolvable_desc}，放弃修正')
                return None

            # 应用修正（取最大修正量，确保所有重叠都被推开）
            x_corrections = [c for c in corrections if c[0] == 'x']
            y_corrections = [c for c in corrections if c[0] == 'y']

            if x_corrections:
                best_x = max(x_corrections, key=lambda c: abs(c[1] - x))
                x = best_x[1]
                self.get_logger().info(
                    f'修正迭代 {iteration + 1}: x={original_x:.4f}→{x:.4f} '
                    f'(推开 {best_x[2] * 1000:.1f}mm 避开 {best_x[3]})')
            if y_corrections:
                best_y = max(y_corrections, key=lambda c: abs(c[1] - y))
                y = best_y[1]
                self.get_logger().info(
                    f'修正迭代 {iteration + 1}: y={original_y:.4f}→{y:.4f} '
                    f'(推开 {best_y[2] * 1000:.1f}mm 避开 {best_y[3]})')

            # 检测周期性振荡（x 或 y 在多个值间来回跳）→ 避免死循环
            cur_pos = (round(x, 4), round(y, 4))
            history.append(cur_pos)
            if len(history) >= 4:
                # 检查最近 4 个位置是否形成周期（A,B,A,B 模式）
                if (history[-1] == history[-3] and
                        history[-2] == history[-4]):
                    self.get_logger().warn(
                        f'修正迭代 {iteration + 1}: 检测到周期性振荡 '
                        f'({history[-4]}↔{history[-3]})，放弃修正')
                    return None

            # 推开后可能又越界，再 clamp（正常情况下不会，因为已过滤越界目标）
            x = max(x_min + eff_L / 2, min(x, x_max - eff_L / 2))
            y = max(y_min + eff_W / 2, min(y, y_max - eff_W / 2))

        # ===== 2.5 贴边吸附：推开后寻找最近的可贴边位置 =====
        # 避免修正后物料散落在区域中央导致中心空隙
        snap_pos = self._snap_to_nearest_edge(
            x, y, eff_L, eff_W, placed,
            x_min, x_max, y_min, y_max, safe_gap)
        if snap_pos is not None:
            sx, sy, snap_desc = snap_pos
            if abs(sx - x) > 1e-6 or abs(sy - y) > 1e-6:
                self.get_logger().info(
                    f'贴边吸附: ({x:.4f},{y:.4f}) → ({sx:.4f},{sy:.4f}) '
                    f'({snap_desc})')
                x, y = sx, sy

        # ===== 3. 最终校验 =====
        corrected_action = {
            'pick_id': pick_id,
            'x': round(x, 4),
            'y': round(y, 4),
            'yaw': round(yaw, 4),
            'reason': action.get('reason', '') + ' [几何监督修正]',
        }

        ok, issues = self._validate_single_step(
            corrected_action, placed, remaining, place_area)
        if ok:
            delta_x = abs(x - original_x) * 1000
            delta_y = abs(y - original_y) * 1000
            self.get_logger().info(
                f'几何监督修正成功: ({original_x:.4f},{original_y:.4f}) → '
                f'({x:.4f},{y:.4f}), 修正量 dx={delta_x:.1f}mm dy={delta_y:.1f}mm')
            corrected_action['source'] = 'vlm_corrected'
            return corrected_action
        else:
            self.get_logger().warn(
                f'几何监督修正后仍不合法: {issues}')
            return None

    def _snap_to_nearest_edge(
        self,
        x: float,
        y: float,
        eff_L: float,
        eff_W: float,
        placed: list,
        x_min: float,
        x_max: float,
        y_min: float,
        y_max: float,
        safe_gap: float,
    ):
        """推开后寻找最近的可贴边位置，避免物料散落在区域中央。

        候选位置：贴每个已放物料的四条边 + 贴区域四条边界。
        选择原则：
          1. 候选位置必须合法（不越界、不重叠）
          2. 在合法候选中，选择距离当前 (x,y) 最近的（最小位移）
          3. 距离相同则优先贴已放物料（优于贴区域边界）
        返回: (new_x, new_y, 描述) 或 None
        """
        candidates = []  # [(new_x, new_y, dist, is_to_box, desc), ...]

        def is_valid(cx, cy):
            """检查候选位置是否合法（不越界 + 不与任何已放物料重叠）"""
            if (cx - eff_L / 2 < x_min - 1e-6 or
                    cx + eff_L / 2 > x_max + 1e-6 or
                    cy - eff_W / 2 < y_min - 1e-6 or
                    cy + eff_W / 2 > y_max + 1e-6):
                return False
            for p in placed:
                p_yaw = float(p.get('yaw', 0.0))
                p_L = float(p.get('length', 0.06))
                p_W = float(p.get('width', 0.06))
                if abs(p_yaw - math.pi / 2) < 1e-3:
                    p_eff_L, p_eff_W = p_W, p_L
                else:
                    p_eff_L, p_eff_W = p_L, p_W
                p_x = float(p.get('x', 0.0))
                p_y = float(p.get('y', 0.0))
                dx = abs(cx - p_x)
                dy = abs(cy - p_y)
                min_dx = (eff_L + p_eff_L) / 2 + safe_gap * 0.5
                min_dy = (eff_W + p_eff_W) / 2 + safe_gap * 0.5
                if dx < min_dx and dy < min_dy:
                    return False
            return True

        # 候选1：贴每个已放物料的四条边
        for p in placed:
            p_yaw = float(p.get('yaw', 0.0))
            p_L = float(p.get('length', 0.06))
            p_W = float(p.get('width', 0.06))
            if abs(p_yaw - math.pi / 2) < 1e-3:
                p_eff_L, p_eff_W = p_W, p_L
            else:
                p_eff_L, p_eff_W = p_L, p_W
            p_x = float(p.get('x', 0.0))
            p_y = float(p.get('y', 0.0))
            p_left = p_x - p_eff_L / 2
            p_right = p_x + p_eff_L / 2
            p_bottom = p_y - p_eff_W / 2
            p_top = p_y + p_eff_W / 2
            pid = p.get('id', '?')

            # 贴 p 左边（本块右边贴 p 左边）
            cand_x = p_left - eff_L / 2 - safe_gap
            if is_valid(cand_x, y):
                d = abs(cand_x - x)
                candidates.append((cand_x, y, d, True,
                                   f'贴{pid}左边 x={p_left:.3f}'))
            # 贴 p 右边（本块左边贴 p 右边）
            cand_x = p_right + eff_L / 2 + safe_gap
            if is_valid(cand_x, y):
                d = abs(cand_x - x)
                candidates.append((cand_x, y, d, True,
                                   f'贴{pid}右边 x={p_right:.3f}'))
            # 贴 p 下边（本块上边贴 p 下边）
            cand_y = p_bottom - eff_W / 2 - safe_gap
            if is_valid(x, cand_y):
                d = abs(cand_y - y)
                candidates.append((x, cand_y, d, True,
                                   f'贴{pid}下边 y={p_bottom:.3f}'))
            # 贴 p 上边（本块下边贴 p 上边）
            cand_y = p_top + eff_W / 2 + safe_gap
            if is_valid(x, cand_y):
                d = abs(cand_y - y)
                candidates.append((x, cand_y, d, True,
                                   f'贴{pid}上边 y={p_top:.3f}'))

        # 候选2：贴区域四条边界
        # 贴左边界
        cand_x = x_min + eff_L / 2
        if is_valid(cand_x, y):
            d = abs(cand_x - x)
            candidates.append((cand_x, y, d, False,
                               f'贴区域左边界 x={x_min:.3f}'))
        # 贴右边界
        cand_x = x_max - eff_L / 2
        if is_valid(cand_x, y):
            d = abs(cand_x - x)
            candidates.append((cand_x, y, d, False,
                               f'贴区域右边界 x={x_max:.3f}'))
        # 贴下边界
        cand_y = y_min + eff_W / 2
        if is_valid(x, cand_y):
            d = abs(cand_y - y)
            candidates.append((x, cand_y, d, False,
                               f'贴区域下边界 y={y_min:.3f}'))
        # 贴上边界
        cand_y = y_max - eff_W / 2
        if is_valid(x, cand_y):
            d = abs(cand_y - y)
            candidates.append((x, cand_y, d, False,
                               f'贴区域上边界 y={y_max:.3f}'))

        if not candidates:
            return None

        # 排序：距离最近优先；距离相同时，贴已放物料优先（is_to_box=True 优先）
        candidates.sort(key=lambda c: (c[2], 0 if c[3] else 1))
        best = candidates[0]
        return (best[0], best[1], best[4])

    def _single_step_fallback(
        self,
        placed: list,
        remaining: list,
        place_area: dict,
    ) -> Dict[str, Any]:
        """单步 fallback：贴边优先扫描空位。

        策略（贴边优先，避免散落中心）：
          1. 优先尝试贴已放物料四条边的候选位置（贴边数越多越优先）
          2. 其次尝试贴区域四条边界
          3. 最后才用网格扫描任意空位兜底
          4. 对每个候选位置尝试 yaw=0 和 yaw=π/2 两种朝向
          5. 找到合法位置即返回
        """
        # 先做全剩余集合前瞻搜索。旧实现只比较“当前再放一块”后的包围盒，
        # 容易过早沿单边长高；6 SKU 规模足以枚举顺序、90°朝向和边线组合。
        lookahead = self._lookahead_fallback_action(
            placed, remaining, place_area)
        if lookahead is not None:
            return lookahead

        cx, cy = place_area.get('center', [0.45, 0.21])
        aw, ah = place_area.get('size', [0.28, 0.30])
        x_min, x_max = cx - aw / 2, cx + aw / 2
        y_min, y_max = cy - ah / 2, cy + ah / 2
        safe_gap = 0.004

        # 预处理 placed 物料的有效包围盒
        placed_boxes = []
        for p in placed:
            p_yaw = float(p.get('yaw', 0.0))
            p_L = float(p.get('length', 0.06))
            p_W = float(p.get('width', 0.06))
            if abs(p_yaw - math.pi / 2) < 1e-3:
                eff_L, eff_W = p_W, p_L
            else:
                eff_L, eff_W = p_L, p_W
            p_x = float(p.get('x', 0.0))
            p_y = float(p.get('y', 0.0))
            placed_boxes.append({
                'id': p.get('id', '?'),
                'x': p_x, 'y': p_y,
                'eff_L': eff_L, 'eff_W': eff_W,
                'x_lo': p_x - eff_L / 2, 'x_hi': p_x + eff_L / 2,
                'y_lo': p_y - eff_W / 2, 'y_hi': p_y + eff_W / 2,
            })

        def overlaps(x: float, y: float, eff_L: float, eff_W: float) -> bool:
            """检查 (x,y) 处尺寸 eff_L×eff_W 的 box 是否与 placed 重叠"""
            for pb in placed_boxes:
                dx = abs(x - pb['x'])
                dy = abs(y - pb['y'])
                min_dx = (eff_L + pb['eff_L']) / 2 + safe_gap
                min_dy = (eff_W + pb['eff_W']) / 2 + safe_gap
                if dx < min_dx and dy < min_dy:
                    return True
            return False

        def in_bounds(x: float, y: float, eff_L: float, eff_W: float) -> bool:
            return (x - eff_L / 2 >= x_min - 1e-6 and
                    x + eff_L / 2 <= x_max + 1e-6 and
                    y - eff_W / 2 >= y_min - 1e-6 and
                    y + eff_W / 2 <= y_max + 1e-6)

        def count_adjacent(x: float, y: float,
                           eff_L: float, eff_W: float) -> int:
            """统计当前候选位置贴住几个已放物料或边界（贴边数）"""
            count = 0
            tol = safe_gap * 2 + 1e-3
            # 贴已放物料
            for pb in placed_boxes:
                # 本块左边贴 pb 右边
                if abs((x - eff_L / 2) - pb['x_hi']) < tol and \
                        not (y + eff_W / 2 < pb['y_lo'] + tol or
                             y - eff_W / 2 > pb['y_hi'] - tol):
                    count += 1
                # 本块右边贴 pb 左边
                elif abs((x + eff_L / 2) - pb['x_lo']) < tol and \
                        not (y + eff_W / 2 < pb['y_lo'] + tol or
                             y - eff_W / 2 > pb['y_hi'] - tol):
                    count += 1
                # 本块下边贴 pb 上边
                if abs((y - eff_W / 2) - pb['y_hi']) < tol and \
                        not (x + eff_L / 2 < pb['x_lo'] + tol or
                             x - eff_L / 2 > pb['x_hi'] - tol):
                    count += 1
                # 本块上边贴 pb 下边
                elif abs((y + eff_W / 2) - pb['y_lo']) < tol and \
                        not (x + eff_L / 2 < pb['x_lo'] + tol or
                             x - eff_L / 2 > pb['x_hi'] - tol):
                    count += 1
            # 贴区域边界
            if abs(x - eff_L / 2 - x_min) < tol:
                count += 1
            if abs(x + eff_L / 2 - x_max) < tol:
                count += 1
            if abs(y - eff_W / 2 - y_min) < tol:
                count += 1
            if abs(y + eff_W / 2 - y_max) < tol:
                count += 1
            return count

        placed_area = sum(
            pb['eff_L'] * pb['eff_W'] for pb in placed_boxes)

        def compactness_score(candidate):
            """候选布局评分：优先最小包围盒空隙，再保持左下角连续填充。"""
            x, y, _, eff_L, eff_W, snap_count, _ = candidate
            x_lo, x_hi = x - eff_L / 2, x + eff_L / 2
            y_lo, y_hi = y - eff_W / 2, y + eff_W / 2
            if placed_boxes:
                x_lo = min(x_lo, min(pb['x_lo'] for pb in placed_boxes))
                x_hi = max(x_hi, max(pb['x_hi'] for pb in placed_boxes))
                y_lo = min(y_lo, min(pb['y_lo'] for pb in placed_boxes))
                y_hi = max(y_hi, max(pb['y_hi'] for pb in placed_boxes))
            bbox_area = max((x_hi - x_lo) * (y_hi - y_lo), 1e-9)
            material_area = placed_area + eff_L * eff_W
            compactness = material_area / bbox_area
            unused_bbox = max(bbox_area - material_area, 0.0)
            anchor_offset = (x_lo - x_min) + (y_lo - y_min)
            # tuple 越小越好。面积相同的首块优先大 SKU；后续优先高紧凑度、
            # 小空隙和靠近 PLACE_AREA 左下角的连续布局。
            return (
                -round(compactness, 8),
                round(unused_bbox, 8),
                -round(eff_L * eff_W, 8),
                round(anchor_offset, 8),
                round(y_hi - y_lo, 8),
                round(x_hi - x_lo, 8),
                -snap_count,
            )

        def try_place(r):
            """对一个剩余物料 r，按"贴边优先"找候选位置。
            返回 (x, y, yaw, eff_L, eff_W, snap_count, desc) 或 None"""
            L = float(r.get('length', 0.06))
            W = float(r.get('width', 0.06))
            orientations = [
                (0.0, L, W),
                (math.pi / 2, W, L),
            ]
            candidates = []  # (x, y, yaw, eff_L, eff_W, snap_count, desc)

            # 候选1：贴每个已放物料的四条边
            for pb in placed_boxes:
                pid = pb['id']
                for yaw, eff_L, eff_W in orientations:
                    # 贴 pb 右边（本块左边贴 pb 右边 x_hi）
                    cand_x = pb['x_hi'] + eff_L / 2 + safe_gap
                    if in_bounds(cand_x, pb['y'], eff_L, eff_W) and \
                            not overlaps(cand_x, pb['y'], eff_L, eff_W):
                        sc = count_adjacent(cand_x, pb['y'], eff_L, eff_W)
                        candidates.append((
                            cand_x, pb['y'], yaw, eff_L, eff_W, sc,
                            f'贴{pid}右边'))
                    # 贴 pb 左边
                    cand_x = pb['x_lo'] - eff_L / 2 - safe_gap
                    if in_bounds(cand_x, pb['y'], eff_L, eff_W) and \
                            not overlaps(cand_x, pb['y'], eff_L, eff_W):
                        sc = count_adjacent(cand_x, pb['y'], eff_L, eff_W)
                        candidates.append((
                            cand_x, pb['y'], yaw, eff_L, eff_W, sc,
                            f'贴{pid}左边'))
                    # 贴 pb 上边
                    cand_y = pb['y_hi'] + eff_W / 2 + safe_gap
                    if in_bounds(pb['x'], cand_y, eff_L, eff_W) and \
                            not overlaps(pb['x'], cand_y, eff_L, eff_W):
                        sc = count_adjacent(pb['x'], cand_y, eff_L, eff_W)
                        candidates.append((
                            pb['x'], cand_y, yaw, eff_L, eff_W, sc,
                            f'贴{pid}上边'))
                    # 贴 pb 下边
                    cand_y = pb['y_lo'] - eff_W / 2 - safe_gap
                    if in_bounds(pb['x'], cand_y, eff_L, eff_W) and \
                            not overlaps(pb['x'], cand_y, eff_L, eff_W):
                        sc = count_adjacent(pb['x'], cand_y, eff_L, eff_W)
                        candidates.append((
                            pb['x'], cand_y, yaw, eff_L, eff_W, sc,
                            f'贴{pid}下边'))

            # 候选2：贴区域四条边界
            for yaw, eff_L, eff_W in orientations:
                # 贴左边界
                cand_x = x_min + eff_L / 2
                for cand_y in [y_min + eff_W / 2, y_max - eff_W / 2,
                               (y_min + y_max) / 2]:
                    if in_bounds(cand_x, cand_y, eff_L, eff_W) and \
                            not overlaps(cand_x, cand_y, eff_L, eff_W):
                        sc = count_adjacent(cand_x, cand_y, eff_L, eff_W)
                        candidates.append((
                            cand_x, cand_y, yaw, eff_L, eff_W, sc,
                            '贴区域左边界'))
                # 贴右边界
                cand_x = x_max - eff_L / 2
                for cand_y in [y_min + eff_W / 2, y_max - eff_W / 2,
                               (y_min + y_max) / 2]:
                    if in_bounds(cand_x, cand_y, eff_L, eff_W) and \
                            not overlaps(cand_x, cand_y, eff_L, eff_W):
                        sc = count_adjacent(cand_x, cand_y, eff_L, eff_W)
                        candidates.append((
                            cand_x, cand_y, yaw, eff_L, eff_W, sc,
                            '贴区域右边界'))
                # 贴下边界
                cand_y = y_min + eff_W / 2
                for cand_x in [x_min + eff_L / 2, x_max - eff_L / 2,
                               (x_min + x_max) / 2]:
                    if in_bounds(cand_x, cand_y, eff_L, eff_W) and \
                            not overlaps(cand_x, cand_y, eff_L, eff_W):
                        sc = count_adjacent(cand_x, cand_y, eff_L, eff_W)
                        candidates.append((
                            cand_x, cand_y, yaw, eff_L, eff_W, sc,
                            '贴区域下边界'))
                # 贴上边界
                cand_y = y_max - eff_W / 2
                for cand_x in [x_min + eff_L / 2, x_max - eff_L / 2,
                               (x_min + x_max) / 2]:
                    if in_bounds(cand_x, cand_y, eff_L, eff_W) and \
                            not overlaps(cand_x, cand_y, eff_L, eff_W):
                        sc = count_adjacent(cand_x, cand_y, eff_L, eff_W)
                        candidates.append((
                            cand_x, cand_y, yaw, eff_L, eff_W, sc,
                            '贴区域上边界'))

                # 候选3：现有矩形边线的笛卡尔组合。只用“与某块中心对齐”
                # 会错过角点填缝；组合左右/上下边线后，可以把新块塞入垛体
                # 包围盒内部的矩形空洞，而不是不断向单一方向长高。
                x_candidates = [
                    x_min + eff_L / 2,
                    x_max - eff_L / 2,
                ]
                y_candidates = [
                    y_min + eff_W / 2,
                    y_max - eff_W / 2,
                ]
                for pb in placed_boxes:
                    x_candidates.extend([
                        pb['x_lo'] + eff_L / 2,
                        pb['x_hi'] - eff_L / 2,
                        pb['x_hi'] + eff_L / 2 + safe_gap,
                        pb['x_lo'] - eff_L / 2 - safe_gap,
                    ])
                    y_candidates.extend([
                        pb['y_lo'] + eff_W / 2,
                        pb['y_hi'] - eff_W / 2,
                        pb['y_hi'] + eff_W / 2 + safe_gap,
                        pb['y_lo'] - eff_W / 2 - safe_gap,
                    ])
                for cand_x in set(round(v, 6) for v in x_candidates):
                    for cand_y in set(round(v, 6) for v in y_candidates):
                        if not in_bounds(
                                cand_x, cand_y, eff_L, eff_W):
                            continue
                        if overlaps(cand_x, cand_y, eff_L, eff_W):
                            continue
                        sc = count_adjacent(
                            cand_x, cand_y, eff_L, eff_W)
                        if placed_boxes and sc == 0:
                            continue
                        candidates.append((
                            cand_x, cand_y, yaw, eff_L, eff_W, sc,
                            '矩形边线组合填缝'))

            if not candidates:
                return None
            candidates.sort(key=compactness_score)
            best = candidates[0]
            return best

        # 对所有 remaining 同时求候选，不再固定拿列表第一块；选择能让
        # “物料面积/新包围盒面积”最大的物料与朝向，减少碎片化空隙。
        feasible = []
        for r in remaining:
            result = try_place(r)
            if result is not None:
                feasible.append((result, r))
        if feasible:
            feasible.sort(key=lambda item: compactness_score(item[0]))
            result, r = feasible[0]
            bx, by, byaw, _, _, snap_cnt, desc = result
            compactness = -compactness_score(result)[0]
            self.get_logger().info(
                f'fallback 紧凑候选: {r.get("id")} → '
                f'({bx:.4f},{by:.4f}), yaw={byaw:.4f}, '
                f'布局紧凑度={compactness:.3f}, 贴边数={snap_cnt} ({desc})')
            return {
                'pick_id': r.get('id'),
                'x': round(bx, 4),
                'y': round(by, 4),
                'yaw': round(byaw, 4),
                'reason': (
                    f'fallback: 最大化增量紧凑度={compactness:.3f}'
                    f'({desc},贴边数{snap_cnt})'),
            }

        # 候选3：网格扫描兜底（贴边候选全部失败时使用）
        grid = 0.01
        for r in remaining:
            L = float(r.get('length', 0.06))
            W = float(r.get('width', 0.06))
            orientations = [
                (0.0, L, W),
                (math.pi / 2, W, L),
            ]
            scan_y = y_min
            while scan_y + 0.001 < y_max:
                scan_x = x_min
                while scan_x + 0.001 < x_max:
                    for yaw, eff_L, eff_W in orientations:
                        cx_c = scan_x + eff_L / 2
                        cy_c = scan_y + eff_W / 2
                        if not in_bounds(cx_c, cy_c, eff_L, eff_W):
                            continue
                        if overlaps(cx_c, cy_c, eff_L, eff_W):
                            continue
                        self.get_logger().info(
                            f'fallback 网格扫描找到合法位置: {r.get("id")} → '
                            f'({cx_c:.4f},{cy_c:.4f}), yaw={yaw:.4f}')
                        return {
                            'pick_id': r.get('id'),
                            'x': round(cx_c, 4),
                            'y': round(cy_c, 4),
                            'yaw': round(yaw, 4),
                            'reason': 'fallback: 网格扫描空位',
                        }
                    scan_x += grid
                scan_y += grid

        # 兜底：取 remaining 第一个，放在区域中心（可能重叠，但至少不越界）
        self.get_logger().warn(
            'fallback 扫描未找到合法空位，使用区域中心兜底')
        return {
            'pick_id': remaining[0].get('id'),
            'x': round(cx, 4),
            'y': round(cy, 4),
            'yaw': 0.0,
            'reason': 'fallback: 区域中心兜底（无合法空位）',
        }

    def _lookahead_fallback_action(
        self,
        placed: list,
        remaining: list,
        place_area: dict,
    ) -> Optional[Dict[str, Any]]:
        """对所有剩余 SKU 做确定性二维前瞻搜索，返回最优计划的首步。

        候选只取 PLACE_AREA 左/下边界及现有矩形的右/上边线，搜索所有
        物料顺序和 0/90° 朝向。目标按最终最小包围盒面积排序，而不是按
        单步局部紧凑度排序。物料数量为 6 时搜索规模约 10^6 节点。
        """
        if not remaining:
            return None

        cx, cy = place_area.get('center', [0.45, 0.21])
        aw, ah = place_area.get('size', [0.28, 0.30])
        x_min, x_max = cx - aw / 2, cx + aw / 2
        y_min, y_max = cy - ah / 2, cy + ah / 2
        safe_gap = 0.004
        geometry_tol = 1e-5  # 0.01mm，吸收 Gazebo 静置后的纳米/微米级漂移

        fixed = []
        for p in placed:
            yaw = float(p.get('yaw', 0.0))
            length = float(p.get('length', 0.06))
            width = float(p.get('width', 0.06))
            if abs(yaw - math.pi / 2) < 1e-3:
                eff_l, eff_w = width, length
            else:
                eff_l, eff_w = length, width
            px = float(p.get('x', 0.0))
            py = float(p.get('y', 0.0))
            fixed.append({
                'id': p.get('id', '?'),
                'x_lo': px - eff_l / 2,
                'x_hi': px + eff_l / 2,
                'y_lo': py - eff_w / 2,
                'y_hi': py + eff_w / 2,
            })

        total_material_area = sum(
            (r['x_hi'] - r['x_lo']) * (r['y_hi'] - r['y_lo'])
            for r in fixed)
        total_material_area += sum(
            float(r.get('length', 0.06)) *
            float(r.get('width', 0.06)) for r in remaining)

        best_score = None
        best_sequence = None
        node_count = 0
        max_nodes = 1500000

        def bounds(rectangles):
            return (
                min(r['x_lo'] for r in rectangles),
                max(r['x_hi'] for r in rectangles),
                min(r['y_lo'] for r in rectangles),
                max(r['y_hi'] for r in rectangles),
            )

        def overlaps(candidate, rectangles):
            for other in rectangles:
                separated = (
                    candidate['x_hi'] + safe_gap <=
                    other['x_lo'] + geometry_tol or
                    other['x_hi'] + safe_gap <=
                    candidate['x_lo'] + geometry_tol or
                    candidate['y_hi'] + safe_gap <=
                    other['y_lo'] + geometry_tol or
                    other['y_hi'] + safe_gap <=
                    candidate['y_lo'] + geometry_tol)
                if not separated:
                    return True
            return False

        def dfs(rectangles, left, sequence):
            nonlocal node_count, best_score, best_sequence
            node_count += 1
            if node_count > max_nodes:
                return

            if rectangles:
                bx0, bx1, by0, by1 = bounds(rectangles)
                current_area = (bx1 - bx0) * (by1 - by0)
                if best_score is not None and \
                        current_area > best_score[0] + 1e-12:
                    return

            if not left:
                bx0, bx1, by0, by1 = bounds(rectangles)
                bw, bh = bx1 - bx0, by1 - by0
                bbox_area = bw * bh
                # 面积优先；相同面积时优先短边更大、周长更小的近方形垛堆。
                score = (
                    round(bbox_area, 12),
                    round(max(bw, bh), 12),
                    round(bw + bh, 12),
                    -round(
                        sequence[0]['length'] * sequence[0]['width'], 12),
                    tuple(item['id'] for item in sequence),
                )
                if best_score is None or score < best_score:
                    best_score = score
                    best_sequence = [dict(item) for item in sequence]
                return

            xs = {round(x_min, 9)}
            ys = {round(y_min, 9)}
            for rect in rectangles:
                xs.add(round(rect['x_hi'] + safe_gap, 9))
                ys.add(round(rect['y_hi'] + safe_gap, 9))

            # 大面积优先只影响遍历顺序和等价最优解，不限制最终组合。
            ordered = sorted(
                left,
                key=lambda r: (
                    -float(r.get('length', 0.06)) *
                    float(r.get('width', 0.06)),
                    str(r.get('id', ''))))
            for item in ordered:
                length = float(item.get('length', 0.06))
                width = float(item.get('width', 0.06))
                orientations = [(0.0, length, width)]
                if abs(length - width) > 1e-9:
                    orientations.append((math.pi / 2, width, length))
                rest = [r for r in left if r is not item]
                for yaw, eff_l, eff_w in orientations:
                    for x_lo in sorted(xs):
                        for y_lo in sorted(ys):
                            candidate = {
                                'id': item.get('id'),
                                'x_lo': x_lo,
                                'x_hi': x_lo + eff_l,
                                'y_lo': y_lo,
                                'y_hi': y_lo + eff_w,
                                'yaw': yaw,
                                'length': length,
                                'width': width,
                            }
                            if candidate['x_hi'] > x_max + 1e-9 or \
                                    candidate['y_hi'] > y_max + 1e-9:
                                continue
                            if overlaps(candidate, rectangles):
                                continue
                            dfs(
                                rectangles + [candidate], rest,
                                sequence + [candidate])

        dfs(fixed, list(remaining), [])
        if not best_sequence:
            self.get_logger().warn(
                f'fallback 前瞻搜索无解或达到节点上限 '
                f'({node_count}/{max_nodes})，回退单步候选')
            return None

        first = best_sequence[0]
        bbox_area = best_score[0]
        compactness = total_material_area / max(bbox_area, 1e-9)
        x = (first['x_lo'] + first['x_hi']) / 2
        y = (first['y_lo'] + first['y_hi']) / 2
        order = '→'.join(item['id'] for item in best_sequence)
        self.get_logger().info(
            f'fallback 全局前瞻: nodes={node_count}, order={order}, '
            f'最终bbox={bbox_area:.6f}m², 紧凑度={compactness:.3f}; '
            f'next={first["id"]}@({x:.4f},{y:.4f}), '
            f'yaw={first["yaw"]:.4f}')
        return {
            'pick_id': first['id'],
            'x': round(x, 4),
            'y': round(y, 4),
            'yaw': round(first['yaw'], 4),
            'reason': (
                f'fallback lookahead: final_bbox={bbox_area:.6f}m2, '
                f'compactness={compactness:.3f}, order={order}'),
        }

    def _latch_republish(self) -> None:
        """周期重发缓存 plan，让后启动的订阅者也能拿到"""
        if not self._plan_latch:
            return
        if self._cached_plan_json is None:
            return
        self._publish_plan(self._cached_plan_json)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = VlmPlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
