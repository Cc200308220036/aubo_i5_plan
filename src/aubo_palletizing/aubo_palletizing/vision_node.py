"""
RGB-D 深度几何视觉定位节点

功能：
1. 订阅 Pick 区域 RGB-D 相机（/pick_camera/depth, /pick_camera/rgb/camera_info）
2. 深度图反投影 → 相机坐标点云 → TF 转换到 world 坐标系
3. 裁剪 Pick ROI，去除地面，保留物料块点云
4. 投影为俯视 heightmap，基于几何高度分割 box
5. 输出每个 box 的 x/y 坐标到 /palletizing/detected_blocks
6. 发布调试图像

阶段三多 SKU 扩展（multi_sku=True）：
  7. 对每个 box 的 heightmap mask 用 minAreaRect 估计物理尺寸
  8. 与 SKU_CATALOG 匹配获取精确长宽
  9. 将 heightmap mask 反投影到 RGB 空间，生成 SoM 标注图
  10. 发布 scene_info JSON（供 VLM 规划消费）

不使用颜色分割，仅基于 depth / heightmap / geometry。
"""
import json
import numpy as np
import math
import cv2

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy,
)
from rclpy.callback_groups import ReentrantCallbackGroup

from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PoseArray, Pose
from std_msgs.msg import String
from cv_bridge import CvBridge
from tf2_ros import TransformException, Buffer, TransformListener, StaticTransformBroadcaster
from geometry_msgs.msg import TransformStamped

from aubo_palletizing.pallet_positions import (
    BLOCK_NAMES_VLM, BOX_HEIGHT, PLACE_AREA,
)
from aubo_palletizing.size_estimator import estimate_and_match
from aubo_palletizing.marked_image import draw_som_with_size_info

# ===== 参数 =====
# Pick ROI（world 坐标系，单位 m）
# 覆盖 spawn_boxes_node 的随机生成范围 X=[0.20,0.60] Y=[-0.38,-0.02]，留余量
# 多SKU模式下最大box 0.12×0.10m，ROI需比spawn范围多出半box宽度
ROI_X_MIN, ROI_X_MAX = 0.10, 0.72
ROI_Y_MIN, ROI_Y_MAX = -0.45, 0.05
ROI_Z_MIN, ROI_Z_MAX = -0.01, 0.12

# 物料块高度阈值（world z，box 中心 z=0.03m，顶面 z=0.06m）
# 地面点 z≈0，物料块 z≈0.03~0.06
HEIGHT_MIN = 0.015
HEIGHT_MAX = 0.080

# Heightmap 分辨率
HEIGHTMAP_RES = 0.002  # 2mm

# 连通域面积范围（阶段二：box 0.06×0.06m → ~30×30=900 像素）
AREA_MIN = 150
AREA_MAX = 1800

# 阶段三多 SKU 面积范围
# 最小 sku_0 0.06×0.06 → 30×30=900；最大 sku_4 0.10×0.10 → 50×50=2500
# 留余量：高度图边缘点不完整，实际面积偏小
AREA_MIN_MULTI = 300
AREA_MAX_MULTI = 4000

# 预期检测 box 数量
EXPECTED_BOXES = 4
EXPECTED_BOXES_MULTI = 6

# box 中心 z 固定值（放在地面上）
BOX_HALF = 0.03

# box 名称（阶段二，与 pallet_positions.py 一致）
BLOCK_NAMES = ['box_0', 'box_1', 'box_2', 'box_3']


class AuboRgbdVisionNode(Node):
    def __init__(self):
        super().__init__('aubo_rgbd_vision')

        # CV Bridge
        self._bridge = CvBridge()

        # ===== 阶段三参数：multi_sku 模式 =====
        self.declare_parameter('multi_sku', False)
        self._multi_sku = self.get_parameter('multi_sku').value
        if self._multi_sku:
            self._expected_boxes = EXPECTED_BOXES_MULTI
            self._block_names = BLOCK_NAMES_VLM
            self._area_min = AREA_MIN_MULTI
            self._area_max = AREA_MAX_MULTI
            self.get_logger().info(
                f'Multi-SKU mode: expect {self._expected_boxes} boxes, '
                f'area range [{self._area_min}, {self._area_max}]')
        else:
            self._expected_boxes = EXPECTED_BOXES
            self._block_names = BLOCK_NAMES
            self._area_min = AREA_MIN
            self._area_max = AREA_MAX

        # TF
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        # 发布静态 TF（确保单独运行时也能工作）
        self._static_tf_broadcaster = StaticTransformBroadcaster(self)
        self._publish_camera_tf()

        # 相机内参
        self._camera_matrix = None
        self._camera_info_received = False

        # 统计
        self._frame_count = 0
        self._publish_count = 0
        self._last_diag_time = 0.0
        self._last_log_time = 0.0

        # QoS: 图像用 BEST_EFFORT，camera_info 尝试 RELIABLE 和 BEST_EFFORT
        qos_best_effort = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST, depth=1)
        qos_reliable = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST, depth=1)

        # 单独订阅（message_filters 在 Gazebo QoS 下无法同步）
        self._latest_depth = None
        self._latest_depth_stamp = None
        self._camera_matrix = None
        self._camera_info_received = False

        cb_group = ReentrantCallbackGroup()
        self._depth_sub = self.create_subscription(
            Image, '/pick_camera/depth/image_raw',
            self._depth_callback, qos_profile=qos_best_effort,
            callback_group=cb_group)
        # camera_info: 同时用 RELIABLE 和 BEST_EFFORT 订阅，确保能收到
        self._info_sub = self.create_subscription(
            CameraInfo, '/pick_camera/rgb/camera_info',
            self._info_callback, qos_profile=qos_reliable,
            callback_group=cb_group)
        self._info_be_sub = self.create_subscription(
            CameraInfo, '/pick_camera/rgb/camera_info',
            self._info_callback, qos_profile=qos_best_effort,
            callback_group=cb_group)
        # RGB 仅用于调试图像
        self._rgb_sub = self.create_subscription(
            Image, '/pick_camera/rgb/image_raw',
            self._rgb_callback, qos_profile=qos_best_effort,
            callback_group=cb_group)
        self._latest_rgb = None

        # 发布检测结果
        self._detected_pub = self.create_publisher(
            PoseArray, '/palletizing/detected_blocks', 1)

        # 发布调试图像
        self._heightmap_pub = self.create_publisher(
            Image, '/palletizing/debug/heightmap', 1)
        self._mask_pub = self.create_publisher(
            Image, '/palletizing/debug/block_mask', 1)
        self._marked_pub = self.create_publisher(
            Image, '/palletizing/debug/marked_image', 1)

        # ===== 阶段三新发布器 =====
        # scene_info JSON（供 VLM 规划消费）
        self._scene_info_pub = self.create_publisher(
            String, '/palletizing/scene_info', 1)
        # SoM 标注图（供 VLM 视觉输入）
        self._som_marked_pub = self.create_publisher(
            Image, '/palletizing/marked_image', 1)
        # Place 区域 RGB-D 组合裁剪图（左 RGB，右深度换算的世界高度）
        self._place_rgbd_pub = self.create_publisher(
            Image, '/palletizing/place_rgbd_image', 1)
        final_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1)
        self._final_place_rgbd_pub = self.create_publisher(
            Image, '/palletizing/final_place_rgbd_image', final_qos)
        self._final_capture_ready_pub = self.create_publisher(
            String, '/palletizing/final_capture_ready', 1)
        self._final_capture_requested = False
        self._final_capture_req_sub = self.create_subscription(
            String, '/palletizing/final_capture_request',
            self._final_capture_request_callback, 1)
        self._place_capture_ready_pub = self.create_publisher(
            String, '/palletizing/place_capture_ready', 1)
        self._place_capture_requested = False
        self._place_capture_req_sub = self.create_subscription(
            String, '/palletizing/place_capture_request',
            self._place_capture_request_callback, 1)

        # 诊断定时器：每 5 秒打印一次状态
        self._diag_timer = self.create_timer(5.0, self._diag_callback)

        # 订阅 spawn 位置（用于对比视觉检测精度）
        self._spawn_poses = {}  # {box_name: (x, y)}
        self._spawn_sub = self.create_subscription(
            PoseArray, '/palletizing/spawn_positions',
            self._spawn_callback, 1)

        self.get_logger().info(
            'AuboRgbdVisionNode started, waiting for /pick_camera data...')

    def _final_capture_request_callback(self, msg):
        self._final_capture_requested = True
        self.get_logger().info(
            'Final capture requested; waiting for next aligned RGB-D frame')

    def _place_capture_request_callback(self, msg):
        self._place_capture_requested = True
        self.get_logger().info(
            'Intermediate PLACE_AREA capture requested; waiting for next '
            'aligned RGB-D frame')

    def _publish_camera_tf(self):
        """发布相机静态 TF，确保单独运行时也能获取坐标变换"""
        # world → pick_rgbd_camera_link
        # 相机位置: (0.58, -0.15, 1.14), pitch=π/2 (垂直朝下看)
        # RPY(0, π/2, 0) → q = (0, 0.7071, 0, 0.7071)
        t1 = TransformStamped()
        t1.header.frame_id = 'world'
        t1.header.stamp = self.get_clock().now().to_msg()
        t1.child_frame_id = 'pick_rgbd_camera_link'
        t1.transform.translation.x = 0.58
        t1.transform.translation.y = -0.15
        t1.transform.translation.z = 1.14
        t1.transform.rotation.x = 0.0000
        t1.transform.rotation.y = 0.7071
        t1.transform.rotation.z = 0.0000
        t1.transform.rotation.w = 0.7071

        # pick_rgbd_camera_link → pick_rgbd_camera_optical_frame
        # 光学坐标系 (x=右, y=下, z=前) 相对于 link 坐标系 (x=前, y=左, z=上)
        # 旋转四元数: q = (w=0.5, x=-0.5, y=0.5, z=-0.5)
        t2 = TransformStamped()
        t2.header.frame_id = 'pick_rgbd_camera_link'
        t2.header.stamp = self.get_clock().now().to_msg()
        t2.child_frame_id = 'pick_rgbd_camera_optical_frame'
        t2.transform.rotation.x = -0.5
        t2.transform.rotation.y = 0.5
        t2.transform.rotation.z = -0.5
        t2.transform.rotation.w = 0.5

        self._static_tf_broadcaster.sendTransform([t1, t2])
        self.get_logger().info('Published camera static TFs')

    def _depth_callback(self, msg):
        """收到深度图，触发处理"""
        if self._camera_matrix is None:
            return
        self._process_frame(msg)

    def _info_callback(self, msg):
        """收到相机内参（缓存）"""
        if not self._camera_info_received:
            self._camera_matrix = np.array(msg.k).reshape(3, 3)
            self._camera_info_received = True
            self.get_logger().info(
                f'Camera info: fx={msg.k[0]:.1f}, fy={msg.k[4]:.1f}')

    def _rgb_callback(self, msg):
        """缓存最新 RGB 图像（用于调试图像叠加）"""
        self._latest_rgb = msg

    def _diag_callback(self):
        """定期诊断：仅在无数据时警告"""
        if self._frame_count > 0:
            return

        depth_pub = self.count_publishers('/pick_camera/depth/image_raw')
        info_pub = self.count_publishers('/pick_camera/rgb/camera_info')

        problems = []
        if depth_pub == 0:
            problems.append('No depth publisher')
        if info_pub == 0:
            problems.append('No camera_info publisher')
        if not self._camera_info_received:
            problems.append('camera_info not received yet')
        tf_ok = self._tf_buffer.can_transform(
            'world', 'pick_rgbd_camera_optical_frame', rclpy.time.Time())
        if not tf_ok:
            problems.append('No TF world->pick_rgbd_camera')

        if problems:
            self.get_logger().warn(
                f'Waiting for data: {", ".join(problems)}')

    def _spawn_callback(self, msg):
        """接收 spawn 位置，用于与视觉检测结果对比"""
        box_names = msg.header.frame_id.split(',')
        self._spawn_poses = {}
        for name, pose in zip(box_names, msg.poses):
            self._spawn_poses[name] = (pose.position.x, pose.position.y)

    def _process_frame(self, depth_msg):
        """处理单帧深度图"""
        self._frame_count += 1

        if self._camera_matrix is None:
            return

        # 提取相机内参
        fx = self._camera_matrix[0, 0]
        fy = self._camera_matrix[1, 1]
        cx = self._camera_matrix[0, 2]
        cy = self._camera_matrix[1, 2]

        # 2. cv_bridge 转换深度图
        try:
            depth_img = self._bridge.imgmsg_to_cv2(
                depth_msg, desired_encoding='passthrough')
        except Exception as e:
            self.get_logger().error(f'Depth conversion error: {e}')
            return

        # 3. 深度图转 float32（单位 m）
        if depth_msg.encoding in ('16UC1', 'mono16', '16UC3'):
            depth_m = depth_img.astype(np.float32) / 1000.0
        elif depth_msg.encoding in ('32FC1', '64FC1', '32FC3'):
            depth_m = depth_img.astype(np.float32)
        else:
            depth_m = depth_img.astype(np.float32)
            if depth_m.max() > 10.0:
                depth_m = depth_m / 1000.0

        # 检查深度图是否全零
        valid_depth_count = np.count_nonzero(depth_m > 0.01)
        if valid_depth_count < 10:
            self.get_logger().warn(
                f'Depth image nearly empty: {valid_depth_count} valid pixels',
                throttle_duration_sec=30.0)
            return

        # 4. 获取 TF: pick_rgbd_camera_optical_frame → world
        tf = None
        for frame_name in ['pick_rgbd_camera_optical_frame',
                           'pick_rgbd_camera_link']:
            try:
                tf = self._tf_buffer.lookup_transform(
                    'world', frame_name,
                    rclpy.time.Time(),
                    timeout=rclpy.duration.Duration(seconds=0.05))
                break
            except TransformException:
                continue

        if tf is None:
            self.get_logger().warn(
                'Cannot get pick_rgbd_camera TF, skipping frame',
                throttle_duration_sec=10.0)
            return

        # 提取变换矩阵
        t = tf.transform.translation
        q = tf.transform.rotation
        R = self._quat_to_rot(q.w, q.x, q.y, q.z)
        T_cam_to_world = np.eye(4)
        T_cam_to_world[:3, :3] = R
        T_cam_to_world[:3, 3] = [t.x, t.y, t.z]

        # Place RGB-D 反馈不依赖 Pick 区检测是否成功，应在后续各种 early
        # return 之前发布，确保机械臂遮挡或只剩少量箱体时仍能更新垛面图。
        rgb_img = None
        if self._latest_rgb is not None:
            try:
                rgb_img = self._bridge.imgmsg_to_cv2(
                    self._latest_rgb, desired_encoding='bgr8')
            except Exception:
                pass
        if self._multi_sku and rgb_img is not None:
            self._publish_place_rgbd_crop(
                rgb_img, depth_m, T_cam_to_world)

        # 5. 深度图反投影为相机坐标点云
        h, w = depth_m.shape
        u_coords, v_coords = np.meshgrid(
            np.arange(w), np.arange(h))
        u_coords = u_coords.astype(np.float32)
        v_coords = v_coords.astype(np.float32)

        # 有效深度掩码（相机在1.10m高度，地面在1.10m深度，机械臂在0.4m深度）
        valid = (depth_m > 0.1) & (depth_m < 2.0)
        z_cam = np.where(valid, depth_m, 0.0)

        # 反投影
        x_cam = (u_coords - cx) * z_cam / fx
        y_cam = (v_coords - cy) * z_cam / fy

        # 6. 转换到 world 坐标系
        valid_mask = valid & (z_cam > 0)
        valid_idx = np.where(valid_mask)

        if len(valid_idx[0]) < 100:
            self.get_logger().warn(
                f'Too few valid depth pixels: {len(valid_idx[0])}',
                throttle_duration_sec=30.0)
            return

        pts_cam = np.stack([
            x_cam[valid_idx],
            y_cam[valid_idx],
            z_cam[valid_idx],
            np.ones(len(valid_idx[0]))
        ], axis=0)

        pts_world = T_cam_to_world @ pts_cam
        wx = pts_world[0]
        wy = pts_world[1]
        wz = pts_world[2]

        # 6.5 过滤机械臂点云：只保留 z < 0.15m 的点（地面和物料块）
        # 机械臂和支架在 z > 0.15m，物料块在 z < 0.08m
        arm_filter = wz < 0.15
        wx = wx[arm_filter]
        wy = wy[arm_filter]
        wz = wz[arm_filter]

        if len(wx) < 50:
            self.get_logger().warn(
                f'After arm filter too few points: {len(wx)}',
                throttle_duration_sec=30.0)
            return

        # 7. 裁剪 Pick ROI
        roi_mask = (
            (wx >= ROI_X_MIN) & (wx <= ROI_X_MAX) &
            (wy >= ROI_Y_MIN) & (wy <= ROI_Y_MAX) &
            (wz >= ROI_Z_MIN) & (wz <= ROI_Z_MAX)
        )
        wx_roi = wx[roi_mask]
        wy_roi = wy[roi_mask]
        wz_roi = wz[roi_mask]

        if len(wx_roi) < 50:
            self.get_logger().warn(
                f'ROI too few points: {len(wx_roi)}',
                throttle_duration_sec=30.0)
            return

        # ROI 内 z 值分布诊断（仅首帧）
        if self._frame_count == 1:
            z_bins_diag = [(0.0, 0.01), (0.01, 0.02), (0.02, 0.03),
                           (0.03, 0.04), (0.04, 0.05), (0.05, 0.06),
                           (0.06, 0.07), (0.07, 0.08), (0.08, 0.10),
                           (0.10, 0.15), (0.15, 0.50)]
            z_diag = ' | '.join(
                f'[{lo:.2f},{hi:.2f})={np.count_nonzero((wz_roi >= lo) & (wz_roi < hi))}'
                for lo, hi in z_bins_diag)
            self.get_logger().info(f'ROI z histogram: {z_diag}')

        # 8. 去除地面，只保留物料块点
        block_mask = (wz_roi > HEIGHT_MIN) & (wz_roi < HEIGHT_MAX)
        wx_b = wx_roi[block_mask]
        wy_b = wy_roi[block_mask]
        wz_b = wz_roi[block_mask]

        if len(wx_b) < 30:
            self.get_logger().warn(
                f'Block points too few: {len(wx_b)}',
                throttle_duration_sec=30.0)
            return

        # 9. 构建 heightmap
        x_bins = int((ROI_X_MAX - ROI_X_MIN) / HEIGHTMAP_RES)
        y_bins = int((ROI_Y_MAX - ROI_Y_MIN) / HEIGHTMAP_RES)

        heightmap = np.zeros((y_bins, x_bins), dtype=np.float32)

        xi = ((wx_b - ROI_X_MIN) / HEIGHTMAP_RES).astype(np.int32)
        yi = ((wy_b - ROI_Y_MIN) / HEIGHTMAP_RES).astype(np.int32)

        valid_idx2 = (xi >= 0) & (xi < x_bins) & (yi >= 0) & (yi < y_bins)
        xi = xi[valid_idx2]
        yi = yi[valid_idx2]
        wz_b2 = wz_b[valid_idx2]

        np.maximum.at(heightmap, (yi, xi), wz_b2)

        # 10. 阈值分割
        binary = (heightmap > HEIGHT_MIN).astype(np.uint8)

        # 形态学去噪
        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
        binary = cv2.morphologyEx(binary, cv2.MORPH_OPEN, kernel)
        binary = cv2.morphologyEx(binary, cv2.MORPH_CLOSE, kernel)

        # 11. 连通域分割
        num_labels, labels, stats, centroids = cv2.connectedComponentsWithStats(
            binary, connectivity=8)

        # 12. 按面积过滤，提取 box
        boxes = []
        for i in range(1, num_labels):
            area = stats[i, cv2.CC_STAT_AREA]
            if area < self._area_min or area > self._area_max:
                continue

            cx_pix = centroids[i][0]
            cy_pix = centroids[i][1]

            x_world = ROI_X_MIN + cx_pix * HEIGHTMAP_RES
            y_world = ROI_Y_MIN + cy_pix * HEIGHTMAP_RES

            box = {
                'id': len(boxes),
                'label': i,
                'x': x_world,
                'y': y_world,
                'area': area,
                'cx_pix': cx_pix,
                'cy_pix': cy_pix,
            }

            # 阶段三：提取 heightmap mask 并估计尺寸
            if self._multi_sku:
                hm_mask = (labels == i).astype(np.uint8)
                box['hm_mask'] = hm_mask
                size_info = estimate_and_match(hm_mask, HEIGHTMAP_RES)
                # size_info 为 None 时（mask 过小）用连通域面积 fallback，
                # 确保所有检测到的 box 都进入 scene_info
                if size_info is None:
                    side = max(
                        math.sqrt(area) * HEIGHTMAP_RES, 0.05)
                    size_info = {
                        'estimated_length': float(side),
                        'estimated_width': float(side),
                        'angle': 0.0,
                        'sku_id': None,
                        'sku_length': None,
                        'sku_width': None,
                        'height': None,
                        'match_error': float('inf'),
                    }
                    self.get_logger().warn(
                        f'连通域 {i} size_info 为 None，用面积 fallback: '
                        f'{side:.3f}m')
                box['size_info'] = size_info

            boxes.append(box)

        # 13. 编号：按空间位置排序（先 y 从小到大，再 x 从小到大）
        boxes.sort(key=lambda b: (round(b['y'], 2), round(b['x'], 2)))

        # 重新分配 ID（排序后按顺序编号）
        for idx, box in enumerate(boxes):
            box['id'] = idx

        # 14. 发布检测结果
        self._publish_detected(boxes)

        # 15. 发布调试图像
        self._publish_debug_images(
            rgb_img, heightmap, binary, boxes, x_bins, y_bins)

        # 16. 阶段三：发布 scene_info JSON + SoM 标注图
        if self._multi_sku and rgb_img is not None:
            self._publish_multi_sku_outputs(
                rgb_img, boxes, heightmap, T_cam_to_world)

    def _publish_detected(self, boxes):
        """发布检测结果到 /palletizing/detected_blocks"""
        msg = PoseArray()
        msg.header.stamp = self.get_clock().now().to_msg()

        # 用最近邻匹配将视觉检测位置与 block_names 关联
        matched = self._match_boxes_to_names(boxes)

        # 按 block_names 顺序输出
        name_list = []
        for name in self._block_names:
            name_list.append(name)
            pose = Pose()
            if name in matched:
                pose.position.x = float(matched[name]['x'])
                pose.position.y = float(matched[name]['y'])
            else:
                pose.position.x = 0.0
                pose.position.y = 0.0
            pose.position.z = BOX_HALF
            pose.orientation.w = 1.0
            msg.poses.append(pose)

        msg.header.frame_id = ','.join(name_list)

        self._detected_pub.publish(msg)
        self._publish_count += 1

        # 日志（节流 1s）
        now = self.get_clock().now().nanoseconds / 1e9
        if now - self._last_log_time > 1.0:
            if len(boxes) > 0:
                positions = ', '.join(
                    f'{name}:({matched[name]["x"]:.3f},{matched[name]["y"]:.3f})'
                    for name in self._block_names if name in matched)
                self.get_logger().info(
                    f'Detected {len(boxes)} blocks: {positions}')

                # 与 spawn 位置对比（最近邻匹配）
                if self._spawn_poses:
                    errors = []
                    for name in self._block_names:
                        if name not in matched or name not in self._spawn_poses:
                            continue
                        b = matched[name]
                        sx, sy = self._spawn_poses[name]
                        err = math.hypot(b['x'] - sx, b['y'] - sy)
                        errors.append(
                            f'{name}: err={err*1000:.1f}mm')
                    if errors:
                        self.get_logger().info(
                            'Vision vs Spawn: ' + ' | '.join(errors))
            else:
                self.get_logger().warn('No blocks detected in heightmap')
            self._last_log_time = now

    def _match_boxes_to_names(self, boxes):
        """用贪心最近邻匹配将视觉检测位置与 block_names 关联

        Args:
            boxes: 视觉检测到的位置列表 [{'x': ..., 'y': ..., 'area': ...}, ...]

        Returns:
            dict: {block_name: box_dict}
        """
        if not boxes:
            return {}

        # 使用 spawn 位置做匹配（如果有）
        if self._spawn_poses:
            spawn_list = [(name, sx, sy)
                          for name, (sx, sy) in self._spawn_poses.items()]
        else:
            # 无 spawn 位置时，按空间排序后依次分配
            sorted_boxes = sorted(boxes, key=lambda b: (round(b['y'], 2), round(b['x'], 2)))
            return {name: sorted_boxes[i]
                    for i, name in enumerate(self._block_names)
                    if i < len(sorted_boxes)}

        # 贪心最近邻匹配
        matched = {}
        used_spawn = set()
        used_box = set()

        # 构建所有 (box_idx, spawn_name, distance) 对
        pairs = []
        for bi, b in enumerate(boxes):
            for name, sx, sy in spawn_list:
                dist = math.hypot(b['x'] - sx, b['y'] - sy)
                pairs.append((dist, bi, name))

        # 按距离排序，贪心分配
        pairs.sort()
        for dist, bi, name in pairs:
            if bi in used_box or name in used_spawn:
                continue
            matched[name] = boxes[bi]
            used_box.add(bi)
            used_spawn.add(name)

        return matched

    def _publish_debug_images(self, rgb_img, heightmap, binary, boxes,
                              x_bins, y_bins):
        """发布调试图像"""
        # 1. heightmap 归一化可视化
        if heightmap.max() > 0:
            hm_vis = (heightmap / max(heightmap.max(), 0.1) * 255).astype(
                np.uint8)
            hm_vis = cv2.applyColorMap(hm_vis, cv2.COLORMAP_JET)
        else:
            hm_vis = np.zeros((y_bins, x_bins, 3), dtype=np.uint8)

        try:
            self._heightmap_pub.publish(
                self._bridge.cv2_to_imgmsg(hm_vis, encoding='bgr8'))
        except Exception:
            pass

        # 2. block mask
        try:
            self._mask_pub.publish(
                self._bridge.cv2_to_imgmsg(binary * 255, encoding='mono8'))
        except Exception:
            pass

        # 3. marked image
        if rgb_img is not None:
            marked = rgb_img.copy()

            # 使用贪心最近邻匹配（与发布路径一致）
            matched = self._match_boxes_to_names(boxes)

            # 获取 world → optical_frame 变换（用于投影到 RGB 像素）
            tf_proj = None
            try:
                tf_proj = self._tf_buffer.lookup_transform(
                    'pick_rgbd_camera_optical_frame', 'world',
                    rclpy.time.Time(),
                    timeout=rclpy.duration.Duration(seconds=0.05))
            except TransformException:
                pass

            if tf_proj is not None and self._camera_matrix is not None:
                t_p = tf_proj.transform.translation
                q_p = tf_proj.transform.rotation
                R_p = self._quat_to_rot(q_p.w, q_p.x, q_p.y, q_p.z)
                T_world_to_optical = np.eye(4)
                T_world_to_optical[:3, :3] = R_p
                T_world_to_optical[:3, 3] = [t_p.x, t_p.y, t_p.z]

                fx = self._camera_matrix[0, 0]
                fy = self._camera_matrix[1, 1]
                cx_cam = self._camera_matrix[0, 2]
                cy_cam = self._camera_matrix[1, 2]

                for name in self._block_names:
                    if name not in matched:
                        continue
                    box = matched[name]

                    # world 坐标 → 相机光学坐标
                    pt_world = np.array(
                        [box['x'], box['y'], BOX_HALF, 1.0])
                    pt_opt = T_world_to_optical @ pt_world
                    x_opt, y_opt, z_opt = pt_opt[0], pt_opt[1], pt_opt[2]

                    if z_opt <= 0:
                        continue  # 在相机后方，跳过

                    # 光学坐标 → RGB 像素坐标
                    u = int(fx * x_opt / z_opt + cx_cam)
                    v = int(fy * y_opt / z_opt + cy_cam)

                    # 绘制标注框和名称
                    half = 30
                    cv2.rectangle(marked,
                                  (u - half, v - half),
                                  (u + half, v + half),
                                  (0, 255, 0), 2)
                    cv2.putText(marked, name,
                                (u - half, v - half - 5),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                                (0, 255, 0), 1)

            try:
                self._marked_pub.publish(
                    self._bridge.cv2_to_imgmsg(marked, encoding='bgr8'))
            except Exception:
                pass

    def _publish_place_rgbd_crop(self, rgb_img, depth_m, T_cam_to_world):
        """裁剪 Place 区域，并发布 RGB + 深度派生世界高度组合图。"""
        if self._camera_matrix is None:
            return

        try:
            image_h, image_w = rgb_img.shape[:2]
            # Gazebo 的 RGB/Depth 理论上已对齐；尺寸不一致时显式重采样。
            if depth_m.shape[:2] != (image_h, image_w):
                depth_aligned = cv2.resize(
                    depth_m, (image_w, image_h),
                    interpolation=cv2.INTER_NEAREST)
            else:
                depth_aligned = depth_m

            T_world_to_optical = np.linalg.inv(T_cam_to_world)
            area_cx, area_cy = PLACE_AREA['center']
            area_w, area_h = PLACE_AREA['size']
            x0, x1 = area_cx - area_w / 2, area_cx + area_w / 2
            y0, y1 = area_cy - area_h / 2, area_cy + area_h / 2

            # 同时投影地面与 0.30m 高平面，确保多层垛体仍在裁剪框内。
            corners = []
            for world_z in (0.0, 0.30):
                corners.extend([
                    [x0, y0, world_z, 1.0],
                    [x1, y0, world_z, 1.0],
                    [x1, y1, world_z, 1.0],
                    [x0, y1, world_z, 1.0],
                ])

            fx = self._camera_matrix[0, 0]
            fy = self._camera_matrix[1, 1]
            cam_cx = self._camera_matrix[0, 2]
            cam_cy = self._camera_matrix[1, 2]
            pixels = []
            for corner in corners:
                optical = T_world_to_optical @ np.asarray(corner)
                if optical[2] <= 0:
                    continue
                pixels.append((
                    fx * optical[0] / optical[2] + cam_cx,
                    fy * optical[1] / optical[2] + cam_cy,
                ))
            if len(pixels) < 4:
                return

            margin = 12
            u0 = max(0, int(math.floor(min(p[0] for p in pixels))) - margin)
            u1 = min(image_w, int(math.ceil(max(p[0] for p in pixels))) + margin)
            v0 = max(0, int(math.floor(min(p[1] for p in pixels))) - margin)
            v1 = min(image_h, int(math.ceil(max(p[1] for p in pixels))) + margin)
            if u1 - u0 < 20 or v1 - v0 < 20:
                self.get_logger().warn(
                    'Place RGB-D crop is outside/too small in camera image',
                    throttle_duration_sec=10.0)
                return

            rgb_crop = rgb_img[v0:v1, u0:u1].copy()
            depth_crop = depth_aligned[v0:v1, u0:u1].astype(np.float32)

            # 将 crop 内每个 depth 像素反投影，并计算 world z。
            us, vs = np.meshgrid(
                np.arange(u0, u1, dtype=np.float32),
                np.arange(v0, v1, dtype=np.float32))
            valid = np.isfinite(depth_crop) & \
                (depth_crop > 0.1) & (depth_crop < 2.0)
            x_cam = (us - cam_cx) * depth_crop / fx
            y_cam = (vs - cam_cy) * depth_crop / fy
            world_height = (
                T_cam_to_world[2, 0] * x_cam +
                T_cam_to_world[2, 1] * y_cam +
                T_cam_to_world[2, 2] * depth_crop +
                T_cam_to_world[2, 3])

            # 固定 0~0.30m 色标：低处冷色，高处暖色，便于跨帧比较。
            height_norm = np.clip(world_height / 0.30, 0.0, 1.0)
            height_u8 = (height_norm * 255).astype(np.uint8)
            height_color = cv2.applyColorMap(height_u8, cv2.COLORMAP_TURBO)
            height_color[~valid] = 0

            cv2.putText(
                rgb_crop, 'PLACE RGB', (8, 20),
                cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2,
                cv2.LINE_AA)
            cv2.putText(
                height_color, 'DEPTH -> WORLD HEIGHT (0-0.30m)', (8, 20),
                cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1,
                cv2.LINE_AA)
            cv2.putText(
                height_color, 'cold=low  warm=high  black=invalid', (8, 40),
                cv2.FONT_HERSHEY_SIMPLEX, 0.38, (255, 255, 255), 1,
                cv2.LINE_AA)

            combined = cv2.hconcat([rgb_crop, height_color])
            msg = self._bridge.cv2_to_imgmsg(combined, encoding='bgr8')
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'pick_rgbd_camera_optical_frame'
            self._place_rgbd_pub.publish(msg)
            # 先发布图像，再发 ready；VLM planner 因而能在 task 发起下一次
            # 请求前缓存这张机械臂已离开码放区域的新帧。
            if self._place_capture_requested:
                ready = String()
                ready.data = (
                    f'stamp={msg.header.stamp.sec}.'
                    f'{msg.header.stamp.nanosec:09d}, '
                    f'size={msg.width}x{msg.height}')
                self._place_capture_ready_pub.publish(ready)
                self._place_capture_requested = False
                self.get_logger().info(
                    'Published fresh unobstructed intermediate PLACE_AREA '
                    'RGB-D frame')
            if self._final_capture_requested:
                self._final_place_rgbd_pub.publish(msg)
                ready = String()
                ready.data = (
                    f'stamp={msg.header.stamp.sec}.'
                    f'{msg.header.stamp.nanosec:09d}, '
                    f'size={msg.width}x{msg.height}')
                self._final_capture_ready_pub.publish(ready)
                self._final_capture_requested = False
                self.get_logger().info(
                    'Published clean final PLACE_AREA RGB-D frame')
        except Exception as e:
            self.get_logger().warn(
                f'Place RGB-D crop publish error: {e}',
                throttle_duration_sec=10.0)

    def _publish_multi_sku_outputs(self, rgb_img, boxes, heightmap,
                                    T_cam_to_world):
        """阶段三：发布 scene_info JSON + SoM 标注图

        Args:
            rgb_img: BGR 图像 (H, W, 3)
            boxes: 检测到的 box 列表（含 hm_mask 和 size_info）
            heightmap: heightmap 高度图
            T_cam_to_world: 4x4 camera optical → world 变换矩阵
        """
        # T_cam_to_world 是 optical → world，求逆得到 world → optical
        T_world_to_optical = np.linalg.inv(T_cam_to_world)

        rgb_masks = []
        ids = []
        size_infos = []
        scene_boxes = []

        for box in boxes:
            hm_mask = box.get('hm_mask')
            size_info = box.get('size_info')
            if hm_mask is None or size_info is None:
                continue

            # 反投影 heightmap mask → RGB mask
            rgb_mask = self._backproject_heightmap_mask_to_rgb(
                hm_mask, heightmap, T_world_to_optical,
                self._camera_matrix, rgb_img.shape)

            rgb_masks.append(rgb_mask)
            ids.append(box['id'])
            size_infos.append(size_info)

            # 构建 scene_info 条目
            scene_box = {
                'id': f'box_{box["id"]}',
                'pick_position': [
                    round(box['x'], 4),
                    round(box['y'], 4),
                    BOX_HALF,
                ],
            }
            if size_info.get('sku_id'):
                scene_box['length'] = size_info['sku_length']
                scene_box['width'] = size_info['sku_width']
                scene_box['height'] = size_info['height']
                scene_box['sku_id'] = size_info['sku_id']
            else:
                scene_box['length'] = round(
                    size_info['estimated_length'], 4)
                scene_box['width'] = round(
                    size_info['estimated_width'], 4)
                scene_box['height'] = BOX_HEIGHT
                scene_box['sku_id'] = None
            scene_boxes.append(scene_box)

        # 发布 SoM 标注图
        if rgb_masks:
            marked = draw_som_with_size_info(
                rgb_img, rgb_masks, ids, size_infos)
            # 在标注图上叠加码垛区域大框（红色），让用户/机械臂明确边界
            marked = self._draw_place_area_overlay(
                marked, T_world_to_optical)
            try:
                self._som_marked_pub.publish(
                    self._bridge.cv2_to_imgmsg(marked, encoding='bgr8'))
            except Exception as e:
                self.get_logger().warn(
                    f'SoM image publish error: {e}',
                    throttle_duration_sec=10.0)

        # 发布 scene_info JSON
        scene_info = {
            'scene_boxes': scene_boxes,
            'place_area': {
                'center': list(PLACE_AREA['center']),
                'size': list(PLACE_AREA['size']),
                'z': PLACE_AREA['z'],
            },
            'num_boxes': len(scene_boxes),
        }
        msg = String()
        msg.data = json.dumps(scene_info, ensure_ascii=False)
        self._scene_info_pub.publish(msg)

        # 日志（节流 2s）
        now = self.get_clock().now().nanoseconds / 1e9
        if now - self._last_log_time > 2.0 and scene_boxes:
            sku_summary = ', '.join(
                f'{sb["id"]}={sb.get("sku_id") or "?"} '
                f'({sb["length"]:.2f}x{sb["width"]:.2f})'
                for sb in scene_boxes)
            self.get_logger().info(
                f'Scene info ({len(scene_boxes)} boxes): {sku_summary}')

    def _draw_place_area_overlay(self, marked_img, T_world_to_optical):
        """在 SoM 标注图上叠加码垛区域大框（红色边框 + 标签）

        PLACE_AREA 定义在 pallet_positions.py：
            center=(0.45, 0.21), size=(0.28, 0.30)
        将区域四角 world 坐标投影到 RGB 像素，画红色矩形 + 标签。

        Args:
            marked_img: BGR 图像 (H, W, 3)
            T_world_to_optical: 4x4 world → optical 变换矩阵

        Returns:
            叠加后的 BGR 图像
        """
        try:
            cx, cy = PLACE_AREA['center']
            aw, ah = PLACE_AREA['size']
            z = PLACE_AREA['z']  # box 中心 z=0.03m

            # 四角 world 坐标（注意 z 取码放高度）
            corners_world = [
                [cx - aw / 2, cy - ah / 2, z, 1.0],  # 左下
                [cx + aw / 2, cy - ah / 2, z, 1.0],  # 右下
                [cx + aw / 2, cy + ah / 2, z, 1.0],  # 右上
                [cx - aw / 2, cy + ah / 2, z, 1.0],  # 左上
            ]

            # 投影到 RGB 像素
            if self._camera_matrix is None:
                return marked_img
            fx = self._camera_matrix[0, 0]
            fy = self._camera_matrix[1, 1]
            cx_cam = self._camera_matrix[0, 2]
            cy_cam = self._camera_matrix[1, 2]

            pixels = []
            for pt in corners_world:
                pt_opt = T_world_to_optical @ np.array(pt)
                x_opt, y_opt, z_opt = pt_opt[0], pt_opt[1], pt_opt[2]
                if z_opt <= 0:
                    return marked_img  # 相机后方，跳过
                u = int(fx * x_opt / z_opt + cx_cam)
                v = int(fy * y_opt / z_opt + cy_cam)
                pixels.append((u, v))

            # 画红色边框（粗线 3px）
            red = (0, 0, 255)
            for i in range(4):
                cv2.line(marked_img, pixels[i], pixels[(i + 1) % 4],
                         red, 3)

            # 画区域中心十字
            center_world = [cx, cy, z, 1.0]
            pt_opt = T_world_to_optical @ np.array(center_world)
            if pt_opt[2] > 0:
                u_c = int(fx * pt_opt[0] / pt_opt[2] + cx_cam)
                v_c = int(fy * pt_opt[1] / pt_opt[2] + cy_cam)
                cv2.drawMarker(marked_img, (u_c, v_c), red,
                               cv2.MARKER_CROSS, 20, 2)
                # 标签
                cv2.putText(marked_img,
                            f'PLACE_AREA {aw:.2f}x{ah:.2f}m',
                            (u_c - 80, v_c - 15),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                            red, 1, cv2.LINE_AA)
        except Exception as e:
            self.get_logger().warn(
                f'draw_place_area_overlay 异常: {e}',
                throttle_duration_sec=10.0)
        return marked_img

    def _backproject_heightmap_mask_to_rgb(self, hm_mask, heightmap,
                                            T_world_to_optical,
                                            camera_matrix, rgb_shape):
        """将 heightmap 空间的 mask 反投影到 RGB 图像空间

        流程: heightmap mask 轮廓 → world 坐标 → optical → RGB 像素 → 填充多边形

        Args:
            hm_mask: heightmap 空间的二值 mask (y_bins, x_bins) uint8
            heightmap: heightmap 高度图 (y_bins, x_bins)
            T_world_to_optical: 4x4 world → optical_frame
            camera_matrix: 3x3 相机内参
            rgb_shape: RGB 图像形状 (H, W, ...)

        Returns:
            rgb_mask: RGB 空间的 mask (H, W) uint8
        """
        H, W = rgb_shape[:2]
        rgb_mask = np.zeros((H, W), dtype=np.uint8)

        # 找到 mask 的轮廓
        contours, _ = cv2.findContours(
            hm_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return rgb_mask

        # 取最大轮廓
        contour = max(contours, key=cv2.contourArea)
        if len(contour) < 3:
            return rgb_mask

        fx = camera_matrix[0, 0]
        fy = camera_matrix[1, 1]
        cx_cam = camera_matrix[0, 2]
        cy_cam = camera_matrix[1, 2]

        # 轮廓点: heightmap (xi, yi) → world (wx, wy, wz) → optical → RGB (u, v)
        rgb_points = []
        for pt in contour:
            xi, yi = int(pt[0][0]), int(pt[0][1])
            wx = ROI_X_MIN + xi * HEIGHTMAP_RES
            wy = ROI_Y_MIN + yi * HEIGHTMAP_RES
            wz = float(heightmap[yi, xi]) if heightmap[yi, xi] > 0 else BOX_HALF

            pt_world = np.array([wx, wy, wz, 1.0])
            pt_opt = T_world_to_optical @ pt_world

            if pt_opt[2] <= 0:
                continue

            u = int(fx * pt_opt[0] / pt_opt[2] + cx_cam)
            v = int(fy * pt_opt[1] / pt_opt[2] + cy_cam)
            rgb_points.append([u, v])

        if len(rgb_points) < 3:
            return rgb_mask

        # 填充多边形生成 RGB mask
        rgb_points = np.array(rgb_points, dtype=np.int32)
        cv2.fillPoly(rgb_mask, [rgb_points], 255)

        return rgb_mask

    @staticmethod
    def _quat_to_rot(w, x, y, z):
        """四元数转旋转矩阵"""
        R = np.array([
            [1 - 2*(y*y + z*z), 2*(x*y - w*z), 2*(x*z + w*y)],
            [2*(x*y + w*z), 1 - 2*(x*x + z*z), 2*(y*z - w*x)],
            [2*(x*z - w*y), 2*(y*z + w*x), 1 - 2*(x*x + y*y)]
        ])
        return R


def main(args=None):
    rclpy.init(args=args)
    node = AuboRgbdVisionNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
