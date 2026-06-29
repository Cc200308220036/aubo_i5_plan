"""
RGB-D 深度几何视觉定位节点

功能：
1. 订阅 Pick 区域 RGB-D 相机（/pick_camera/depth, /pick_camera/rgb/camera_info）
2. 深度图反投影 → 相机坐标点云 → TF 转换到 world 坐标系
3. 裁剪 Pick ROI，去除地面，保留物料块点云
4. 投影为俯视 heightmap，基于几何高度分割 box
5. 输出每个 box 的 x/y 坐标到 /palletizing/detected_blocks
6. 发布调试图像

不使用颜色分割，仅基于 depth / heightmap / geometry。
"""
import numpy as np
import math
import cv2

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rclpy.callback_groups import ReentrantCallbackGroup

from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PoseArray, Pose
from cv_bridge import CvBridge
from tf2_ros import TransformException, Buffer, TransformListener, StaticTransformBroadcaster
from geometry_msgs.msg import TransformStamped

# ===== 参数 =====
# Pick ROI（world 坐标系，单位 m）
# 覆盖 spawn_boxes_node 的随机生成范围 X=[0.25,0.55] Y=[-0.30,-0.05]，留余量
ROI_X_MIN, ROI_X_MAX = 0.20, 0.60
ROI_Y_MIN, ROI_Y_MAX = -0.35, 0.00
ROI_Z_MIN, ROI_Z_MAX = -0.01, 0.12

# 物料块高度阈值（world z，box 中心 z=0.03m，顶面 z=0.06m）
# 地面点 z≈0，物料块 z≈0.03~0.06
HEIGHT_MIN = 0.015
HEIGHT_MAX = 0.080

# Heightmap 分辨率
HEIGHTMAP_RES = 0.002  # 2mm

# 连通域面积范围（box 0.06×0.06m，分辨率 0.002m → 理论 ~30×30=900 像素）
AREA_MIN = 150
AREA_MAX = 1800

# 预期检测 box 数量
EXPECTED_BOXES = 4

# box 中心 z 固定值（放在地面上）
BOX_HALF = 0.03

# box 名称（与 pallet_positions.py 一致）
BLOCK_NAMES = ['box_0', 'box_1', 'box_2', 'box_3']


class AuboRgbdVisionNode(Node):
    def __init__(self):
        super().__init__('aubo_rgbd_vision')

        # CV Bridge
        self._bridge = CvBridge()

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

        # 诊断定时器：每 5 秒打印一次状态
        self._diag_timer = self.create_timer(5.0, self._diag_callback)

        # 订阅 spawn 位置（用于对比视觉检测精度）
        self._spawn_poses = {}  # {box_name: (x, y)}
        self._spawn_sub = self.create_subscription(
            PoseArray, '/palletizing/spawn_positions',
            self._spawn_callback, 1)

        self.get_logger().info(
            'AuboRgbdVisionNode started, waiting for /pick_camera data...')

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
            if area < AREA_MIN or area > AREA_MAX:
                continue

            cx_pix = centroids[i][0]
            cy_pix = centroids[i][1]

            x_world = ROI_X_MIN + cx_pix * HEIGHTMAP_RES
            y_world = ROI_Y_MIN + cy_pix * HEIGHTMAP_RES

            boxes.append({
                'x': x_world,
                'y': y_world,
                'area': area,
                'cx_pix': cx_pix,
                'cy_pix': cy_pix,
            })

        # 13. 编号：按空间位置排序（先 y 从小到大，再 x 从小到大）
        boxes.sort(key=lambda b: (round(b['y'], 2), round(b['x'], 2)))

        # 14. 发布检测结果
        self._publish_detected(boxes)

        # 15. 发布调试图像
        rgb_img = None
        if self._latest_rgb is not None:
            try:
                rgb_img = self._bridge.imgmsg_to_cv2(
                    self._latest_rgb, desired_encoding='bgr8')
            except Exception:
                pass
        self._publish_debug_images(
            rgb_img, heightmap, binary, boxes, x_bins, y_bins)

    def _publish_detected(self, boxes):
        """发布检测结果到 /palletizing/detected_blocks"""
        msg = PoseArray()
        msg.header.stamp = self.get_clock().now().to_msg()

        # 用最近邻匹配将视觉检测位置与 BLOCK_NAMES 关联
        # boxes 按 (y,x) 空间排序，BLOCK_NAMES 按 spawn 顺序编号，两者不一致
        matched = self._match_boxes_to_names(boxes)

        # 按 BLOCK_NAMES 顺序输出
        name_list = []
        for name in BLOCK_NAMES:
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
                    for name in BLOCK_NAMES if name in matched)
                self.get_logger().info(
                    f'Detected {len(boxes)} blocks: {positions}')

                # 与 spawn 位置对比（最近邻匹配）
                if self._spawn_poses:
                    errors = []
                    for name in BLOCK_NAMES:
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
        """用贪心最近邻匹配将视觉检测位置与 BLOCK_NAMES 关联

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
                    for i, name in enumerate(BLOCK_NAMES)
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

                for name in BLOCK_NAMES:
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
