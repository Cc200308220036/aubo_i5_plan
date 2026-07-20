"""
RGB-D 相机视觉定位测试脚本

独立测试 pick_rgbd_camera 能否准确找到物料块位置。
与 spawn_boxes_node 的准确位置做对比，输出误差。

使用方法：
  终端1: ros2 launch aubo_gazebo palletizing.launch.py
  终端2: ros2 run aubo_palletizing spawn_boxes_node
  终端3: python3 test_vision.py

测试通过标准：
  - 稳定检测到 4 个物料块
  - 每个块的位置误差 < 10mm
"""
import sys
import math
import numpy as np
import cv2

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PoseArray
from cv_bridge import CvBridge
from tf2_ros import TransformException, Buffer, TransformListener, StaticTransformBroadcaster
from geometry_msgs.msg import TransformStamped

# ===== 参数（与 vision_node 一致）=====
ROI_X_MIN, ROI_X_MAX = 0.10, 0.72
ROI_Y_MIN, ROI_Y_MAX = -0.45, 0.05
ROI_Z_MIN, ROI_Z_MAX = -0.01, 0.12

HEIGHT_MIN = 0.015
HEIGHT_MAX = 0.080
HEIGHTMAP_RES = 0.002
AREA_MIN = 150
AREA_MAX = 1800
BOX_HALF = 0.03
BLOCK_NAMES = ['box_0', 'box_1', 'box_2', 'box_3']

# 测试参数
MAX_TEST_FRAMES = 30       # 采集帧数
ERROR_THRESHOLD_MM = 10.0  # 误差阈值 (mm)


class VisionTester(Node):
    def __init__(self):
        super().__init__('vision_tester')

        self._bridge = CvBridge()
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._static_tf_broadcaster = StaticTransformBroadcaster(self)
        self._publish_camera_tf()

        # 相机内参（从 camera_info 缓存）
        self._camera_matrix = None
        self._latest_depth = None
        self._latest_depth_encoding = None

        # 测试结果收集
        self._frame_count = 0
        self._detection_results = []
        self._spawn_poses = {}
        self._test_done = False

        # 接收计数（诊断用）
        self._depth_count = 0
        self._info_count = 0

        # QoS: Gazebo openni_kinect 用 BEST_EFFORT 发布图像，RELIABLE 发布 camera_info
        qos_be = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST, depth=1)
        qos_reliable = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST, depth=1)

        # 单独订阅 depth（每帧处理）
        self._depth_sub = self.create_subscription(
            Image, '/pick_camera/depth/image_raw',
            self._depth_callback, qos_profile=qos_be)

        # 单独订阅 camera_info（缓存内参）
        self._info_sub = self.create_subscription(
            CameraInfo, '/pick_camera/rgb/camera_info',
            self._info_callback, qos_profile=qos_reliable)

        # 也尝试 BEST_EFFORT 订阅 camera_info（某些 Gazebo 配置）
        self._info_be_sub = self.create_subscription(
            CameraInfo, '/pick_camera/rgb/camera_info',
            self._info_callback, qos_profile=qos_be)

        # 订阅 spawn 位置
        self._spawn_sub = self.create_subscription(
            PoseArray, '/palletizing/spawn_positions',
            self._spawn_callback, 1)

        # 诊断定时器：5秒内无数据则输出状态
        self._diag_timer = self.create_timer(5.0, self._diag_callback)
        self._start_time = self.get_clock().now().nanoseconds / 1e9

        self.get_logger().info(
            f'Vision tester started, collecting {MAX_TEST_FRAMES} frames...')

    def _publish_camera_tf(self):
        """发布相机静态 TF"""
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

        t2 = TransformStamped()
        t2.header.frame_id = 'pick_rgbd_camera_link'
        t2.header.stamp = self.get_clock().now().to_msg()
        t2.child_frame_id = 'pick_rgbd_camera_optical_frame'
        # 光学坐标系 (x=右, y=下, z=前) 相对于 link (x=前, y=左, z=上)
        t2.transform.rotation.x = -0.5
        t2.transform.rotation.y = 0.5
        t2.transform.rotation.z = -0.5
        t2.transform.rotation.w = 0.5

        self._static_tf_broadcaster.sendTransform([t1, t2])

    def _info_callback(self, msg):
        """缓存相机内参"""
        if self._camera_matrix is None:
            self._camera_matrix = np.array(msg.k).reshape(3, 3)
            self.get_logger().info(
                f'Camera info received: fx={msg.k[0]:.1f}, fy={msg.k[4]:.1f}')
        self._info_count += 1

    def _depth_callback(self, msg):
        """处理每帧深度图"""
        self._depth_count += 1

        if self._test_done:
            return

        # 等待相机内参
        if self._camera_matrix is None:
            if self._depth_count == 1:
                self.get_logger().warn('Waiting for camera_info...')
            return

        # cv_bridge 转换
        try:
            depth_img = self._bridge.imgmsg_to_cv2(
                msg, desired_encoding='passthrough')
        except Exception as e:
            self.get_logger().error(f'Depth conversion error: {e}')
            return

        # 深度图转 float32 (m)
        if msg.encoding in ('16UC1', 'mono16', '16UC3'):
            depth_m = depth_img.astype(np.float32) / 1000.0
        elif msg.encoding in ('32FC1', '64FC1', '32FC3'):
            depth_m = depth_img.astype(np.float32)
        else:
            depth_m = depth_img.astype(np.float32)
            if depth_m.max() > 10.0:
                depth_m = depth_m / 1000.0

        valid_depth_count = np.count_nonzero(depth_m > 0.01)
        if valid_depth_count < 10:
            return

        # 获取 TF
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
            if self._depth_count <= 3:
                self.get_logger().warn('Waiting for TF world->pick_rgbd_camera...')
            return

        # 首帧打印 TF 和深度信息
        if self._frame_count == 0:
            t = tf.transform.translation
            q = tf.transform.rotation
            self.get_logger().info(
                f'TF: t=({t.x:.3f},{t.y:.3f},{t.z:.3f}), '
                f'q=({q.x:.3f},{q.y:.3f},{q.z:.3f},{q.w:.3f})')
            self.get_logger().info(
                f'Depth: encoding={msg.encoding}, shape={depth_m.shape}, '
                f'valid={valid_depth_count}')

        self._frame_count += 1
        boxes = self._detect_blocks(depth_m, tf)

        # 记录结果
        self._detection_results.append({
            'frame': self._frame_count,
            'num_detected': len(boxes),
            'boxes': boxes,
        })

        # 实时输出
        self._print_frame_result(boxes)

        # 达到测试帧数，输出汇总
        if self._frame_count >= MAX_TEST_FRAMES:
            self._test_done = True
            self._print_summary()

    def _detect_blocks(self, depth_m, tf):
        """从深度图检测物料块，返回 boxes 列表"""
        fx = self._camera_matrix[0, 0]
        fy = self._camera_matrix[1, 1]
        cx = self._camera_matrix[0, 2]
        cy = self._camera_matrix[1, 2]

        # 提取变换矩阵
        t = tf.transform.translation
        q = tf.transform.rotation
        R = self._quat_to_rot(q.w, q.x, q.y, q.z)
        T_cam_to_world = np.eye(4)
        T_cam_to_world[:3, :3] = R
        T_cam_to_world[:3, 3] = [t.x, t.y, t.z]

        # 诊断：首帧打印变换矩阵
        if self._frame_count == 1:
            print(f'  [DIAG] T_cam_to_world:\n{T_cam_to_world}')

        # 深度图反投影
        h, w = depth_m.shape
        u_coords, v_coords = np.meshgrid(np.arange(w), np.arange(h))
        u_coords = u_coords.astype(np.float32)
        v_coords = v_coords.astype(np.float32)

        valid = (depth_m > 0.1) & (depth_m < 2.0)
        z_cam = np.where(valid, depth_m, 0.0)
        x_cam = (u_coords - cx) * z_cam / fx
        y_cam = (v_coords - cy) * z_cam / fy

        valid_mask = valid & (z_cam > 0)
        valid_idx = np.where(valid_mask)

        if len(valid_idx[0]) < 100:
            return []

        # 诊断：首帧打印深度和相机坐标范围
        if self._frame_count == 1:
            z_valid = z_cam[valid_mask]
            x_valid = x_cam[valid_mask]
            y_valid = y_cam[valid_mask]
            print(f'  [DIAG] Depth range: [{z_valid.min():.3f}, {z_valid.max():.3f}]')
            print(f'  [DIAG] Cam X range: [{x_valid.min():.3f}, {x_valid.max():.3f}]')
            print(f'  [DIAG] Cam Y range: [{y_valid.min():.3f}, {y_valid.max():.3f}]')
            # 采样几个像素的相机坐标
            cy_px, cx_px = h // 2, w // 2
            for py, px in [(cy_px, cx_px), (cy_px-100, cx_px-100),
                           (cy_px-100, cx_px+100), (cy_px+100, cx_px-100),
                           (cy_px+100, cx_px+100)]:
                py = np.clip(py, 0, h-1)
                px = np.clip(px, 0, w-1)
                d = depth_m[py, px]
                if d > 0.01:
                    xc = (px - cx) * d / fx
                    yc = (py - cy) * d / fy
                    # 转换到 world
                    pt = T_cam_to_world @ np.array([xc, yc, d, 1.0])
                    print(f'  [DIAG] px[{py},{px}] d={d:.3f} cam=({xc:.3f},{yc:.3f},{d:.3f}) '
                          f'world=({pt[0]:.3f},{pt[1]:.3f},{pt[2]:.3f})')

        pts_cam = np.stack([
            x_cam[valid_idx], y_cam[valid_idx],
            z_cam[valid_idx], np.ones(len(valid_idx[0]))
        ], axis=0)

        pts_world = T_cam_to_world @ pts_cam
        wx, wy, wz = pts_world[0], pts_world[1], pts_world[2]

        # 诊断：首帧打印 world 坐标范围
        if self._frame_count == 1:
            print(f'  [DIAG] World X range: [{wx.min():.3f}, {wx.max():.3f}]')
            print(f'  [DIAG] World Y range: [{wy.min():.3f}, {wy.max():.3f}]')
            print(f'  [DIAG] World Z range: [{wz.min():.3f}, {wz.max():.3f}]')
            # z 值分布
            z_bins = [(-1.0, -0.1), (-0.1, 0.0), (0.0, 0.015), (0.015, 0.06),
                      (0.06, 0.10), (0.10, 0.15), (0.15, 0.50), (0.50, 1.50)]
            z_diag = ' | '.join(
                f'[{lo:.2f},{hi:.2f})={np.count_nonzero((wz >= lo) & (wz < hi))}'
                for lo, hi in z_bins)
            print(f'  [DIAG] World Z distribution: {z_diag}')

        # 过滤机械臂
        arm_filter = wz < 0.15
        n_before_arm = len(wx)
        wx, wy, wz = wx[arm_filter], wy[arm_filter], wz[arm_filter]

        if self._frame_count == 1:
            print(f'  [DIAG] Arm filter: {n_before_arm} -> {len(wx)} points (wz < 0.15)')

        if len(wx) < 50:
            return []

        # 裁剪 ROI
        roi_mask = (
            (wx >= ROI_X_MIN) & (wx <= ROI_X_MAX) &
            (wy >= ROI_Y_MIN) & (wy <= ROI_Y_MAX) &
            (wz >= ROI_Z_MIN) & (wz <= ROI_Z_MAX))
        n_before_roi = len(wx)
        wx_roi, wy_roi, wz_roi = wx[roi_mask], wy[roi_mask], wz[roi_mask]

        if self._frame_count == 1:
            print(f'  [DIAG] ROI filter: {n_before_roi} -> {len(wx_roi)} points')
            if len(wx_roi) > 0:
                print(f'  [DIAG] ROI X range: [{wx_roi.min():.3f}, {wx_roi.max():.3f}]')
                print(f'  [DIAG] ROI Y range: [{wy_roi.min():.3f}, {wy_roi.max():.3f}]')
                print(f'  [DIAG] ROI Z range: [{wz_roi.min():.3f}, {wz_roi.max():.3f}]')
                # z 直方图
                z_bins = [(0.0, 0.01), (0.01, 0.02), (0.02, 0.03),
                          (0.03, 0.04), (0.04, 0.05), (0.05, 0.06),
                          (0.06, 0.07), (0.07, 0.08), (0.08, 0.10),
                          (0.10, 0.15), (0.15, 0.50)]
                z_diag = ' | '.join(
                    f'[{lo:.2f},{hi:.2f})={np.count_nonzero((wz_roi >= lo) & (wz_roi < hi))}'
                    for lo, hi in z_bins)
                print(f'  [DIAG] ROI Z histogram: {z_diag}')
            else:
                # 没有点落在 ROI 内，打印 X/Y 范围帮助调试
                print(f'  [DIAG] No points in ROI!')
                print(f'  [DIAG] Available X: [{wx.min():.3f}, {wx.max():.3f}] '
                      f'(ROI needs [{ROI_X_MIN}, {ROI_X_MAX}])')
                print(f'  [DIAG] Available Y: [{wy.min():.3f}, {wy.max():.3f}] '
                      f'(ROI needs [{ROI_Y_MIN}, {ROI_Y_MAX}])')
                print(f'  [DIAG] Available Z: [{wz.min():.3f}, {wz.max():.3f}] '
                      f'(ROI needs [{ROI_Z_MIN}, {ROI_Z_MAX}])')

        if len(wx_roi) < 50:
            return []

        # 去除地面
        block_mask = (wz_roi > HEIGHT_MIN) & (wz_roi < HEIGHT_MAX)
        n_before_block = len(wx_roi)
        wx_b, wy_b, wz_b = wx_roi[block_mask], wy_roi[block_mask], wz_roi[block_mask]

        if self._frame_count == 1:
            print(f'  [DIAG] Block filter: {n_before_block} -> {len(wx_b)} points '
                  f'(HEIGHT [{HEIGHT_MIN}, {HEIGHT_MAX}])')

        if len(wx_b) < 30:
            return []

        # 构建 heightmap
        x_bins = int((ROI_X_MAX - ROI_X_MIN) / HEIGHTMAP_RES)
        y_bins = int((ROI_Y_MAX - ROI_Y_MIN) / HEIGHTMAP_RES)
        heightmap = np.zeros((y_bins, x_bins), dtype=np.float32)

        xi = ((wx_b - ROI_X_MIN) / HEIGHTMAP_RES).astype(np.int32)
        yi = ((wy_b - ROI_Y_MIN) / HEIGHTMAP_RES).astype(np.int32)
        valid_idx2 = (xi >= 0) & (xi < x_bins) & (yi >= 0) & (yi < y_bins)
        np.maximum.at(heightmap, (yi[valid_idx2], xi[valid_idx2]), wz_b[valid_idx2])

        # 阈值分割
        binary = (heightmap > HEIGHT_MIN).astype(np.uint8)
        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
        binary = cv2.morphologyEx(binary, cv2.MORPH_OPEN, kernel)
        binary = cv2.morphologyEx(binary, cv2.MORPH_CLOSE, kernel)

        # 连通域
        num_labels, _, stats, centroids = cv2.connectedComponentsWithStats(
            binary, connectivity=8)

        boxes = []
        for i in range(1, num_labels):
            area = stats[i, cv2.CC_STAT_AREA]
            if area < AREA_MIN or area > AREA_MAX:
                continue
            cx_pix, cy_pix = centroids[i]
            boxes.append({
                'x': ROI_X_MIN + cx_pix * HEIGHTMAP_RES,
                'y': ROI_Y_MIN + cy_pix * HEIGHTMAP_RES,
                'area': area,
            })

        boxes.sort(key=lambda b: (round(b['y'], 2), round(b['x'], 2)))
        return boxes

    def _match_boxes(self, boxes):
        """用最近邻匹配视觉检测框与 spawn 位置，返回 [(box, name, err_mm), ...]"""
        if not self._spawn_poses or not boxes:
            return []

        # 构建 spawn 列表
        spawn_list = [(name, sx, sy) for name, (sx, sy) in self._spawn_poses.items()]

        # 贪心最近邻匹配
        matched = []
        used_spawn = set()
        for b in boxes:
            best_name, best_sx, best_sy, best_err = None, None, None, float('inf')
            for name, sx, sy in spawn_list:
                if name in used_spawn:
                    continue
                err = math.hypot(b['x'] - sx, b['y'] - sy) * 1000
                if err < best_err:
                    best_name, best_sx, best_sy, best_err = name, sx, sy, err
            if best_name:
                used_spawn.add(best_name)
                matched.append((b, best_name, best_sx, best_sy, best_err))
        return matched

    def _print_frame_result(self, boxes):
        """输出单帧结果"""
        if len(boxes) > 0:
            pos_str = ', '.join(
                f'({b["x"]:.3f},{b["y"]:.3f})' for b in boxes)
            status = f'Frame {self._frame_count}: {len(boxes)} blocks at {pos_str}'

            if self._spawn_poses:
                matched = self._match_boxes(boxes)
                if matched:
                    errors = [m[4] for m in matched]
                    avg_err = np.mean(errors)
                    max_err = np.max(errors)
                    status += f' | avg_err={avg_err:.1f}mm max_err={max_err:.1f}mm'
            print(status)
        else:
            print(f'Frame {self._frame_count}: 0 blocks detected')

    def _spawn_callback(self, msg):
        box_names = msg.header.frame_id.split(',')
        self._spawn_poses = {}
        for name, pose in zip(box_names, msg.poses):
            self._spawn_poses[name] = (pose.position.x, pose.position.y)
        self.get_logger().info(
            f'Spawn positions received: {len(self._spawn_poses)} boxes')

    def _diag_callback(self):
        """诊断：仅在无数据时输出"""
        if self._frame_count > 0:
            self.destroy_timer(self._diag_timer)
            return

        elapsed = self.get_clock().now().nanoseconds / 1e9 - self._start_time
        depth_pubs = self.count_publishers('/pick_camera/depth/image_raw')
        info_pubs = self.count_publishers('/pick_camera/rgb/camera_info')

        problems = []
        if depth_pubs == 0:
            problems.append('No depth publisher')
        if info_pubs == 0:
            problems.append('No camera_info publisher')

        tf_ok = self._tf_buffer.can_transform(
            'world', 'pick_rgbd_camera_optical_frame', rclpy.time.Time())

        self.get_logger().warn(
            f'No frames after {elapsed:.0f}s: '
            f'depth_recv={self._depth_count}, info_recv={self._info_count}, '
            f'depth_pubs={depth_pubs}, info_pubs={info_pubs}, '
            f'tf_ok={tf_ok}, '
            f'problems=[{", ".join(problems) if problems else "none"}]')

    def _print_summary(self):
        """输出测试汇总"""
        print('\n' + '=' * 60)
        print('  RGB-D 视觉定位测试结果')
        print('=' * 60)

        total = len(self._detection_results)
        if total == 0:
            print('  FAILED: 未收到任何有效帧')
            print('  请检查: 1) Gazebo 是否运行 2) spawn_boxes_node 是否启动')
            return

        # 检测数量统计
        num_detected = [r['num_detected'] for r in self._detection_results]
        detected_4 = sum(1 for n in num_detected if n == 4)
        print(f'  总帧数: {total}')
        print(f'  检测到4个块: {detected_4}/{total} 帧 ({detected_4/total*100:.0f}%)')
        print(f'  检测数量分布: min={min(num_detected)}, max={max(num_detected)}, '
              f'avg={np.mean(num_detected):.1f}')

        # 位置稳定性
        if detected_4 > 0:
            full_frames = [r for r in self._detection_results if r['num_detected'] == 4]
            for i in range(min(4, len(full_frames[0]['boxes']))):
                xs = [f['boxes'][i]['x'] for f in full_frames if i < len(f['boxes'])]
                ys = [f['boxes'][i]['y'] for f in full_frames if i < len(f['boxes'])]
                if xs:
                    print(f'  {BLOCK_NAMES[i]}: x_std={np.std(xs)*1000:.1f}mm, '
                          f'y_std={np.std(ys)*1000:.1f}mm, '
                          f'mean=({np.mean(xs):.4f},{np.mean(ys):.4f})')

        # 与 spawn 位置对比（最近邻匹配）
        if self._spawn_poses and detected_4 > 0:
            print(f'\n  与 Spawn 位置对比 (最近邻匹配):')
            full_frames = [r for r in self._detection_results if r['num_detected'] == 4]
            all_pass = True

            # 收集每个 spawn 位置的匹配误差
            spawn_errors = {}  # {name: [err_mm, ...]}
            for f in full_frames:
                matched = self._match_boxes(f['boxes'])
                for b, name, sx, sy, err_mm in matched:
                    spawn_errors.setdefault(name, []).append(err_mm)

            for name in sorted(spawn_errors.keys()):
                errs = spawn_errors[name]
                avg_err = np.mean(errs)
                max_err = np.max(errs)
                sx, sy = self._spawn_poses[name]
                passed = avg_err < ERROR_THRESHOLD_MM
                all_pass = all_pass and passed
                mark = 'PASS' if passed else 'FAIL'
                print(f'    {name}: avg_err={avg_err:.1f}mm, '
                      f'max_err={max_err:.1f}mm, '
                      f'spawn=({sx:.3f},{sy:.3f}) [{mark}]')

            print(f'\n  误差阈值: {ERROR_THRESHOLD_MM:.0f}mm')
            if all_pass:
                print('  >>> TEST PASSED <<<')
            else:
                print('  >>> TEST FAILED <<<')
        elif not self._spawn_poses:
            print('\n  WARNING: 未收到 spawn 位置，无法计算误差')
            print('  请确保 spawn_boxes_node 已启动')

        print('=' * 60)

    @staticmethod
    def _quat_to_rot(w, x, y, z):
        """四元数转旋转矩阵"""
        return np.array([
            [1-2*(y*y+z*z), 2*(x*y-w*z),   2*(x*z+w*y)],
            [2*(x*y+w*z),   1-2*(x*x+z*z), 2*(y*z-w*x)],
            [2*(x*z-w*y),   2*(y*z+w*x),   1-2*(x*x+y*y)]
        ])


def main(args=None):
    rclpy.init(args=args)
    node = VisionTester()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        if not node._test_done and node._detection_results:
            node._print_summary()

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
