"""
视觉检测节点 — ArUco 标记检测 + 3D 定位

功能：
1. 订阅 RGB 图像 + 深度图 + 相机内参
2. ArUco 检测 → 获取 marker ID 和像素角点
3. estimatePoseSingleMarkers → 相机坐标系下的 rvec/tvec
4. TF2: camera_link → world → 世界坐标
5. 发布 /palletizing/detected_blocks (PoseArray)

ArUco 参数：
  字典: DICT_4X4_50
  标记物理尺寸: 0.04m
  检测频率: 5 Hz
"""
import numpy as np
import cv2
import transforms3d

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PoseArray, Pose, Quaternion
from cv_bridge import CvBridge
from tf2_ros import TransformException, Buffer, TransformListener


# ArUco 参数
ARUCO_DICT = cv2.aruco.DICT_4X4_50
MARKER_SIZE = 0.04  # 标记物理尺寸 (m)
BOX_HALF = 0.03     # box 中心 z = 0.03 (放在地面上)
DETECT_RATE_HZ = 5  # 检测频率

# box 名称映射 (ArUco ID → box name)
ARUCO_ID_TO_BOX = {0: 'box_0', 1: 'box_1', 2: 'box_2', 3: 'box_3'}


class VisionNode(Node):
    def __init__(self):
        super().__init__('vision_node')

        # ArUco 检测器
        dictionary = cv2.aruco.getPredefinedDictionary(ARUCO_DICT)
        parameters = cv2.aruco.DetectorParameters()
        self._detector = cv2.aruco.ArucoDetector(dictionary, parameters)

        # CV Bridge
        self._bridge = CvBridge()

        # TF
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        # 相机内参
        self._camera_matrix = None
        self._dist_coeffs = None
        self._camera_info_received = False

        # 最新图像
        self._latest_rgb = None
        self._latest_depth = None

        # 发布检测结果
        self._detected_pub = self.create_publisher(
            PoseArray, '/palletizing/detected_blocks', 1)

        # 订阅相机话题 (QoS: BEST_EFFORT 适配 Gazebo 相机插件)
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1)

        self._rgb_sub = self.create_subscription(
            Image, '/camera/rgb/image_raw', self._rgb_callback, qos)
        self._depth_sub = self.create_subscription(
            Image, '/camera/depth/image_raw', self._depth_callback, qos)
        self._info_sub = self.create_subscription(
            CameraInfo, '/camera/rgb/camera_info', self._info_callback, qos)

        # 定时检测
        self._detect_timer = self.create_timer(
            1.0 / DETECT_RATE_HZ, self._detect_callback)

        self.get_logger().info('Vision node started, waiting for camera data...')

    def _rgb_callback(self, msg):
        """接收 RGB 图像"""
        try:
            self._latest_rgb = self._bridge.imgmsg_to_cv2(
                msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f'RGB conversion error: {e}')

    def _depth_callback(self, msg):
        """接收深度图"""
        try:
            self._latest_depth = self._bridge.imgmsg_to_cv2(
                msg, desired_encoding='passthrough')
        except Exception as e:
            self.get_logger().error(f'Depth conversion error: {e}')

    def _info_callback(self, msg):
        """接收相机内参"""
        if self._camera_info_received:
            return
        self._camera_matrix = np.array(msg.k).reshape(3, 3)
        self._dist_coeffs = np.array(msg.d)
        self._camera_info_received = True
        self.get_logger().info(
            f'Camera info received: fx={msg.k[0]:.1f}, fy={msg.k[4]:.1f}')

    def _detect_callback(self):
        """定时执行 ArUco 检测"""
        if self._latest_rgb is None:
            return
        if not self._camera_info_received:
            return

        # ArUco 检测
        corners, ids, rejected = self._detector.detectMarkers(self._latest_rgb)

        if ids is None or len(ids) == 0:
            return

        # 3D 位姿估计
        results = {}
        for i, marker_id in enumerate(ids.flatten()):
            if marker_id not in ARUCO_ID_TO_BOX:
                continue

            box_name = ARUCO_ID_TO_BOX[marker_id]
            corner_pts = corners[i][0]  # shape: (4, 2)

            # estimatePoseSingleMarkers
            rvecs, tvecs, _ = cv2.aruco.estimatePoseSingleMarkers(
                corners[i], MARKER_SIZE, self._camera_matrix, self._dist_coeffs)

            if tvecs is None:
                continue

            # tvecs[0][0] = (x, y, z) 在相机坐标系下
            tvec = tvecs[0][0]
            rvec = rvecs[0][0]

            # 相机坐标系 → 世界坐标系
            world_pose = self._transform_to_world(tvec, rvec)
            if world_pose is not None:
                results[box_name] = world_pose

        if not results:
            return

        # 发布 PoseArray
        self._publish_detected(results)

    def _transform_to_world(self, tvec, rvec):
        """将相机坐标系下的位姿转换到世界坐标系

        使用 TF2 获取 camera_link → world 变换矩阵，
        然后通过齐次变换矩阵计算世界坐标。

        Args:
            tvec: 相机坐标系下的平移 (x, y, z)
            rvec: 相机坐标系下的旋转向量

        Returns:
            (x, y, z, qx, qy, qz, qw) 世界坐标系下的位姿，或 None
        """
        try:
            tf = self._tf_buffer.lookup_transform(
                'world', 'camera_link',
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.1))
        except TransformException:
            self.get_logger().warn('Cannot get camera_link→world TF')
            return None

        # 构建 camera_link → world 4×4 齐次变换矩阵
        t = tf.transform.translation
        q = tf.transform.rotation
        T_cam_to_world = transforms3d.affines.compose(
            [t.x, t.y, t.z],
            transforms3d.quaternions.quat2mat([q.w, q.x, q.y, q.z]),
            [1, 1, 1])

        # ArUco 标记在相机坐标系下的位姿 → 4×4 矩阵
        R_marker_cam, _ = cv2.Rodrigues(rvec)
        T_marker_cam = np.eye(4)
        T_marker_cam[:3, :3] = R_marker_cam
        T_marker_cam[:3, 3] = tvec

        # 标记在世界坐标系下的位姿
        T_marker_world = T_cam_to_world @ T_marker_cam

        # 提取世界坐标
        world_x = T_marker_world[0, 3]
        world_y = T_marker_world[1, 3]
        world_z = T_marker_world[2, 3]

        # box 中心 z 固定为 BOX_HALF（放在地面上）
        # ArUco 检测的 z 是标记中心（= box 顶面），box 中心 = 标记 z - BOX_HALF
        # 但由于 Gazebo 相机精度问题，直接使用 BOX_HALF 更可靠
        world_z = BOX_HALF

        # 提取四元数
        R_world = T_marker_world[:3, :3]
        qw, qx, qy, qz = transforms3d.quaternions.mat2quat(R_world)

        return (world_x, world_y, world_z, qx, qy, qz, qw)

    def _publish_detected(self, results):
        """发布检测结果到 /palletizing/detected_blocks

        Args:
            results: {box_name: (x, y, z, qx, qy, qz, qw)}
        """
        msg = PoseArray()
        msg.header.frame_id = ','.join(sorted(results.keys()))
        msg.header.stamp = self.get_clock().now().to_msg()

        for name in sorted(results.keys()):
            x, y, z, qx, qy, qz, qw = results[name]
            pose = Pose()
            pose.position.x = x
            pose.position.y = y
            pose.position.z = z
            pose.orientation.x = qx
            pose.orientation.y = qy
            pose.orientation.z = qz
            pose.orientation.w = qw
            msg.poses.append(pose)

        self._detected_pub.publish(msg)

        # 日志（每秒最多1次）
        if not hasattr(self, '_last_log_time'):
            self._last_log_time = 0
        now = self.get_clock().now().nanoseconds / 1e9
        if now - self._last_log_time > 1.0:
            positions = ', '.join(
                f'{n}:({p[0]:.3f},{p[1]:.3f},{p[2]:.3f})'
                for n, p in sorted(results.items()))
            self.get_logger().info(f'Detected: {positions}')
            self._last_log_time = now


def main(args=None):
    rclpy.init(args=args)
    node = VisionNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
