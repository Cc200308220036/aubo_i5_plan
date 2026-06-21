#!/usr/bin/env python3
"""
RGB-D 相机位置交互调整工具（最终版）

OpenCV 窗口实时显示相机画面，键盘调整位置和姿态，按 Enter 自动同步修改所有代码文件。

操作（焦点在 OpenCV 窗口上）：
  W/S    : X 轴 ±step
  A/D    : Y 轴 ±step
  Q/E    : Z 轴 ±step
  I/K    : Pitch ±angle_step (俯仰角)
  J/L    : Yaw ±angle_step   (偏航角)
  U/O    : Roll ±angle_step  (翻滚角)
  +/-    : 调整步长（位置 0.02m / 角度 5°）
  R      : 重置到初始位置
  Enter  : 确认并自动写入所有代码文件
  Esc    : 退出
"""

import math
import re
import os
import numpy as np
import cv2

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from tf2_ros import StaticTransformBroadcaster
from gazebo_msgs.srv import SetEntityState
from gazebo_msgs.msg import EntityState

# ===== 目标文件路径（相对于工作空间） =====
WORKSPACE = os.path.expanduser('~/aubo_ros2_ws')
WORLD_FILE = os.path.join(WORKSPACE, 'src/aubo_ros2_driver/aubo_gazebo/worlds/palletizing.world')
VISION_NODE_FILE = os.path.join(WORKSPACE, 'src/aubo_palletizing/aubo_palletizing/vision_node.py')
LAUNCH_FILE = os.path.join(WORKSPACE, 'src/aubo_palletizing/launch/vision_palletizing.launch.py')

# 步长
POS_STEP = 0.02
ANGLE_STEP = math.radians(5)

WINDOW_NAME = 'RGB-D Camera Adjuster'


def rpy_to_quat(roll, pitch, yaw):
    """RPY → 四元数"""
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    w = cr * cp * cy + sr * sp * sy
    x = sr * cp * cy - cr * sp * sy
    y = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy
    return x, y, z, w


def read_current_pose_from_world():
    """从 palletizing.world 读取当前相机 pose，作为初始值"""
    try:
        with open(WORLD_FILE, 'r') as f:
            content = f.read()
        # 匹配 <pose>x y z roll pitch yaw</pose>（在 pick_rgbd_camera 模型内）
        m = re.search(r'<model name="pick_rgbd_camera">.*?<pose>([\d.\-\s]+)</pose>', content, re.DOTALL)
        if m:
            vals = m.group(1).strip().split()
            x, y, z = float(vals[0]), float(vals[1]), float(vals[2])
            roll, pitch, yaw = float(vals[3]), float(vals[4]), float(vals[5])
            return x, y, z, roll, pitch, yaw
    except Exception:
        pass
    # 默认值
    return 0.58, -0.15, 1.14, 0.0, math.pi / 2, 0.0


class CameraAdjuster(Node):
    def __init__(self):
        super().__init__('camera_adjuster')

        # 从 world 文件读取当前配置作为初始值
        init_x, init_y, init_z, init_roll, init_pitch, init_yaw = read_current_pose_from_world()
        self.x = init_x
        self.y = init_y
        self.z = init_z
        self.roll = init_roll
        self.pitch = init_pitch
        self.yaw = init_yaw
        self.pos_step = POS_STEP
        self.angle_step = ANGLE_STEP

        # 图像
        self._bridge = CvBridge()
        self._latest_rgb = None
        self._latest_depth = None

        # 订阅 RGB 和深度图（BEST_EFFORT QoS 匹配 Gazebo）
        qos_image = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1)
        self._rgb_sub = self.create_subscription(
            Image, '/pick_camera/rgb/image_raw',
            self._rgb_cb, qos_profile=qos_image)
        self._depth_sub = self.create_subscription(
            Image, '/pick_camera/depth/image_raw',
            self._depth_cb, qos_profile=qos_image)

        # TF 发布器
        self._tf_broadcaster = StaticTransformBroadcaster(self)
        self._publish_tf()

        # Gazebo 模型移动客户端
        self._set_state_client = self.create_client(
            SetEntityState, '/set_entity_state')
        self._move_camera_in_gazebo()

        self.get_logger().info(
            f'Camera adjuster started. Pos=({self.x:.2f},{self.y:.2f},{self.z:.2f}) '
            f'RPY=({math.degrees(self.roll):.1f},{math.degrees(self.pitch):.1f},{math.degrees(self.yaw):.1f})°')

    def _rgb_cb(self, msg):
        try:
            self._latest_rgb = self._bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception:
            pass

    def _depth_cb(self, msg):
        try:
            depth = self._bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
            if depth.dtype in (np.uint16, np.int16):
                depth = depth.astype(np.float32) / 1000.0
            else:
                depth = depth.astype(np.float32)
            valid = depth[depth > 0.01]
            if len(valid) > 0:
                d_min, d_max = valid.min(), min(valid.max(), 5.0)
            else:
                d_min, d_max = 0.0, 1.0
            if d_max > d_min:
                norm = np.clip((depth - d_min) / (d_max - d_min), 0, 1)
            else:
                norm = np.zeros_like(depth)
            self._latest_depth = (norm * 255).astype(np.uint8)
        except Exception:
            pass

    def _publish_tf(self):
        """发布相机静态 TF"""
        qx, qy, qz, qw = rpy_to_quat(self.roll, self.pitch, self.yaw)

        t1 = TransformStamped()
        t1.header.frame_id = 'world'
        t1.header.stamp = self.get_clock().now().to_msg()
        t1.child_frame_id = 'pick_rgbd_camera_link'
        t1.transform.translation.x = self.x
        t1.transform.translation.y = self.y
        t1.transform.translation.z = self.z
        t1.transform.rotation.x = qx
        t1.transform.rotation.y = qy
        t1.transform.rotation.z = qz
        t1.transform.rotation.w = qw

        t2 = TransformStamped()
        t2.header.frame_id = 'pick_rgbd_camera_link'
        t2.header.stamp = self.get_clock().now().to_msg()
        t2.child_frame_id = 'pick_rgbd_camera_optical_frame'
        t2.transform.rotation.w = 1.0

        self._tf_broadcaster.sendTransform([t1, t2])

    def _move_camera_in_gazebo(self):
        """通过 Gazebo 服务移动相机模型"""
        if not self._set_state_client.service_is_ready():
            self.get_logger().warn(
                'Gazebo /set_entity_state service not ready, skipping model move',
                throttle_duration_sec=5.0)
            return

        qx, qy, qz, qw = rpy_to_quat(self.roll, self.pitch, self.yaw)

        req = SetEntityState.Request()
        req.state = EntityState()
        req.state.name = 'pick_rgbd_camera'
        req.state.pose.position.x = self.x
        req.state.pose.position.y = self.y
        req.state.pose.position.z = self.z
        req.state.pose.orientation.x = qx
        req.state.pose.orientation.y = qy
        req.state.pose.orientation.z = qz
        req.state.pose.orientation.w = qw

        self._set_state_client.call_async(req)

    def move_pos(self, dx=0.0, dy=0.0, dz=0.0):
        self.x += dx
        self.y += dy
        self.z += dz
        self._move_camera_in_gazebo()
        self._publish_tf()

    def move_angle(self, droll=0.0, dpitch=0.0, dyaw=0.0):
        self.roll += droll
        self.pitch += dpitch
        self.yaw += dyaw
        self._move_camera_in_gazebo()
        self._publish_tf()

    def reset(self):
        """重置到 world 文件中的配置"""
        init_x, init_y, init_z, init_roll, init_pitch, init_yaw = read_current_pose_from_world()
        self.x, self.y, self.z = init_x, init_y, init_z
        self.roll, self.pitch, self.yaw = init_roll, init_pitch, init_yaw
        self._move_camera_in_gazebo()
        self._publish_tf()

    def get_display_image(self):
        """生成带位置信息叠加的显示图像"""
        h, w = 480, 640
        display = np.zeros((h, w * 2, 3), dtype=np.uint8)

        if self._latest_rgb is not None:
            rgb = cv2.resize(self._latest_rgb, (w, h))
            display[:, :w] = rgb
        else:
            cv2.putText(display, 'Waiting for RGB...', (w // 2 - 100, h // 2),
                        cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 0, 255), 2)

        if self._latest_depth is not None:
            depth_color = cv2.applyColorMap(
                cv2.resize(self._latest_depth, (w, h)), cv2.COLORMAP_JET)
            display[:, w:] = depth_color
        else:
            cv2.putText(display, 'Waiting for Depth...', (w + w // 2 - 110, h // 2),
                        cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 0, 255), 2)

        info_lines = [
            f'Pos: x={self.x:.3f}  y={self.y:.3f}  z={self.z:.3f}',
            f'RPY: roll={math.degrees(self.roll):.1f}  pitch={math.degrees(self.pitch):.1f}  yaw={math.degrees(self.yaw):.1f} (deg)',
            f'Step: pos={self.pos_step:.3f}m  angle={math.degrees(self.angle_step):.1f}deg',
            f'W/S=X  A/D=Y  Q/E=Z  I/K=Pitch  J/L=Yaw  U/O=Roll',
            f'Enter=SAVE to files  Esc=quit',
        ]
        for i, line in enumerate(info_lines):
            cv2.putText(display, line, (10, 25 + i * 22),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1,
                        cv2.LINE_AA)

        cv2.putText(display, 'RGB', (w // 2 - 20, h - 10),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
        cv2.putText(display, 'Depth', (w + w // 2 - 30, h - 10),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)

        return display

    def apply_to_files(self):
        """将当前相机位置自动写入三个代码文件"""
        qx, qy, qz, qw = rpy_to_quat(self.roll, self.pitch, self.yaw)
        pitch_deg = math.degrees(self.pitch)
        roll_deg = math.degrees(self.roll)
        yaw_deg = math.degrees(self.yaw)

        results = []

        # ===== 1. palletizing.world =====
        try:
            with open(WORLD_FILE, 'r') as f:
                content = f.read()

            # 替换 <pose> 标签（在 pick_rgbd_camera 模型内）
            new_pose = f'<pose>{self.x:.2f} {self.y:.2f} {self.z:.2f} {self.roll:.5f} {self.pitch:.5f} {self.yaw:.5f}</pose>'
            content = re.sub(
                r'(<model name="pick_rgbd_camera">.*?<pose>)([\d.\-\s]+)(</pose>)',
                rf'\g<1>{self.x:.2f} {self.y:.2f} {self.z:.2f} {self.roll:.5f} {self.pitch:.5f} {self.yaw:.5f}\g<3>',
                content,
                flags=re.DOTALL)

            # 替换注释
            content = re.sub(
                r'(<!-- 位置：Pick区域上方)\d+\.\d+m，pitch=[^>]+( -->)',
                rf'\g<1>{self.z:.2f}m，pitch={pitch_deg:.0f}°垂直朝下看\g<2>',
                content)

            with open(WORLD_FILE, 'w') as f:
                f.write(content)
            results.append(f'  [OK] {WORLD_FILE}')
        except Exception as e:
            results.append(f'  [FAIL] {WORLD_FILE}: {e}')

        # ===== 2. vision_node.py =====
        try:
            with open(VISION_NODE_FILE, 'r') as f:
                content = f.read()

            # 替换注释行
            content = re.sub(
                r"# 相机位置: \([\d.\-\s]+\), pitch=[^\n]+",
                f"# 相机位置: ({self.x:.2f}, {self.y:.2f}, {self.z:.2f}), pitch={pitch_deg:.0f}° (垂直朝下看)",
                content)
            content = re.sub(
                r"# RPY\([\d.\-\s]+\) → q = \([\d.\s]+\)",
                f"# RPY(0, {pitch_deg:.0f}°, 0) → q = ({qx:.4f}, {qy:.4f}, {qz:.4f}, {qw:.4f})",
                content)

            # 替换 translation
            content = re.sub(
                r't1\.transform\.translation\.x = [\d.\-]+',
                f't1.transform.translation.x = {self.x:.2f}',
                content)
            content = re.sub(
                r't1\.transform\.translation\.y = [\d.\-]+',
                f't1.transform.translation.y = {self.y:.2f}',
                content)
            content = re.sub(
                r't1\.transform\.translation\.z = [\d.\-]+',
                f't1.transform.translation.z = {self.z:.2f}',
                content)

            # 替换 rotation（按 x, y, z, w 顺序）
            content = re.sub(
                r't1\.transform\.rotation\.x = [\d.\-]+',
                f't1.transform.rotation.x = {qx:.4f}',
                content)
            content = re.sub(
                r't1\.transform\.rotation\.y = [\d.\-]+',
                f't1.transform.rotation.y = {qy:.4f}',
                content)
            content = re.sub(
                r't1\.transform\.rotation\.z = [\d.\-]+',
                f't1.transform.rotation.z = {qz:.4f}',
                content)
            content = re.sub(
                r't1\.transform\.rotation\.w = [\d.\-]+',
                f't1.transform.rotation.w = {qw:.4f}',
                content)

            with open(VISION_NODE_FILE, 'w') as f:
                f.write(content)
            results.append(f'  [OK] {VISION_NODE_FILE}')
        except Exception as e:
            results.append(f'  [FAIL] {VISION_NODE_FILE}: {e}')

        # ===== 3. vision_palletizing.launch.py =====
        try:
            with open(LAUNCH_FILE, 'r') as f:
                content = f.read()

            # 替换注释
            content = re.sub(
                r"# 相机位置: \([\d.\-\s]+\), pitch=[^\n]+",
                f"# 相机位置: ({self.x:.2f}, {self.y:.2f}, {self.z:.2f}), pitch={pitch_deg:.0f}° (垂直朝下看)",
                content)
            content = re.sub(
                r"# RPY\([\d.\-\s]+\) → q = \([\d.\s]+\)",
                f"# RPY(0, {pitch_deg:.0f}°, 0) → q = ({qx:.4f}, {qy:.4f}, {qz:.4f}, {qw:.4f})",
                content)

            # 替换 x, y, z 参数行
            content = re.sub(
                r"'[\d.\-]+', '[\d.\-]+', '[\d.\-]+',\s*# x, y, z",
                f"'{self.x:.2f}', '{self.y:.2f}', '{self.z:.2f}',   # x, y, z",
                content)

            # 替换 quaternion 参数行
            content = re.sub(
                r"'[\d.\-]+', '[\d.\-]+', '[\d.\-]+', '[\d.\-]+',\s*# quaternion[^']*",
                f"'{qx:.4f}', '{qy:.4f}', '{qz:.4f}', '{qw:.4f}',  # quaternion (pitch={pitch_deg:.0f}°)",
                content)

            with open(LAUNCH_FILE, 'w') as f:
                f.write(content)
            results.append(f'  [OK] {LAUNCH_FILE}')
        except Exception as e:
            results.append(f'  [FAIL] {LAUNCH_FILE}: {e}')

        # ===== 4. adjust_camera.py 自身（更新初始值常量） =====
        try:
            self_file = os.path.abspath(__file__)
            # 如果是 install 目录的副本，找源文件
            if 'install/' in self_file:
                self_file = self_file.replace(
                    os.path.join(WORKSPACE, 'install/aubo_palletizing/lib/python3.10/site-packages/aubo_palletizing/adjust_camera.py'),
                    os.path.join(WORKSPACE, 'src/aubo_palletizing/aubo_palletizing/adjust_camera.py'))
            if os.path.exists(self_file):
                with open(self_file, 'r') as f:
                    content = f.read()
                # 不再需要更新 INIT 常量，因为现在从 world 文件读取
                # 但更新文件路径注释中的参考值
                results.append(f'  [SKIP] {self_file} (reads from world file at startup)')
            else:
                results.append(f'  [SKIP] adjust_camera.py (not found)')
        except Exception as e:
            results.append(f'  [SKIP] adjust_camera.py: {e}')

        # 输出结果
        print('\n')
        print('=' * 70)
        print('  RGB-D 相机位置配置 - 自动写入结果')
        print('=' * 70)
        print(f'\n  当前位置: x={self.x:.3f}, y={self.y:.3f}, z={self.z:.3f}')
        print(f'  RPY: roll={roll_deg:.1f}°, pitch={pitch_deg:.1f}°, yaw={yaw_deg:.1f}°')
        print(f'  四元数: x={qx:.4f} y={qy:.4f} z={qz:.4f} w={qw:.4f}')
        print()
        for r in results:
            print(r)
        print()
        print('  请重新编译: colcon build --packages-select aubo_palletizing aubo_gazebo')
        print('=' * 70)


def main():
    rclpy.init()
    node = CameraAdjuster()

    # 读取当前配置
    init_x, init_y, init_z, init_roll, init_pitch, init_yaw = read_current_pose_from_world()

    print('\n=== RGB-D 相机位置调整工具（最终版）===')
    print('  请将焦点放在 OpenCV 窗口上操作键盘')
    print('  位置:')
    print('    W/S : X 轴 ±step    (前后)')
    print('    A/D : Y 轴 ±step    (左右)')
    print('    Q/E : Z 轴 ±step    (上下)')
    print('  姿态:')
    print('    I/K : Pitch ±step   (俯仰角)')
    print('    J/L : Yaw ±step     (偏航角)')
    print('    U/O : Roll ±step    (翻滚角)')
    print('  其他:')
    print('    +/- : 调整步长')
    print('    R   : 重置到初始位置')
    print('    Enter: 确认并自动写入所有代码文件')
    print('    Esc  : 退出')
    print(f'\n  当前配置 (from world): x={init_x:.2f}, y={init_y:.2f}, z={init_z:.2f}')
    print(f'  RPY: roll={math.degrees(init_roll):.1f}°, pitch={math.degrees(init_pitch):.1f}°, yaw={math.degrees(init_yaw):.1f}°')
    print()

    cv2.namedWindow(WINDOW_NAME, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(WINDOW_NAME, 1280, 480)

    running = True
    while running:
        rclpy.spin_once(node, timeout_sec=0.05)

        display = node.get_display_image()
        cv2.imshow(WINDOW_NAME, display)

        key = cv2.waitKey(30) & 0xFF

        if key == 255:
            continue

        # 位置调整
        if key == ord('w') or key == ord('W'):
            node.move_pos(dx=node.pos_step)
        elif key == ord('s') or key == ord('S'):
            node.move_pos(dx=-node.pos_step)
        elif key == ord('a') or key == ord('A'):
            node.move_pos(dy=-node.pos_step)
        elif key == ord('d') or key == ord('D'):
            node.move_pos(dy=node.pos_step)
        elif key == ord('q') or key == ord('Q'):
            node.move_pos(dz=node.pos_step)
        elif key == ord('e') or key == ord('E'):
            node.move_pos(dz=-node.pos_step)

        # 姿态调整
        elif key == ord('i') or key == ord('I'):
            node.move_angle(dpitch=node.angle_step)
        elif key == ord('k') or key == ord('K'):
            node.move_angle(dpitch=-node.angle_step)
        elif key == ord('j') or key == ord('J'):
            node.move_angle(dyaw=node.angle_step)
        elif key == ord('l') or key == ord('L'):
            node.move_angle(dyaw=-node.angle_step)
        elif key == ord('u') or key == ord('U'):
            node.move_angle(droll=node.angle_step)
        elif key == ord('o') or key == ord('O'):
            node.move_angle(droll=-node.angle_step)

        # 步长调整
        elif key == ord('+') or key == ord('='):
            node.pos_step = min(node.pos_step * 2, 0.2)
            node.angle_step = min(node.angle_step * 2, math.radians(45))
            print(f'  Step: pos={node.pos_step:.3f}m, angle={math.degrees(node.angle_step):.1f}°')
        elif key == ord('-') or key == ord('_'):
            node.pos_step = max(node.pos_step / 2, 0.005)
            node.angle_step = max(node.angle_step / 2, math.radians(1))
            print(f'  Step: pos={node.pos_step:.3f}m, angle={math.degrees(node.angle_step):.1f}°')

        # 重置
        elif key == ord('r') or key == ord('R'):
            node.reset()
            print(f'  Reset: pos=({node.x:.3f},{node.y:.3f},{node.z:.3f}) '
                  f'RPY=({math.degrees(node.roll):.1f},{math.degrees(node.pitch):.1f},{math.degrees(node.yaw):.1f})°')

        # 确认并自动写入文件
        elif key == 13:  # Enter
            node.apply_to_files()

        # 退出
        elif key == 27:  # Esc
            print('\n  退出调整工具')
            running = False

    cv2.destroyAllWindows()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
