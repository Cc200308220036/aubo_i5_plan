"""
随机Spawn物料块节点

功能：
1. 在机械臂可达区域随机生成4个box位置
2. 通过Gazebo SpawnEntity服务动态spawn box（带ArUco标记）
3. 发布 world→camera_link 静态TF
4. 发布 /palletizing/spawn_result 通知码垛节点

ArUco标记方案：
  每个box顶面贴一个ArUco标记（ID=0~3）
  使用 DICT_4X4_50 字典（4×4位，50个标记，足够4个box）
  标记尺寸 0.04m × 0.04m（box顶面0.06m内）
"""
import math
import random

import rclpy
from rclpy.node import Node
from gazebo_msgs.srv import SpawnEntity
from geometry_msgs.msg import TransformStamped
from std_msgs.msg import String
from geometry_msgs.msg import PoseArray, Pose
from tf2_ros import TransformBroadcaster


BOX_SIZE = 0.06
BOX_HALF = BOX_SIZE / 2
NUM_BOXES = 4
MIN_BOX_DISTANCE = 0.10  # box中心最小间距（避免重叠）

# 可达区域（Aubo i5 臂长~0.9m，安全工作半径~0.6m）
REACH_X_RANGE = (0.25, 0.55)
REACH_Y_RANGE = (-0.30, -0.05)

# 相机参数
CAMERA_X = 0.40
CAMERA_Y = -0.15
CAMERA_Z = 1.5

# ArUco 标记 ID 映射
ARUCO_IDS = {'box_0': 0, 'box_1': 1, 'box_2': 2, 'box_3': 3}
BLOCK_NAMES = ['box_0', 'box_1', 'box_2', 'box_3']

# box颜色（与ArUco ID对应）
BOX_COLORS = [
    (0.2, 0.6, 0.8),  # 蓝色
    (0.2, 0.8, 0.4),  # 绿色
    (0.8, 0.6, 0.2),  # 橙色
    (0.8, 0.2, 0.6),  # 粉色
]


def generate_random_positions(n, x_range, y_range, min_dist):
    """在指定区域内随机生成n个位置，保证最小间距"""
    positions = []
    max_attempts = n * 200
    for _ in range(max_attempts):
        if len(positions) >= n:
            break
        x = random.uniform(*x_range)
        y = random.uniform(*y_range)
        if all(math.hypot(x - px, y - py) >= min_dist for px, py in positions):
            positions.append((x, y))
    if len(positions) < n:
        raise RuntimeError(f'Cannot generate {n} non-overlapping positions, only got {len(positions)}')
    return positions


def make_box_sdf(name, x, y, aruco_id, color):
    """生成带ArUco标记的box SDF字符串"""
    r, g, b = color
    return f'''<?xml version="1.0"?>
<sdf version="1.6">
  <model name="{name}">
    <static>false</static>
    <pose>{x} {y} {BOX_HALF} 0 0 0</pose>
    <link name="link">
      <inertial>
        <mass>1.0</mass>
        <inertia>
          <ixx>0.0003</ixx><ixy>0</ixy><ixz>0</ixz>
          <iyy>0.0003</iyy><iyz>0</iyz>
          <izz>0.0003</izz>
        </inertia>
      </inertial>
      <collision name="collision">
        <geometry><box><size>{BOX_SIZE} {BOX_SIZE} {BOX_SIZE}</size></box></geometry>
      </collision>
      <visual name="visual_body">
        <geometry><box><size>{BOX_SIZE} {BOX_SIZE} {BOX_SIZE}</size></box></geometry>
        <material>
          <ambient>{r} {g} {b} 1</ambient>
          <diffuse>{r} {g} {b} 1</diffuse>
        </material>
      </visual>
      <visual name="visual_aruco">
        <pose>0 0 {BOX_HALF + 0.0005} 0 0 0</pose>
        <geometry><box><size>0.05 0.05 0.001</size></box></geometry>
        <material>
          <script>
            <uri>file://media/materials/scripts/aruco.material</uri>
            <name>aruco_marker_{aruco_id}</name>
          </script>
        </material>
      </visual>
    </link>
  </model>
</sdf>'''


class SpawnBoxesNode(Node):
    def __init__(self):
        super().__init__('spawn_boxes_node')

        # 参数
        self.declare_parameter('num_boxes', NUM_BOXES)
        self.declare_parameter('seed', -1)  # -1表示使用随机种子
        self._num_boxes = self.get_parameter('num_boxes').value
        seed = self.get_parameter('seed').value
        if seed >= 0:
            random.seed(seed)
            self.get_logger().info(f'Using fixed seed: {seed}')

        # SpawnEntity 客户端
        self._spawn_client = self.create_client(SpawnEntity, '/spawn_entity')
        self.get_logger().info('Waiting for SpawnEntity service...')
        self._spawn_client.wait_for_service()
        self.get_logger().info('SpawnEntity service available')

        # 静态TF广播器
        self._tf_broadcaster = TransformBroadcaster(self)

        # 发布spawn结果
        self._result_pub = self.create_publisher(String, '/palletizing/spawn_result', 1)

        # spawn状态
        self._spawn_count = 0
        self._spawn_positions = {}
        self._spawn_futures = []

        # 延迟1秒后开始spawn（确保Gazebo完全就绪）
        self._spawn_timer = self.create_timer(1.0, self._do_spawn)

    def _do_spawn(self):
        """执行spawn操作"""
        if self._spawn_timer:
            self.destroy_timer(self._spawn_timer)
            self._spawn_timer = None

        # 生成随机位置
        try:
            positions = generate_random_positions(
                self._num_boxes, REACH_X_RANGE, REACH_Y_RANGE, MIN_BOX_DISTANCE)
        except RuntimeError as e:
            self.get_logger().error(str(e))
            return

        self.get_logger().info(f'Generated {len(positions)} random positions')

        # 逐个spawn box
        for i, (x, y) in enumerate(positions):
            name = BLOCK_NAMES[i]
            aruco_id = ARUCO_IDS[name]
            color = BOX_COLORS[i]
            sdf = make_box_sdf(name, x, y, aruco_id, color)

            request = SpawnEntity.Request()
            request.name = name
            request.xml = sdf
            request.robot_namespace = ''
            request.initial_pose.orientation.w = 1.0
            request.reference_frame = 'world'

            self.get_logger().info(
                f'Spawning {name} at ({x:.3f}, {y:.3f}, {BOX_HALF:.3f}), '
                f'ArUco ID={aruco_id}')

            future = self._spawn_client.call_async(request)
            future.add_done_callback(
                lambda f, n=name, px=x, py=y: self._spawn_callback(f, n, px, py))
            self._spawn_futures.append(future)

    def _spawn_callback(self, future, name, x, y):
        """单个box spawn完成回调"""
        try:
            result = future.result()
            if result.success:
                self._spawn_count += 1
                self._spawn_positions[name] = (x, y)
                self.get_logger().info(
                    f'Spawned {name} at ({x:.3f}, {y:.3f}) '
                    f'[{self._spawn_count}/{self._num_boxes}]')
            else:
                self.get_logger().error(
                    f'Failed to spawn {name}: {result.status_message}')
        except Exception as e:
            self.get_logger().error(f'Spawn {name} exception: {e}')

        # 所有box都spawn完成
        if self._spawn_count >= self._num_boxes:
            self._on_all_spawned()

    def _on_all_spawned(self):
        """所有box spawn完成后"""
        self.get_logger().info(
            f'All {self._num_boxes} boxes spawned successfully!')

        # 发布spawn结果（String格式，供调试）
        result_msg = String()
        positions_str = ', '.join(
            f'{name}:({x:.3f},{y:.3f})'
            for name, (x, y) in sorted(self._spawn_positions.items()))
        result_msg.data = f'spawned_{self._num_boxes}_boxes: {positions_str}'
        self._result_pub.publish(result_msg)

        # 发布spawn位置到 /palletizing/detected_blocks（PoseArray格式）
        # 与 vision_node 使用相同话题，palletizing_task_node 可直接订阅
        pose_msg = PoseArray()
        pose_msg.header.frame_id = ','.join(
            sorted(self._spawn_positions.keys()))
        pose_msg.header.stamp = self.get_clock().now().to_msg()

        for name in sorted(self._spawn_positions.keys()):
            x, y = self._spawn_positions[name]
            pose = Pose()
            pose.position.x = x
            pose.position.y = y
            pose.position.z = BOX_HALF
            pose.orientation.w = 1.0
            pose_msg.poses.append(pose)

        self._pose_pub = self.create_publisher(
            PoseArray, '/palletizing/detected_blocks', 1)
        # 延迟发布，确保订阅者已就绪
        self._pose_publish_timer = self.create_timer(
            0.5, self._publish_spawn_poses)
        self._pose_msg = pose_msg

        # 开始定时发布静态TF
        self._tf_timer = self.create_timer(1.0, self._publish_tf)
        self._publish_tf()  # 立即发布一次

    def _publish_spawn_poses(self):
        """持续发布spawn位置，确保订阅者收到"""
        self._pose_msg.header.stamp = self.get_clock().now().to_msg()
        self._pose_pub.publish(self._pose_msg)

    def _publish_tf(self):
        """发布 world → camera_link 静态TF

        相机 pose: (0.40, -0.15, 1.5, roll=0, pitch=π, yaw=0)
        pitch=π 对应绕 y 轴旋转 180°，四元数 = (0, 1, 0, 0)
        """
        t = TransformStamped()
        t.header.frame_id = 'world'
        t.child_frame_id = 'camera_link'
        t.header.stamp = self.get_clock().now().to_msg()
        t.transform.translation.x = CAMERA_X
        t.transform.translation.y = CAMERA_Y
        t.transform.translation.z = CAMERA_Z
        # pitch=π: 绕y轴旋转180°，四元数=(0, 1, 0, 0)
        t.transform.rotation.x = 0.0
        t.transform.rotation.y = 1.0
        t.transform.rotation.z = 0.0
        t.transform.rotation.w = 0.0
        self._tf_broadcaster.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)
    node = SpawnBoxesNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
