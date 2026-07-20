"""
随机Spawn物料块节点

功能：
1. 在机械臂可达区域随机生成物料块位置
2. 通过Gazebo SpawnEntity服务动态spawn box
3. 发布 /palletizing/spawn_positions 通知视觉节点（用于精度对比）
4. 发布 /palletizing/spawn_skus 通知尺寸估计节点（用于 SKU 匹配验证）

支持两种模式：
  - multi_sku=False（阶段二兼容）：4 个 0.06m 立方体
  - multi_sku=True（阶段三）：6 种变长宽 SKU（高度统一 0.06m）
"""
import math
import random
import json

import rclpy
from rclpy.node import Node
from gazebo_msgs.srv import SpawnEntity
from std_msgs.msg import String
from geometry_msgs.msg import PoseArray, Pose

from aubo_palletizing.pallet_positions import (
    BOX_SIZE, BOX_HALF, BLOCK_NAMES,
    SKU_CATALOG, BOX_TO_SKU, BLOCK_NAMES_VLM, BOX_HEIGHT,
    SPAWN_X_RANGE, SPAWN_Y_RANGE, SPAWN_MIN_DISTANCE,
)

# 阶段二兼容默认值
NUM_BOXES = 4
MIN_BOX_DISTANCE = 0.10  # box中心最小间距（避免重叠）
REACH_X_RANGE = (0.25, 0.55)
REACH_Y_RANGE = (-0.30, -0.05)

# box颜色（6 种，区分不同 SKU）
BOX_COLORS = [
    (0.2, 0.6, 0.8),  # 蓝色
    (0.2, 0.8, 0.4),  # 绿色
    (0.8, 0.6, 0.2),  # 橙色
    (0.8, 0.2, 0.6),  # 粉色
    (0.6, 0.2, 0.8),  # 紫色
    (0.9, 0.9, 0.2),  # 黄色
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


def make_box_sdf(name, x, y, color, length, width, height):
    """生成高摩擦、低弹跳的 box SDF（支持任意长宽高）。"""
    r, g, b = color
    z = height / 2.0  # 中心高度，使底面贴地
    return f'''<?xml version="1.0"?>
<sdf version="1.6">
  <model name="{name}">
    <static>false</static>
    <pose>{x} {y} {z} 0 0 0</pose>
    <link name="link">
      <inertial>
        <mass>1.0</mass>
        <inertia>
          <ixx>0.0003</ixx><ixy>0</ixy><ixz>0</ixz>
          <iyy>0.0003</iyy><iyz>0</iyz>
          <izz>0.0003</izz>
        </inertia>
      </inertial>
      <velocity_decay>
        <linear>0.08</linear>
        <angular>0.12</angular>
      </velocity_decay>
      <collision name="collision">
        <geometry><box><size>{length} {width} {height}</size></box></geometry>
        <max_contacts>20</max_contacts>
        <surface>
          <friction>
            <ode>
              <mu>2.5</mu>
              <mu2>2.5</mu2>
              <slip1>0.0</slip1>
              <slip2>0.0</slip2>
            </ode>
          </friction>
          <bounce>
            <restitution_coefficient>0.0</restitution_coefficient>
            <threshold>100000.0</threshold>
          </bounce>
          <contact>
            <ode>
              <kp>1000000.0</kp>
              <kd>100.0</kd>
              <max_vel>0.01</max_vel>
              <min_depth>0.0005</min_depth>
            </ode>
          </contact>
        </surface>
      </collision>
      <visual name="visual_body">
        <geometry><box><size>{length} {width} {height}</size></box></geometry>
        <material>
          <ambient>{r} {g} {b} 1</ambient>
          <diffuse>{r} {g} {b} 1</diffuse>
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
        self.declare_parameter('multi_sku', False)  # 阶段三多 SKU 模式
        self._num_boxes = self.get_parameter('num_boxes').value
        self._multi_sku = self.get_parameter('multi_sku').value
        seed = self.get_parameter('seed').value
        if seed >= 0:
            random.seed(seed)
            self.get_logger().info(f'Using fixed seed: {seed}')

        # 根据模式选择参数
        if self._multi_sku:
            self._block_names = BLOCK_NAMES_VLM[:self._num_boxes]
            self._x_range = SPAWN_X_RANGE
            self._y_range = SPAWN_Y_RANGE
            self._min_dist = SPAWN_MIN_DISTANCE
            self.get_logger().info(
                f'Multi-SKU mode: {self._num_boxes} boxes, '
                f'spawn area X={self._x_range} Y={self._y_range}')
        else:
            self._block_names = BLOCK_NAMES[:self._num_boxes]
            self._x_range = REACH_X_RANGE
            self._y_range = REACH_Y_RANGE
            self._min_dist = MIN_BOX_DISTANCE

        # SpawnEntity 客户端
        self._spawn_client = self.create_client(SpawnEntity, '/spawn_entity')
        self.get_logger().info('Waiting for SpawnEntity service...')
        self._spawn_client.wait_for_service()
        self.get_logger().info('SpawnEntity service available')

        # 发布spawn结果
        self._result_pub = self.create_publisher(String, '/palletizing/spawn_result', 1)
        # 发布 SKU 信息（multi_sku 模式，供尺寸估计验证）
        self._sku_pub = self.create_publisher(String, '/palletizing/spawn_skus', 1)

        # spawn状态
        self._spawn_count = 0
        self._spawn_positions = {}
        self._spawn_skus = {}  # {box_name: {sku_id, length, width, height}}
        self._spawn_futures = []

        # 延迟1秒后开始spawn（确保Gazebo完全就绪）
        self._spawn_timer = self.create_timer(1.0, self._do_spawn)

    def _get_box_dimensions(self, box_name):
        """获取 box 的尺寸（length, width, height）"""
        if self._multi_sku:
            sku_id = BOX_TO_SKU[box_name]
            sku = SKU_CATALOG[sku_id]
            return sku['length'], sku['width'], sku['height'], sku_id
        else:
            return BOX_SIZE, BOX_SIZE, BOX_SIZE, None

    def _do_spawn(self):
        """执行spawn操作"""
        if self._spawn_timer:
            self.destroy_timer(self._spawn_timer)
            self._spawn_timer = None

        # 生成随机位置
        try:
            positions = generate_random_positions(
                self._num_boxes, self._x_range, self._y_range, self._min_dist)
        except RuntimeError as e:
            self.get_logger().error(str(e))
            return

        self.get_logger().info(f'Generated {len(positions)} random positions')

        # 逐个spawn box
        for i, (x, y) in enumerate(positions):
            name = self._block_names[i]
            color = BOX_COLORS[i % len(BOX_COLORS)]
            length, width, height, sku_id = self._get_box_dimensions(name)
            sdf = make_box_sdf(name, x, y, color, length, width, height)

            # 记录 SKU 信息
            if sku_id is not None:
                self._spawn_skus[name] = {
                    'sku_id': sku_id,
                    'length': length,
                    'width': width,
                    'height': height,
                }

            request = SpawnEntity.Request()
            request.name = name
            request.xml = sdf
            request.robot_namespace = ''
            request.initial_pose.orientation.w = 1.0
            request.reference_frame = 'world'

            self.get_logger().info(
                f'Spawning {name} at ({x:.3f}, {y:.3f}) '
                f'size={length}x{width}x{height}'
                + (f' sku={sku_id}' if sku_id else ''))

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

        # 发布spawn位置到 /palletizing/spawn_positions（PoseArray格式）
        # 供 vision_node 对比视觉检测精度
        pose_msg = PoseArray()
        pose_msg.header.frame_id = ','.join(
            sorted(self._spawn_positions.keys()))
        pose_msg.header.stamp = self.get_clock().now().to_msg()

        for name in sorted(self._spawn_positions.keys()):
            x, y = self._spawn_positions[name]
            pose = Pose()
            pose.position.x = x
            pose.position.y = y
            # z = height/2（box 中心高度）
            if name in self._spawn_skus:
                pose.position.z = self._spawn_skus[name]['height'] / 2.0
            else:
                pose.position.z = BOX_HALF
            pose.orientation.w = 1.0
            pose_msg.poses.append(pose)

        self._pose_pub = self.create_publisher(
            PoseArray, '/palletizing/spawn_positions', 1)
        # 延迟发布，确保订阅者已就绪
        self._pose_publish_timer = self.create_timer(
            0.5, self._publish_spawn_poses)
        self._pose_msg = pose_msg

        # 发布 SKU 信息（multi_sku 模式）
        if self._multi_sku and self._spawn_skus:
            self._sku_publish_timer = self.create_timer(
                0.5, self._publish_spawn_skus)

    def _publish_spawn_poses(self):
        """持续发布spawn位置，确保订阅者收到"""
        self._pose_msg.header.stamp = self.get_clock().now().to_msg()
        self._pose_pub.publish(self._pose_msg)

    def _publish_spawn_skus(self):
        """持续发布 SKU 信息（JSON），供尺寸估计验证"""
        sku_msg = String()
        sku_msg.data = json.dumps(self._spawn_skus)
        self._sku_pub.publish(sku_msg)


def main(args=None):
    rclpy.init(args=args)
    node = SpawnBoxesNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
