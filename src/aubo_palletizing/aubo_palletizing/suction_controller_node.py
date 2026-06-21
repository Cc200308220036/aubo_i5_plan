"""
吸盘控制节点 - IFRA LinkAttacher Fixed Joint 方案

核心逻辑：
  attach: 通过 IFRA LinkAttacher 创建 fixed joint，将 box 绑定到吸盘 link
          物理引擎自动处理跟随，无需高频 SetEntityState，无震荡
  detach: 删除 fixed joint，box 恢复自由体，受重力自然落到地面

服务接口（外部不变）：
  /suction/attach (std_srvs/Trigger): 绑定最近 box 到吸盘
  /suction/detach (std_srvs/Trigger): 解绑 box

Gazebo 接口（IFRA_LinkAttacher）：
  ATTACHLINK (linkattacher_msgs/srv/AttachLink): 创建 fixed joint
  DETACHLINK (linkattacher_msgs/srv/DetachLink): 删除 fixed joint
  /model_states 话题订阅: 获取 box 位置（用于接触判断）
"""
import rclpy
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
from std_srvs.srv import Trigger
from gazebo_msgs.msg import ModelStates
from tf2_ros import TransformException, Buffer, TransformListener
from linkattacher_msgs.srv import AttachLink, DetachLink
import math
import time


# 物料块参数
BOX_SIZE = 0.06
BOX_HALF = BOX_SIZE / 2  # 0.03

# 吸附判断阈值（3D 接触条件，收紧）
ATTACH_XY_THRESHOLD = 0.06  # xy 距离 60mm（box 尺寸 60mm，允许一定偏移）
ATTACH_Z_THRESHOLD = 0.02  # z 误差 20mm


class SuctionController(Node):
    def __init__(self):
        super().__init__('suction_controller')

        self.suction_active = False
        self.attached_model = None

        # Gazebo link attacher 参数
        # robot_model_name: Gazebo 中机器人模型的名称，可用 gz model --list 查看
        self.declare_parameter('robot_model_name', 'aubo')
        # robot_link_name: 必须是 Gazebo 物理引擎中实际存在的 link
        #   suction_cup_link 和 suction_tip_link 通过 fixed joint 连接到 wrist3_Link，
        #   Gazebo 物理引擎会将其合并到父 link，因此使用 wrist3_Link
        self.declare_parameter('robot_link_name', 'wrist3_Link')
        # box_link_name: Gazebo 中物料块的 link 名称（world 文件中 <link name="link">）
        self.declare_parameter('box_link_name', 'link')

        self.robot_model_name = self.get_parameter('robot_model_name').value
        self.robot_link_name = self.get_parameter('robot_link_name').value
        self.box_link_name = self.get_parameter('box_link_name').value

        # TF buffer for getting suction tip position
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # 关键：使用 ReentrantCallbackGroup 让 service callback 和 client callback
        # 可以在不同线程并行执行。否则 attach_callback 运行时，
        # link attacher client 的响应回调无法被处理，导致死锁。
        self._client_cb_group = ReentrantCallbackGroup()
        self._service_cb_group = ReentrantCallbackGroup()

        # IFRA LinkAttacher clients
        # 服务名由 IFRA Gazebo 插件注册，默认为 ATTACHLINK / DETACHLINK
        # 实际全名取决于 Gazebo 节点命名空间，可用 ros2 service list 查看
        self.attach_client = self.create_client(
            AttachLink, 'ATTACHLINK', callback_group=self._client_cb_group)
        self.detach_client = self.create_client(
            DetachLink, 'DETACHLINK', callback_group=self._client_cb_group)

        # 订阅 Gazebo model_states 话题获取 box 位置
        self._box_positions = {}  # {model_name: (x, y, z)}
        self._model_states_sub = self.create_subscription(
            ModelStates, '/model_states', self._model_states_callback, 1)

        # 服务端（外部接口不变）
        self.attach_srv = self.create_service(
            Trigger, '/suction/attach', self.attach_callback,
            callback_group=self._service_cb_group)
        self.detach_srv = self.create_service(
            Trigger, '/suction/detach', self.detach_callback,
            callback_group=self._service_cb_group)

        # 等待服务可用
        self.get_logger().info(
            'Suction controller initialized (IFRA LinkAttacher mode), '
            'waiting for link attacher services...')
        attach_ready = self.attach_client.wait_for_service(timeout_sec=10.0)
        detach_ready = self.detach_client.wait_for_service(timeout_sec=10.0)
        if attach_ready and detach_ready:
            self.get_logger().info(
                f'IFRA LinkAttacher services ready! '
                f'robot={self.robot_model_name}/{self.robot_link_name}, '
                f'box_link={self.box_link_name}')
        else:
            self.get_logger().error(
                f'IFRA LinkAttacher services NOT available! '
                f'ATTACHLINK={attach_ready}, DETACHLINK={detach_ready}. '
                f'Suction attach/detach will NOT work! '
                f'Check if gazebo_link_attacher plugin is loaded in world file.')

    def _model_states_callback(self, msg):
        """订阅 /model_states 话题，缓存 box 位置"""
        for i, name in enumerate(msg.name):
            if name.startswith('box_'):
                pos = msg.pose[i].position
                self._box_positions[name] = (pos.x, pos.y, pos.z)

    def get_tip_position(self):
        """通过 TF 获取吸盘 tip 在世界坐标系中的位置"""
        try:
            t = self.tf_buffer.lookup_transform(
                'world', 'suction_tip_link', rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.5))
            return (t.transform.translation.x,
                    t.transform.translation.y,
                    t.transform.translation.z)
        except TransformException:
            return None

    def _wait_for_future(self, future, timeout_sec=5.0):
        """在 service callback 中安全等待 future 完成

        使用轮询 future.done() 的方式等待。
        ReentrantCallbackGroup + MultiThreadedExecutor 保证
        client 的响应回调可以在其他线程中被处理。
        """
        start = time.time()
        while not future.done() and (time.time() - start) < timeout_sec:
            time.sleep(0.05)
        if future.done():
            return future.result()
        return None

    def attach_callback(self, request, response):
        """处理 /suction/attach 服务请求

        1. 查找最近的 box（3D 接触条件）
        2. 调用 IFRA LinkAttacher 创建 fixed joint
        """
        self.get_logger().info('>>> attach_callback ENTERED <<<')
        if self.suction_active:
            response.success = False
            response.message = f'already attached to {self.attached_model}'
            return response

        tip_pos = self.get_tip_position()
        if tip_pos is None:
            self.get_logger().warn('attach: cannot get suction_tip_link TF')
            response.success = False
            response.message = 'cannot get suction_tip_link TF'
            return response

        tip_x, tip_y, tip_z = tip_pos
        self.get_logger().info(
            f'attach: tip=({tip_x:.4f},{tip_y:.4f},{tip_z:.4f}), '
            f'boxes={list(self._box_positions.keys())}')

        if not self._box_positions:
            response.success = False
            response.message = 'no box positions cached yet'
            return response

        # 查找最近的 box（3D 接触条件）
        best_model = None
        best_xy_dist = float('inf')
        best_z_error = float('inf')

        for model_name, (bx, by, bz) in self._box_positions.items():
            xy_dist = math.sqrt((tip_x - bx)**2 + (tip_y - by)**2)
            z_error = tip_z - (bz + BOX_HALF)

            # 调试：输出每个 box 的位置和距离
            self.get_logger().info(
                f'  {model_name}: pos=({bx:.4f},{by:.4f},{bz:.4f}) '
                f'xy_dist={xy_dist:.4f} z_err={z_error:.4f}')

            if xy_dist < ATTACH_XY_THRESHOLD and abs(z_error) < ATTACH_Z_THRESHOLD:
                if xy_dist < best_xy_dist:
                    best_xy_dist = xy_dist
                    best_z_error = z_error
                    best_model = model_name

        if best_model is None:
            # 没有满足条件的 box，返回调试信息
            closest_model = None
            closest_dist = float('inf')
            closest_z_err = float('inf')
            for model_name, (bx, by, bz) in self._box_positions.items():
                xy_dist = math.sqrt((tip_x - bx)**2 + (tip_y - by)**2)
                z_error = tip_z - (bz + BOX_HALF)
                if xy_dist < closest_dist:
                    closest_dist = xy_dist
                    closest_z_err = z_error
                    closest_model = model_name

            response.success = False
            if closest_model:
                response.message = (
                    f'no box contact: closest={closest_model} '
                    f'xy={closest_dist:.4f} z_err={closest_z_err:.4f} '
                    f'tip=({tip_x:.3f},{tip_y:.3f},{tip_z:.3f})')
            else:
                response.message = 'no box found near suction tip'
            self.get_logger().warn(f'attach FAILED: {response.message}')
            return response

        # 调用 IFRA LinkAttacher 创建 fixed joint
        req = AttachLink.Request()
        req.model1_name = self.robot_model_name
        req.link1_name = self.robot_link_name
        req.model2_name = best_model
        req.link2_name = self.box_link_name

        self.get_logger().info(
            f'attach: calling ATTACHLINK: '
            f'{self.robot_model_name}/{self.robot_link_name} <-> '
            f'{best_model}/{self.box_link_name}')

        future = self.attach_client.call_async(req)
        result = self._wait_for_future(future, timeout_sec=5.0)

        if result is None:
            response.success = False
            response.message = 'IFRA LinkAttacher ATTACHLINK service call timed out'
            self.get_logger().error(response.message)
            return response

        if not result.success:
            response.success = False
            response.message = (
                f'IFRA LinkAttacher attach failed: {result.message}')
            self.get_logger().error(response.message)
            return response

        # 绑定成功
        self.attached_model = best_model
        self.suction_active = True

        self.get_logger().info(
            f'Suction ON - attached to {best_model} via fixed_joint '
            f'(xy_dist={best_xy_dist:.4f}m, z_error={best_z_error:.4f}m) '
            f'[{self.robot_model_name}/{self.robot_link_name} <-> '
            f'{best_model}/{self.box_link_name}]')

        response.success = True
        response.message = (
            f'attached_model={best_model}; '
            f'xy_dist={best_xy_dist:.4f}; z_error={best_z_error:.4f}')
        return response

    def detach_callback(self, request, response):
        """处理 /suction/detach 服务请求

        调用 IFRA LinkAttacher 删除 fixed joint → box 恢复自由体 → 受重力落到地面
        """
        if not self.suction_active:
            response.success = True
            response.message = 'not attached, nothing to detach'
            return response

        model_name = self.attached_model

        # 调用 IFRA LinkAttacher 删除 fixed joint
        req = DetachLink.Request()
        req.model1_name = self.robot_model_name
        req.link1_name = self.robot_link_name
        req.model2_name = model_name
        req.link2_name = self.box_link_name

        self.get_logger().info(
            f'detach: calling DETACHLINK: '
            f'{self.robot_model_name}/{self.robot_link_name} <-> '
            f'{model_name}/{self.box_link_name}')

        future = self.detach_client.call_async(req)
        result = self._wait_for_future(future, timeout_sec=5.0)

        if result is None:
            self.get_logger().warn(
                'IFRA LinkAttacher DETACHLINK service call timed out')
        elif not result.success:
            self.get_logger().warn(
                f'IFRA LinkAttacher detach failed: {result.message}')

        self.suction_active = False
        self.attached_model = None

        self.get_logger().info(
            f'Suction OFF - released {model_name} via fixed_joint detach '
            f'(gravity restored)')

        response.success = True
        response.message = f'detached {model_name}, gravity restored'
        return response


def main(args=None):
    rclpy.init(args=args)
    node = SuctionController()
    # 必须使用 MultiThreadedExecutor，因为 service callback 内部
    # 需要调用 link attacher 服务并阻塞等待响应
    executor = rclpy.executors.MultiThreadedExecutor()
    executor.add_node(node)
    executor.spin()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
