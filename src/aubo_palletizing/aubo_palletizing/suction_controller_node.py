"""
吸盘控制节点 - 重力管理版本

核心逻辑：
  attach: 启动高频(50Hz) SetEntityState 更新，强制 box 位置跟随吸盘 tip，
          每帧设 twist=0 抵消重力 → 等效于 box 重力=0，不会振荡
  detach: 停止位置更新，box 恢复受重力影响，自然落到地面

服务接口：
  /suction/attach (std_srvs/Trigger): 绑定最近 box 到吸盘
  /suction/detach (std_srvs/Trigger): 解绑 box，恢复重力

Gazebo 接口：
  /set_entity_state (SetEntityState): 更新 box 位置+速度
  /model_states 话题订阅: 获取 box 位置（避免服务调用死锁）
"""
import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger
from geometry_msgs.msg import Twist
from gazebo_msgs.srv import SetEntityState
from gazebo_msgs.msg import EntityState, ModelStates
from tf2_ros import TransformException, Buffer, TransformListener
import math


# 物料块参数
BOX_SIZE = 0.06
BOX_HALF = BOX_SIZE / 2  # 0.03

# 吸盘 tip 到箱子中心的 z 偏移
# tip 在箱子顶部齐平，箱子中心在顶部下方 BOX_HALF
TIP_TO_BOX_CENTER_Z = BOX_HALF  # 0.03

# 吸附判断阈值（3D 接触条件）
ATTACH_XY_THRESHOLD = 0.025  # xy 距离 25mm
ATTACH_Z_THRESHOLD = 0.015   # z 误差 15mm

# 跟随更新频率（Hz）- 越高越稳定，但占用更多 CPU
FOLLOW_RATE_HZ = 50


class SuctionController(Node):
    def __init__(self):
        super().__init__('suction_controller')

        self.suction_active = False
        self.attached_model = None

        # TF buffer for getting suction tip position
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Gazebo SetEntityState client (用于更新 box 位置)
        self.set_state_client = self.create_client(
            SetEntityState, '/set_entity_state')

        # 订阅 Gazebo model_states 话题获取 box 位置（避免服务调用死锁）
        self._box_positions = {}  # {model_name: (x, y, z)}
        self._model_states_sub = self.create_subscription(
            ModelStates, '/model_states', self._model_states_callback, 1)

        # 服务端
        self.attach_srv = self.create_service(
            Trigger, '/suction/attach', self.attach_callback)
        self.detach_srv = self.create_service(
            Trigger, '/suction/detach', self.detach_callback)

        # 吸盘跟随定时器（attach 后启动，detach 后停止）
        self.follow_timer = None

        # 等待服务可用
        self.get_logger().info('Suction controller initialized, waiting for Gazebo services...')
        self.set_state_client.wait_for_service(timeout_sec=10.0)
        self.get_logger().info('Gazebo services ready!')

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

    def attach_callback(self, request, response):
        """处理 /suction/attach 服务请求

        1. 查找最近的 box（3D 接触条件）
        2. 绑定成功后启动高频跟随定时器（等效重力=0）
        """
        if self.suction_active:
            response.success = False
            response.message = f'already attached to {self.attached_model}'
            return response

        tip_pos = self.get_tip_position()
        if tip_pos is None:
            response.success = False
            response.message = 'cannot get suction_tip_link TF'
            return response

        tip_x, tip_y, tip_z = tip_pos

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
            # tip_z 应该在 box 顶部附近
            # box_top = bz + BOX_HALF（bz 是 box 中心 z）
            z_error = tip_z - (bz + BOX_HALF)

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
            return response

        # 绑定成功
        self.attached_model = best_model
        self.suction_active = True

        # 立即执行一次位置同步，确保 box 瞬间跳到 tip 下方
        self._force_box_to_tip()

        # 启动高频跟随定时器（等效重力=0）
        # 50Hz 更新：每帧强制 box 位置 = tip 下方，twist=0
        # 物理引擎的重力加速度在每帧被覆盖，box 不会下落或振荡
        period = 1.0 / FOLLOW_RATE_HZ
        self.follow_timer = self.create_timer(period, self._follow_tip)

        self.get_logger().info(
            f'Suction ON - attached to {best_model} '
            f'(xy_dist={best_xy_dist:.4f}m, z_error={best_z_error:.4f}m) '
            f'gravity=0 (following at {FOLLOW_RATE_HZ}Hz)')

        response.success = True
        response.message = (
            f'attached_model={best_model}; '
            f'xy_dist={best_xy_dist:.4f}; z_error={best_z_error:.4f}')
        return response

    def detach_callback(self, request, response):
        """处理 /suction/detach 服务请求

        停止跟随更新 → box 恢复受重力影响 → 自然落到地面
        """
        if not self.suction_active:
            response.success = True
            response.message = 'not attached, nothing to detach'
            return response

        model_name = self.attached_model

        # 停止跟随定时器 → box 恢复重力
        if self.follow_timer is not None:
            self.destroy_timer(self.follow_timer)
            self.follow_timer = None

        self.suction_active = False
        self.attached_model = None

        self.get_logger().info(
            f'Suction OFF - released {model_name}, gravity restored')

        response.success = True
        response.message = f'detached {model_name}, gravity restored'
        return response

    def _force_box_to_tip(self):
        """立即将 box 强制移动到吸盘 tip 正下方（单次同步调用）"""
        if not self.suction_active or self.attached_model is None:
            return

        tip_pos = self.get_tip_position()
        if tip_pos is None:
            return

        tip_x, tip_y, tip_z = tip_pos

        new_state = EntityState()
        new_state.name = self.attached_model
        new_state.pose.position.x = tip_x
        new_state.pose.position.y = tip_y
        new_state.pose.position.z = tip_z - TIP_TO_BOX_CENTER_Z
        new_state.pose.orientation.w = 1.0
        new_state.reference_frame = 'world'
        # twist=0: 抵消重力加速度，防止 box 振荡
        new_state.twist = Twist()

        req = SetEntityState.Request()
        req.state = new_state
        future = self.set_state_client.call_async(req)
        # 同步等待确保立即生效
        rclpy.spin_until_future_complete(self, future, timeout_sec=1.0)

    def _follow_tip(self):
        """高频跟随定时器回调：强制 box 位置跟随吸盘 tip

        每帧设置 box 位置 = tip 下方 + twist=0
        物理引擎的重力在下一帧被覆盖 → 等效于重力=0
        """
        if not self.suction_active or self.attached_model is None:
            return

        tip_pos = self.get_tip_position()
        if tip_pos is None:
            return

        tip_x, tip_y, tip_z = tip_pos

        new_state = EntityState()
        new_state.name = self.attached_model
        new_state.pose.position.x = tip_x
        new_state.pose.position.y = tip_y
        new_state.pose.position.z = tip_z - TIP_TO_BOX_CENTER_Z
        new_state.pose.orientation.w = 1.0
        new_state.reference_frame = 'world'
        # twist=0: 每帧清零速度，抵消重力加速度
        new_state.twist = Twist()

        req = SetEntityState.Request()
        req.state = new_state
        # fire-and-forget：50Hz 更新足够稳定，不需要等待结果
        self.set_state_client.call_async(req)


def main(args=None):
    rclpy.init(args=args)
    node = SuctionController()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
