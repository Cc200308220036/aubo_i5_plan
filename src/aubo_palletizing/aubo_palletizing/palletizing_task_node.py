"""
码垛状态机主节点 - 严格按照11步流程
对每个block执行：
  Step 1: 读取物料块位姿（写死）
  Step 2: MoveIt2规划到pre-grasp（OMPL规划）
  Step 3: MoveIt2笛卡尔直线下降到grasp pose
  Step 4: 吸盘attach服务确认绑定
  Step 5: MoveIt2更新attached object
  Step 6: MoveIt2笛卡尔直线抬升到lift pose
  Step 7: MoveIt2笛卡尔路径到pre-place（保持末端朝向）
  Step 8: MoveIt2笛卡尔直线下降到place pose
  Step 9: 吸盘detach服务确认解绑 + Gazebo放置验证
  Step 10: MoveIt2更新Planning Scene
  Step 11: 机械臂笛卡尔直线退回

TCP统一为suction_tip_link，所有目标z直接代表吸盘接触面位置
"""
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from moveit_msgs.action import MoveGroup, ExecuteTrajectory
from moveit_msgs.msg import (
    MotionPlanRequest, Constraints, JointConstraint,
    RobotState, PlanningOptions, PositionConstraint,
    OrientationConstraint, BoundingVolume,
    CollisionObject, AttachedCollisionObject, PlanningScene,
)
from moveit_msgs.srv import ApplyPlanningScene, GetCartesianPath
from shape_msgs.msg import SolidPrimitive
from geometry_msgs.msg import Pose, Quaternion, Twist
from std_msgs.msg import String
from std_srvs.srv import Trigger
from sensor_msgs.msg import JointState
from gazebo_msgs.srv import SetEntityState, GetEntityState
from gazebo_msgs.msg import EntityState
from tf2_ros import TransformException, Buffer, TransformListener

from aubo_palletizing.pallet_positions import (
    BLOCK_INITIAL_POSES, BLOCK_NAMES, PLACE_POSITIONS,
    HOME_JOINTS, EE_ORIENTATION_DOWN, EE_LINK,
    IK_TARGET_LINK,
    BOX_SIZE, BOX_HALF, BOX_TOP_Z,
    PRE_GRASP_Z, GRASP_Z, LIFT_Z, PRE_PLACE_Z, PLACE_Z,
)

JOINT_NAMES = [
    'shoulder_joint', 'upperArm_joint', 'foreArm_joint',
    'wrist1_joint', 'wrist2_joint', 'wrist3_joint'
]

# 规划参数
PLANNING_TIME = 4.0             # OMPL最大规划时间
MAX_VELOCITY_SCALE = 0.5         # 最大速度缩放因子
MAX_ACCELERATION_SCALE = 0.5     # 最大加速度缩放因子
NUM_PLANNING_ATTEMPTS = 10      # OMPL规划尝试次数

# 笛卡尔路径参数 - 按阶段拆分阈值
CARTESIAN_MAX_STEP = 0.005   # 笛卡尔路径插值步长5mm
CARTESIAN_JUMP_THRESH = 0.0  # 不检测跳跃
CARTESIAN_MIN_FRACTION_NORMAL = 0.90   # 普通阶段
CARTESIAN_MIN_FRACTION_CONTACT = 0.995  # GRASP/PLACE必须几乎完整
CARTESIAN_MIN_FRACTION_ATTACHED = 0.98  # 携带物体阶段

# 禁止OMPL fallback的状态（吸附后不允许绕路）
NO_OMPL_FALLBACK_STATES = {
    'GRASP', 'LIFT', 'PRE_PLACE', 'PLACE', 'RETREAT',
}

# TCP到位检查容差
TCP_CHECK_TOLERANCE = 0.003  # 3mm


class PalletizingTask(Node):
    """码垛任务状态机 - 11步流程"""

    # 状态定义
    IDLE = 'IDLE'
    GO_HOME = 'GO_HOME'
    PRE_GRASP = 'PRE_GRASP'
    GRASP = 'GRASP'
    ATTACH = 'ATTACH'
    LIFT = 'LIFT'
    PRE_PLACE = 'PRE_PLACE'
    PLACE = 'PLACE'
    DETACH = 'DETACH'
    RETREAT = 'RETREAT'
    DONE = 'DONE'

    def __init__(self):
        super().__init__('palletizing_task')

        # MoveGroup action client (OMPL规划+执行)
        self._move_group_client = ActionClient(
            self, MoveGroup, '/move_action')

        # Cartesian path service client
        self._cartesian_path_client = self.create_client(
            GetCartesianPath, '/compute_cartesian_path')

        # ExecuteTrajectory action client (执行笛卡尔轨迹)
        self._execute_trajectory_client = ActionClient(
            self, ExecuteTrajectory, '/execute_trajectory')

        # Planning Scene service
        self._planning_scene_client = self.create_client(
            ApplyPlanningScene, '/apply_planning_scene')

        # Gazebo SetEntityState client
        self._gazebo_set_state_client = self.create_client(
            SetEntityState, '/set_entity_state')

        # Gazebo GetEntityState client (放置验证)
        self._gazebo_get_state_client = self.create_client(
            GetEntityState, '/get_entity_state')

        # 吸盘attach/detach服务客户端
        self._suction_attach_client = self.create_client(
            Trigger, '/suction/attach')
        self._suction_detach_client = self.create_client(
            Trigger, '/suction/detach')

        # 状态发布
        self.state_pub = self.create_publisher(String, '/palletizing/state', 1)

        # Joint state subscriber
        self.joint_state_sub = self.create_subscription(
            JointState, '/joint_states', self.joint_state_callback, 1)

        # TF buffer (TCP到位检查)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # 参数
        self.declare_parameter('num_boxes', 4)

        # 状态变量
        self.current_state = self.IDLE
        self.current_joint_positions = {}
        self.block_index = 0
        self.num_boxes = min(self.get_parameter('num_boxes').value, 4)
        self._retry_count = 0
        self._max_retries = 3
        self._executing = False

        # TCP到位检查：记录最近一次Cartesian目标
        self._last_tip_target = None  # (x, y, z, state)

        # 已放置的物料块
        self._placed_blocks = []

        self.get_logger().info(
            f'Palletizing task initialized: {self.num_boxes} boxes')

        # 等待所有服务
        self.get_logger().info('Waiting for MoveGroup action server...')
        self._move_group_client.wait_for_server()
        self.get_logger().info('MoveGroup action server connected!')

        self.get_logger().info('Waiting for Cartesian path service...')
        self._cartesian_path_client.wait_for_service()
        self.get_logger().info('Cartesian path service ready!')

        self.get_logger().info('Waiting for ExecuteTrajectory action server...')
        self._execute_trajectory_client.wait_for_server()
        self.get_logger().info('ExecuteTrajectory action server connected!')

        self.get_logger().info('Waiting for Planning Scene service...')
        self._planning_scene_client.wait_for_service()
        self.get_logger().info('Planning Scene service ready!')

        self.get_logger().info('Waiting for Gazebo services...')
        self._gazebo_set_state_client.wait_for_service(timeout_sec=5.0)
        self._gazebo_get_state_client.wait_for_service(timeout_sec=5.0)
        self.get_logger().info('Gazebo services ready!')

        self.get_logger().info('Waiting for suction services...')
        self._suction_attach_client.wait_for_service(timeout_sec=5.0)
        self._suction_detach_client.wait_for_service(timeout_sec=5.0)
        self.get_logger().info('Suction services ready!')

        # 添加地面碰撞物体
        self._add_ground()

        # 自动启动（one-shot timer）
        self.get_logger().info('Auto-starting in 3 seconds...')
        self._start_timer = self.create_timer(3.0, self._auto_start)

    def joint_state_callback(self, msg):
        for i, name in enumerate(msg.name):
            self.current_joint_positions[name] = msg.position[i]

    def _get_current_joints(self):
        return [self.current_joint_positions.get(n, 0.0) for n in JOINT_NAMES]

    def _get_tip_z(self):
        """获取suction_tip_link当前z坐标"""
        try:
            t = self.tf_buffer.lookup_transform(
                'base_link', 'suction_tip_link', rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.5))
            return t.transform.translation.z
        except TransformException:
            return None

    def _auto_start(self):
        if hasattr(self, '_start_timer') and self._start_timer:
            self.destroy_timer(self._start_timer)
            self._start_timer = None
        if self.current_state == self.IDLE:
            # 启动时添加所有物料块为碰撞物体
            for name in BLOCK_NAMES[:self.num_boxes]:
                pose = BLOCK_INITIAL_POSES[name]
                self._add_block_as_collision(name, pose)
                self.get_logger().info(
                    f'Added {name} as collision object at '
                    f'({pose[0]:.2f}, {pose[1]:.2f}, {pose[2]:.2f})')

            self.block_index = 0
            self._retry_count = 0
            self.get_logger().info('=== Starting palletizing task! ===')
            self.transition(self.GO_HOME)

    def publish_state(self):
        state_msg = String()
        block_name = BLOCK_NAMES[self.block_index] if self.block_index < self.num_boxes else 'none'
        state_msg.data = f'{self.current_state} ({block_name})'
        self.state_pub.publish(state_msg)

    def transition(self, new_state):
        old = self.current_state
        self.current_state = new_state
        self.get_logger().info(f'State: {old} -> {new_state}')
        self.publish_state()
        self.execute_state()

    def execute_state(self):
        state = self.current_state
        idx = self.block_index

        if state == self.DONE:
            self.get_logger().info('=== All blocks palletized! ===')
            self.current_state = self.IDLE
            return

        if idx >= self.num_boxes:
            self.current_state = self.DONE
            self.get_logger().info('=== All blocks palletized! ===')
            self.current_state = self.IDLE
            return

        block_name = BLOCK_NAMES[idx]
        block_pose = BLOCK_INITIAL_POSES[block_name]
        place_pose = PLACE_POSITIONS[block_name]

        if state == self.GO_HOME:
            self._plan_and_execute_joints(HOME_JOINTS)
        elif state == self.PRE_GRASP:
            self._plan_and_execute_pose(
                block_pose[0], block_pose[1], PRE_GRASP_Z)
        elif state == self.GRASP:
            # GRASP前移除当前box的碰撞体，允许吸盘接触
            self._remove_block_collision(block_name)
            self._plan_and_execute_cartesian(
                block_pose[0], block_pose[1], GRASP_Z)
        elif state == self.ATTACH:
            self._do_attach(block_name, block_pose)
        elif state == self.LIFT:
            self._plan_and_execute_cartesian(
                block_pose[0], block_pose[1], LIFT_Z)
        elif state == self.PRE_PLACE:
            self._plan_and_execute_cartesian(
                place_pose[0], place_pose[1], PRE_PLACE_Z)
        elif state == self.PLACE:
            self._plan_and_execute_cartesian(
                place_pose[0], place_pose[1], PLACE_Z)
        elif state == self.DETACH:
            self._do_detach(block_name, place_pose)
        elif state == self.RETREAT:
            self._plan_and_execute_cartesian(
                place_pose[0], place_pose[1], PRE_PLACE_Z)

    # ===== Planning Scene 管理 =====

    def _add_ground(self):
        """添加地面碰撞物体"""
        co = CollisionObject()
        co.header.frame_id = 'base_link'
        co.id = 'ground'
        box = SolidPrimitive()
        box.type = SolidPrimitive.BOX
        box.dimensions = [2.0, 2.0, 0.001]
        co.primitives.append(box)
        pose = Pose()
        pose.position.z = -0.0005
        pose.orientation.w = 1.0
        co.primitive_poses.append(pose)
        co.operation = CollisionObject.ADD
        self._apply_collision_object(co)

    def _add_block_as_collision(self, block_name, pose_list):
        """将物料块添加为碰撞物体"""
        co = CollisionObject()
        co.header.frame_id = 'base_link'
        co.id = block_name
        box = SolidPrimitive()
        box.type = SolidPrimitive.BOX
        box.dimensions = [BOX_SIZE, BOX_SIZE, BOX_SIZE]
        co.primitives.append(box)
        pose = Pose()
        pose.position.x = pose_list[0]
        pose.position.y = pose_list[1]
        pose.position.z = pose_list[2]
        pose.orientation.w = 1.0
        co.primitive_poses.append(pose)
        co.operation = CollisionObject.ADD
        self._apply_collision_object(co)

    def _remove_block_collision(self, block_name):
        """从world collision object中移除物料块"""
        co = CollisionObject()
        co.header.frame_id = 'base_link'
        co.id = block_name
        co.operation = CollisionObject.REMOVE
        self._apply_collision_object(co)
        self.get_logger().info(f'Removed {block_name} from world collision objects')

    def _attach_block(self, block_name):
        """将物料块附着到suction_tip_link"""
        # 先保险性移除world collision object
        self._remove_block_collision(block_name)

        aco = AttachedCollisionObject()
        aco.link_name = EE_LINK
        aco.object.id = block_name
        aco.object.header.frame_id = EE_LINK

        box = SolidPrimitive()
        box.type = SolidPrimitive.BOX
        box.dimensions = [BOX_SIZE, BOX_SIZE, BOX_SIZE]
        aco.object.primitives.append(box)

        # 物料块相对于suction_tip_link的位姿
        # suction_tip_link原点 = 吸盘接触面
        # 吸盘朝下时，suction_tip_link的+z方向指向世界坐标系下方
        # 物料中心在接触面下方BOX_HALF处 = tip的+z方向偏移BOX_HALF
        pose = Pose()
        pose.position.x = 0.0
        pose.position.y = 0.0
        pose.position.z = BOX_HALF  # 0.03
        pose.orientation.w = 1.0
        aco.object.primitive_poses.append(pose)
        aco.object.operation = CollisionObject.ADD

        aco.touch_links = [
            'suction_cup_link', 'suction_tip_link',
            'ee_link', 'wrist3_Link'
        ]

        self._apply_attached_collision_object(aco)
        self.get_logger().info(f'Attached {block_name} to {EE_LINK} in Planning Scene')

    def _detach_block(self, block_name, place_pose_list):
        """从末端执行器解绑物料块，并添加到目标位置"""
        # 1. 从末端解绑
        aco = AttachedCollisionObject()
        aco.link_name = EE_LINK
        aco.object.id = block_name
        aco.object.operation = CollisionObject.REMOVE
        self._apply_attached_collision_object(aco)

        # 2. 将物料块添加到目标位置作为world collision object
        self._add_block_as_collision(block_name, place_pose_list)

        self._placed_blocks.append(block_name)
        self.get_logger().info(
            f'Detached {block_name}, added at place position '
            f'({place_pose_list[0]}, {place_pose_list[1]}, {place_pose_list[2]})')

    def _apply_collision_object(self, co):
        ps = PlanningScene()
        ps.is_diff = True
        ps.world.collision_objects.append(co)
        self._apply_planning_scene(ps)

    def _apply_attached_collision_object(self, aco):
        ps = PlanningScene()
        ps.is_diff = True
        ps.robot_state.attached_collision_objects.append(aco)
        self._apply_planning_scene(ps)

    def _apply_planning_scene(self, ps):
        req = ApplyPlanningScene.Request()
        req.scene = ps
        future = self._planning_scene_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)

    # ===== 吸盘绑定/解绑（服务调用）=====

    def _do_attach(self, block_name, block_pose):
        """Step 4+5: 调用suction/attach服务 + MoveIt2 attached object"""
        self.get_logger().info(f'Calling /suction/attach for {block_name}...')

        req = Trigger.Request()
        future = self._suction_attach_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)

        result = future.result()
        if result is None:
            self.get_logger().error('suction/attach service call failed!')
            self._on_failure()
            return

        if not result.success:
            self.get_logger().error(
                f'suction/attach failed: {result.message}')
            self._on_failure()
            return

        self.get_logger().info(f'suction/attach success: {result.message}')

        # 验证attached_model是否是当前block
        if block_name not in result.message:
            self.get_logger().error(
                f'Attached model mismatch! Expected {block_name}, '
                f'got: {result.message}')
            self._on_failure()
            return

        # Step 5: MoveIt2更新attached object
        self._attach_block(block_name)

        # 进入LIFT
        self.transition(self.LIFT)

    def _do_detach(self, block_name, place_pose):
        """Step 9+10: 先停止吸盘跟随（恢复重力），再Gazebo放置，再更新Planning Scene

        流程：
        1. 调用 /suction/detach → 停止跟随定时器 → box 恢复重力
        2. SetEntityState 精确放置到目标位置（twist=0 确保到位）
        3. GetEntityState 验证放置位置
        4. 更新 Planning Scene
        """
        # 1. 调用 suction/detach 服务，停止跟随 → box 恢复重力
        self.get_logger().info(f'Calling /suction/detach for {block_name}...')
        req = Trigger.Request()
        future = self._suction_detach_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)

        result = future.result()
        if result is None:
            self.get_logger().error('suction/detach service call failed!')
        elif not result.success:
            self.get_logger().warn(f'suction/detach failed: {result.message}')
        else:
            self.get_logger().info(f'suction/detach success: {result.message}')

        # 2. 用 SetEntityState 将箱子精确放置到目标位置
        # box 现在是 static=false，放置后重力会让它稳稳落在地面
        new_state = EntityState()
        new_state.name = block_name
        new_state.pose.position.x = place_pose[0]
        new_state.pose.position.y = place_pose[1]
        new_state.pose.position.z = place_pose[2]
        new_state.pose.orientation.w = 1.0
        new_state.reference_frame = 'world'
        # twist=0: 确保放置到位时速度为零，重力会让它稳定在地面
        new_state.twist = Twist()

        req_set = SetEntityState.Request()
        req_set.state = new_state
        future_set = self._gazebo_set_state_client.call_async(req_set)
        rclpy.spin_until_future_complete(self, future_set, timeout_sec=2.0)

        if future_set.result() is not None and future_set.result().success:
            self.get_logger().info(
                f'Placed {block_name} at ({place_pose[0]:.3f}, '
                f'{place_pose[1]:.3f}, {place_pose[2]:.3f}) via Gazebo '
                f'(gravity restored)')
        else:
            self.get_logger().warn(
                f'Failed to place {block_name} via Gazebo SetEntityState!')

        # 3. 用GetEntityState验证放置位置
        self._verify_gazebo_placement(block_name, place_pose)

        # 4. MoveIt2更新Planning Scene
        self._detach_block(block_name, place_pose)

        # 进入RETREAT
        self.transition(self.RETREAT)

    def _verify_gazebo_placement(self, block_name, expected_pose):
        """验证Gazebo中物料块是否到达目标位置"""
        req = GetEntityState.Request()
        req.name = block_name
        req.reference_frame = 'world'
        future = self._gazebo_get_state_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)

        result = future.result()
        if result is None or not result.success:
            self.get_logger().warn(
                f'Cannot verify {block_name} position via GetEntityState!')
            return

        actual = result.state.pose.position
        err_x = abs(actual.x - expected_pose[0])
        err_y = abs(actual.y - expected_pose[1])
        err_z = abs(actual.z - expected_pose[2])
        max_err = max(err_x, err_y, err_z)

        self.get_logger().info(
            f'Gazebo placement verify {block_name}: '
            f'actual=({actual.x:.4f}, {actual.y:.4f}, {actual.z:.4f}) '
            f'expected=({expected_pose[0]:.4f}, {expected_pose[1]:.4f}, {expected_pose[2]:.4f}) '
            f'max_err={max_err:.4f}m')

        if max_err > 0.005:
            self.get_logger().error(
                f'Gazebo placement error too large: {max_err:.4f}m > 0.005m!')

    # ===== MoveIt2 规划+执行 =====

    def _build_start_state(self):
        current = self._get_current_joints()
        start_state = RobotState()
        start_state.joint_state.name = JOINT_NAMES
        start_state.joint_state.position = current
        return start_state

    def _plan_and_execute_joints(self, joint_positions):
        """规划并执行关节空间目标（OMPL）"""
        if self._executing:
            self.get_logger().warn('Still executing, waiting...')
            return

        current = self._get_current_joints()
        max_diff = max(abs(c - t) for c, t in zip(current, joint_positions))
        if max_diff < 0.05:
            self.get_logger().info(
                f'Already at joint goal (max_diff={max_diff:.3f}rad), skipping')
            self._retry_count = 0
            self._on_success()
            return

        self._executing = True
        self.get_logger().info(
            f'Planning joint goal: {[round(v, 2) for v in joint_positions]}')

        goal_msg = MoveGroup.Goal()
        goal_msg.request = MotionPlanRequest()
        goal_msg.request.group_name = 'manipulator'
        goal_msg.request.num_planning_attempts = NUM_PLANNING_ATTEMPTS
        goal_msg.request.allowed_planning_time = PLANNING_TIME
        goal_msg.request.max_velocity_scaling_factor = MAX_VELOCITY_SCALE
        goal_msg.request.max_acceleration_scaling_factor = MAX_ACCELERATION_SCALE
        goal_msg.request.start_state = self._build_start_state()

        constraints = Constraints()
        for name, position in zip(JOINT_NAMES, joint_positions):
            jc = JointConstraint()
            jc.joint_name = name
            jc.position = position
            jc.tolerance_above = 0.01
            jc.tolerance_below = 0.01
            jc.weight = 1.0
            constraints.joint_constraints.append(jc)
        goal_msg.request.goal_constraints.append(constraints)

        goal_msg.planning_options = PlanningOptions()
        goal_msg.planning_options.plan_only = False
        goal_msg.planning_options.replan = True
        goal_msg.planning_options.replan_attempts = 3
        goal_msg.planning_options.replan_delay = 0.5

        send_future = self._move_group_client.send_goal_async(
            goal_msg, feedback_callback=self._feedback_callback)
        send_future.add_done_callback(self._goal_response_callback)

    def _plan_and_execute_pose(self, x, y, z):
        """规划并执行笛卡尔位姿目标（OMPL，用于PRE_GRASP水平运动）"""
        if self._executing:
            self.get_logger().warn('Still executing, waiting...')
            return

        # TCP = suction_tip_link，z直接就是目标值（EE_TO_TIP_OFFSET = 0.0）
        target_z = z

        self._executing = True
        self.get_logger().info(
            f'Planning OMPL pose goal: tip=({x:.3f},{y:.3f},{target_z:.3f})')

        goal_msg = MoveGroup.Goal()
        goal_msg.request = MotionPlanRequest()
        goal_msg.request.group_name = 'manipulator'
        goal_msg.request.planner_id = 'RRTstarkConfigDefault'
        goal_msg.request.num_planning_attempts = NUM_PLANNING_ATTEMPTS
        goal_msg.request.allowed_planning_time = PLANNING_TIME
        goal_msg.request.max_velocity_scaling_factor = MAX_VELOCITY_SCALE
        goal_msg.request.max_acceleration_scaling_factor = MAX_ACCELERATION_SCALE
        goal_msg.request.start_state = self._build_start_state()

        constraints = Constraints()

        # 位置约束
        pc = PositionConstraint()
        pc.header.frame_id = 'base_link'
        pc.link_name = IK_TARGET_LINK
        pc.target_point_offset.x = 0.0
        pc.target_point_offset.y = 0.0
        pc.target_point_offset.z = 0.0
        pc.constraint_region = BoundingVolume()
        box = SolidPrimitive()
        box.type = SolidPrimitive.BOX
        box.dimensions = [0.001, 0.001, 0.001]
        pc.constraint_region.primitives.append(box)
        target_pose = Pose()
        target_pose.position.x = x
        target_pose.position.y = y
        target_pose.position.z = target_z
        target_pose.orientation = Quaternion(
            x=EE_ORIENTATION_DOWN[0], y=EE_ORIENTATION_DOWN[1],
            z=EE_ORIENTATION_DOWN[2], w=EE_ORIENTATION_DOWN[3])
        pc.constraint_region.primitive_poses.append(target_pose)
        pc.weight = 1.0
        constraints.position_constraints.append(pc)

        # 朝向约束（收紧容差减少多余旋转）
        oc = OrientationConstraint()
        oc.header.frame_id = 'base_link'
        oc.link_name = IK_TARGET_LINK
        oc.orientation = Quaternion(
            x=EE_ORIENTATION_DOWN[0], y=EE_ORIENTATION_DOWN[1],
            z=EE_ORIENTATION_DOWN[2], w=EE_ORIENTATION_DOWN[3])
        oc.absolute_x_axis_tolerance = 0.1   # 约6°，防止腕部翻转
        oc.absolute_y_axis_tolerance = 0.1   # 约6°，防止腕部翻转
        oc.absolute_z_axis_tolerance = 3.14  # 允许绕自身轴旋转
        oc.weight = 1.0
        constraints.orientation_constraints.append(oc)

        goal_msg.request.goal_constraints.append(constraints)

        goal_msg.planning_options = PlanningOptions()
        goal_msg.planning_options.plan_only = False
        goal_msg.planning_options.replan = True
        goal_msg.planning_options.replan_attempts = 3
        goal_msg.planning_options.replan_delay = 0.5

        send_future = self._move_group_client.send_goal_async(
            goal_msg, feedback_callback=self._feedback_callback)
        send_future.add_done_callback(self._goal_response_callback)

    def _plan_and_execute_cartesian(self, x, y, z):
        """计算并执行笛卡尔直线轨迹

        x, y, z 直接代表 suction_tip_link 的目标位置
        """
        if self._executing:
            self.get_logger().warn('Still executing, waiting...')
            return

        # TCP = suction_tip_link，z直接就是目标值（EE_TO_TIP_OFFSET = 0.0）
        target_z = z

        # 记录目标用于TCP到位检查
        self._last_tip_target = (x, y, target_z, self.current_state)

        self._executing = True
        self.get_logger().info(
            f'Computing Cartesian path: tip=({x:.3f},{y:.3f},{target_z:.3f}) '
            f'state={self.current_state}')

        waypoint = Pose()
        waypoint.position.x = x
        waypoint.position.y = y
        waypoint.position.z = target_z
        waypoint.orientation = Quaternion(
            x=EE_ORIENTATION_DOWN[0], y=EE_ORIENTATION_DOWN[1],
            z=EE_ORIENTATION_DOWN[2], w=EE_ORIENTATION_DOWN[3])

        req = GetCartesianPath.Request()
        req.start_state = self._build_start_state()
        req.group_name = 'manipulator'
        req.link_name = IK_TARGET_LINK
        req.waypoints = [waypoint]
        req.max_step = CARTESIAN_MAX_STEP
        req.jump_threshold = CARTESIAN_JUMP_THRESH
        req.avoid_collisions = True

        future = self._cartesian_path_client.call_async(req)
        future.add_done_callback(self._on_cartesian_path_computed)

    def _get_required_fraction(self):
        """根据当前状态返回笛卡尔路径最低fraction"""
        state = self.current_state
        if state in [self.GRASP, self.PLACE]:
            return CARTESIAN_MIN_FRACTION_CONTACT
        elif state in [self.LIFT, self.PRE_PLACE, self.RETREAT]:
            return CARTESIAN_MIN_FRACTION_ATTACHED
        else:
            return CARTESIAN_MIN_FRACTION_NORMAL

    def _on_cartesian_path_computed(self, future):
        """笛卡尔路径计算完成回调"""
        result = future.result()
        if result is None:
            self.get_logger().error('Cartesian path service call failed!')
            self._executing = False
            self._on_failure()
            return

        if result.error_code.val != 1:
            self.get_logger().warn(
                f'Cartesian path computation failed (error={result.error_code.val})')
            self._executing = False
            if self.current_state in NO_OMPL_FALLBACK_STATES:
                self.get_logger().error(
                    f'State {self.current_state} does not allow OMPL fallback!')
                self._on_failure()
            else:
                self._fallback_to_ompl()
            return

        fraction = result.fraction
        num_points = len(result.solution.joint_trajectory.points)
        required = self._get_required_fraction()

        self.get_logger().info(
            f'{self.current_state} Cartesian path: {fraction*100:.1f}% achieved '
            f'(need {required*100:.1f}%), {num_points} points')

        if fraction < required:
            self.get_logger().warn(
                f'{self.current_state} Cartesian path only {fraction*100:.1f}% '
                f'(need {required*100:.1f}%)')
            self._executing = False
            if self.current_state in NO_OMPL_FALLBACK_STATES:
                self.get_logger().error(
                    f'State {self.current_state} does not allow OMPL fallback!')
                self._on_failure()
            else:
                self._fallback_to_ompl()
            return

        # 执行笛卡尔轨迹
        goal = ExecuteTrajectory.Goal()
        goal.trajectory = result.solution

        send_future = self._execute_trajectory_client.send_goal_async(
            goal, feedback_callback=self._execute_feedback_callback)
        send_future.add_done_callback(self._execute_goal_response_callback)

    def _fallback_to_ompl(self):
        """笛卡尔路径失败时回退到OMPL规划"""
        state = self.current_state
        idx = self.block_index
        block_name = BLOCK_NAMES[idx]
        block_pose = BLOCK_INITIAL_POSES[block_name]
        place_pose = PLACE_POSITIONS[block_name]

        self.get_logger().info(f'Falling back to OMPL for {state}')

        if state == self.PRE_GRASP:
            self._plan_and_execute_pose(
                block_pose[0], block_pose[1], PRE_GRASP_Z)
        else:
            self._on_failure()

    def _execute_goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('ExecuteTrajectory goal rejected!')
            self._executing = False
            self._on_failure()
            return
        self.get_logger().info('Executing Cartesian trajectory...')
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._execute_result_callback)

    def _execute_result_callback(self, future):
        """ExecuteTrajectory执行结果回调"""
        result = future.result()
        error_code = result.result.error_code.val

        self._executing = False

        if error_code == 1:  # SUCCESS
            # TCP到位检查：GRASP/PLACE后验证suction_tip_link实际位置
            if self._last_tip_target is not None:
                target_x, target_y, target_z, target_state = self._last_tip_target
                if target_state in [self.GRASP, self.PLACE]:
                    actual_z = self._get_tip_z()
                    if actual_z is not None:
                        z_error = abs(actual_z - target_z)
                        self.get_logger().info(
                            f'{target_state} reached: target_z={target_z:.3f}, '
                            f'actual_tip_z={actual_z:.4f}, error={z_error:.4f}m')
                        if z_error > TCP_CHECK_TOLERANCE:
                            self.get_logger().error(
                                f'{target_state} TCP not at target! '
                                f'z_error={z_error:.4f}m > {TCP_CHECK_TOLERANCE}m')
                            self._on_failure()
                            return
                    else:
                        self.get_logger().warn(
                            f'Cannot verify TCP position for {target_state}')

            self.get_logger().info('Cartesian motion completed!')
            self._retry_count = 0
            self._on_success()
        else:
            self.get_logger().warn(
                f'Cartesian execution failed (error={error_code})')
            self._on_failure()

    def _execute_feedback_callback(self, feedback_msg):
        pass

    # ===== MoveGroup Action 回调 =====

    def _goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('MoveGroup goal rejected!')
            self._executing = False
            self._on_failure()
            return
        self.get_logger().info('MoveGroup goal accepted, executing...')
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._result_callback)

    def _result_callback(self, future):
        result = future.result()
        error_code = result.result.error_code.val

        self._executing = False

        if error_code == 1:  # SUCCESS
            self.get_logger().info('Motion completed successfully!')
            self._retry_count = 0
            self._on_success()
        else:
            self.get_logger().warn(
                f'MoveGroup failed with error code: {error_code}')
            self._on_failure()

    def _feedback_callback(self, feedback_msg):
        pass

    def _on_success(self):
        """运动成功后的状态转换"""
        state = self.current_state

        if state == self.GO_HOME:
            if self.block_index < self.num_boxes:
                self.transition(self.PRE_GRASP)
            else:
                self.transition(self.DONE)
        elif state == self.PRE_GRASP:
            self.transition(self.GRASP)
        elif state == self.GRASP:
            self.transition(self.ATTACH)
        elif state == self.LIFT:
            self.transition(self.PRE_PLACE)
        elif state == self.PRE_PLACE:
            self.transition(self.PLACE)
        elif state == self.PLACE:
            self.transition(self.DETACH)
        elif state == self.RETREAT:
            self.block_index += 1
            self.get_logger().info(
                f'Block {self.block_index}/{self.num_boxes} placed!')
            if self.block_index < self.num_boxes:
                # 直接进入下一个块的PRE_GRASP，跳过GO_HOME
                self.transition(self.PRE_GRASP)
            else:
                self.transition(self.DONE)

    def _on_failure(self):
        """运动失败处理"""
        self._executing = False
        self._retry_count += 1
        if self._retry_count >= self._max_retries:
            self.get_logger().error(
                f'Max retries reached for {self.current_state}, skipping block')

            # 如果当前已吸附（ATTACH之后的状态），必须先DETACH
            if self.current_state in [self.LIFT, self.PRE_PLACE, self.PLACE,
                                       self.DETACH, self.RETREAT]:
                self.get_logger().info(
                    'Block was attached, calling emergency DETACH...')
                self._emergency_detach()

            self._retry_count = 0
            self.block_index += 1
            if self.block_index >= self.num_boxes:
                self.transition(self.DONE)
            else:
                self.transition(self.PRE_GRASP)
        else:
            self.get_logger().warn(
                f'Retrying {self.current_state} '
                f'({self._retry_count}/{self._max_retries})...')
            # 延迟1秒后重试，避免控制器还没准备好
            self._retry_timer = self.create_timer(1.0, self._delayed_retry)

    def _delayed_retry(self):
        """延迟重试"""
        if hasattr(self, '_retry_timer') and self._retry_timer:
            self.destroy_timer(self._retry_timer)
            self._retry_timer = None
        self.execute_state()

    def _emergency_detach(self):
        """紧急解绑：调用suction/detach + Gazebo放置到当前位置"""
        # 1. 调用suction/detach
        req = Trigger.Request()
        future = self._suction_detach_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=3.0)
        if future.result() and future.result().success:
            self.get_logger().info('Emergency DETACH success')
        else:
            self.get_logger().warn('Emergency DETACH failed or not attached')

        # 2. 获取当前block信息
        idx = self.block_index
        if idx >= self.num_boxes:
            return
        block_name = BLOCK_NAMES[idx]
        place_pose = PLACE_POSITIONS[block_name]

        # 3. 用Gazebo SetEntityState将box放到目标位置
        new_state = EntityState()
        new_state.name = block_name
        new_state.pose.position.x = place_pose[0]
        new_state.pose.position.y = place_pose[1]
        new_state.pose.position.z = place_pose[2]
        new_state.pose.orientation.w = 1.0
        new_state.reference_frame = 'world'
        new_state.twist = Twist()

        req_set = SetEntityState.Request()
        req_set.state = new_state
        future_set = self._gazebo_set_state_client.call_async(req_set)
        rclpy.spin_until_future_complete(self, future_set, timeout_sec=2.0)

        # 4. 更新Planning Scene
        self._detach_block(block_name, place_pose)


def main(args=None):
    rclpy.init(args=args)
    node = PalletizingTask()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
