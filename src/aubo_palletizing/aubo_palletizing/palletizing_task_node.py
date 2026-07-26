"""
码垛状态机主节点 - 严格按照11步流程
对每个block执行：
  Step 1: 读取物料块位姿（视觉 or 写死 fallback）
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

支持视觉模式：use_vision:=True 时从 /palletizing/detected_blocks 获取位姿
"""
import rclpy
import copy
import math
import time
from rclpy.node import Node
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from moveit_msgs.action import MoveGroup, ExecuteTrajectory
from moveit_msgs.msg import (
    MotionPlanRequest, Constraints, JointConstraint,
    RobotState, PlanningOptions, PositionConstraint,
    OrientationConstraint, BoundingVolume,
    CollisionObject, AttachedCollisionObject, PlanningScene,
)
from moveit_msgs.srv import ApplyPlanningScene, GetCartesianPath
from shape_msgs.msg import SolidPrimitive
from geometry_msgs.msg import Pose, Quaternion, Twist, PoseArray
from std_msgs.msg import String
from std_srvs.srv import Trigger
from sensor_msgs.msg import JointState
from gazebo_msgs.srv import SetEntityState, GetEntityState
from gazebo_msgs.msg import EntityState, ModelStates
from tf2_ros import TransformException, Buffer, TransformListener

from aubo_palletizing.pallet_positions import (
    BLOCK_INITIAL_POSES, BLOCK_NAMES, PLACE_POSITIONS,
    HOME_JOINTS, EE_ORIENTATION_DOWN, EE_LINK,
    IK_TARGET_LINK, EE_TO_TIP_OFFSET,
    BOX_HALF,
    PRE_GRASP_Z, GRASP_Z, LIFT_Z, PRE_PLACE_Z, PLACE_Z,
    # 阶段三 Step 5 多 SKU
    BLOCK_NAMES_VLM,
    PLACE_AREA, BLOCK_INITIAL_POSES_VLM, get_box_dimensions,
)
from aubo_palletizing.geometry_candidate_planner import (
    SingleLayerCandidatePlanner,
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

# PRE_GRASP 参数（RRTConnect 快速规划，不绕圈，适合工业码垛）
PRE_GRASP_PLANNER_ID = 'RRTConnectkConfigDefault'
PRE_GRASP_PLANNING_TIME = 5.0
PRE_GRASP_PLANNING_ATTEMPTS = 10

# 安全过渡高度（不要设得过高，过高导致IK更难）
SAFE_TRANSIT_Z = max(PRE_GRASP_Z, PRE_PLACE_Z, LIFT_Z) + 0.03  # 0.21
CARTESIAN_MIN_FRACTION_PRE_GRASP_TRANSIT = 0.95

# 笛卡尔路径参数
CARTESIAN_MAX_STEP = 0.005   # 笛卡尔路径插值步长5mm
CARTESIAN_JUMP_THRESH = 2.0  # 统一 jump_threshold
CARTESIAN_MIN_FRACTION_NORMAL = 0.90   # 普通阶段
CARTESIAN_MIN_FRACTION_CONTACT = 0.90  # GRASP/PLACE：90%即可，末端已足够接近
CARTESIAN_MIN_FRACTION_ATTACHED = 0.90  # 携带物体阶段（放宽，避免因微小偏差失败）
CARTESIAN_MIN_FRACTION_CLEAR_VIEW = 0.70  # 观察位：轨迹终点已在 PLACE_AREA 外即可

# 除首块 PRE_GRASP 主动使用 OMPL 外，所有 Cartesian 阶段都禁止回退
# OMPL。特别是后续 PRE_GRASP 失败时不得先回 HOME 再规划。
NO_OMPL_FALLBACK_STATES = {
    'PRE_GRASP',
    'GRASP',
    'LIFT',
    'PRE_PLACE',
    'PLACE',
    'RETREAT',
}

# TCP到位检查容差
TCP_CHECK_TOLERANCE = 0.006  # 6mm（94% Cartesian路径偏差约5mm，需留余量）
PLACEMENT_SETTLE_SEC = 0.6
PLACEMENT_DRIFT_WARN = 0.003
CLEAR_VIEW_X = 0.45
# y=-0.10 已在 PLACE_AREA 下边界 y=0.06 外 160mm，无遮挡且比 -0.20
# 更容易保持同一笛卡尔 IK 分支。
CLEAR_VIEW_Y = -0.10


class PalletizingTask(Node):
    """码垛任务状态机 - 11步流程"""

    # 状态定义
    IDLE = 'IDLE'
    GO_HOME = 'GO_HOME'
    ASK_VLM = 'ASK_VLM'  # 逐块闭环：请求 VLM 决定下一个 box
    CLEAR_PLACE_VIEW = 'CLEAR_PLACE_VIEW'
    WAIT_PLACE_CAPTURE = 'WAIT_PLACE_CAPTURE'
    PRE_GRASP = 'PRE_GRASP'
    GRASP = 'GRASP'
    ATTACH = 'ATTACH'
    LIFT = 'LIFT'
    PRE_PLACE = 'PRE_PLACE'
    PLACE = 'PLACE'
    DETACH = 'DETACH'
    RETREAT = 'RETREAT'
    RETURN_HOME = 'RETURN_HOME'
    WAIT_FINAL_CAPTURE = 'WAIT_FINAL_CAPTURE'
    DONE = 'DONE'
    ABORTED = 'ABORTED'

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

        # 直接检查 ros2_control 轨迹控制器，而不是只检查 MoveIt 的
        # /execute_trajectory。后者存在并不代表 Gazebo 控制器已激活。
        self._joint_trajectory_client = ActionClient(
            self, FollowJointTrajectory,
            '/joint_trajectory_controller/follow_joint_trajectory')

        # Planning Scene service
        self._planning_scene_client = self.create_client(
            ApplyPlanningScene, '/apply_planning_scene')

        # Gazebo SetEntityState client
        self._gazebo_set_state_client = self.create_client(
            SetEntityState, '/set_entity_state')
        # Gazebo GetEntityState client (放置验证)
        self._gazebo_get_state_client = self.create_client(
            GetEntityState, '/get_entity_state')
        # 非阻塞实体位姿缓存。不要在 ROS 回调内 spin_until_future_complete，
        # 否则单线程 executor 无法处理同一节点的 service response。
        self._gazebo_pose_cache = {}
        self._model_states_sub = self.create_subscription(
            ModelStates, '/model_states', self._model_states_callback, 1)

        # 吸盘attach/detach服务客户端
        self._suction_attach_client = self.create_client(
            Trigger, '/suction/attach')
        self._suction_detach_client = self.create_client(
            Trigger, '/suction/detach')

        # 状态发布
        self.state_pub = self.create_publisher(String, '/palletizing/state', 1)
        self._final_capture_req_pub = self.create_publisher(
            String, '/palletizing/final_capture_request', 1)
        self._final_capture_ready_sub = self.create_subscription(
            String, '/palletizing/final_capture_ready',
            self._final_capture_ready_callback, 1)
        self._final_capture_timeout_timer = None
        self._place_capture_req_pub = self.create_publisher(
            String, '/palletizing/place_capture_request', 1)
        self._place_capture_ready_sub = self.create_subscription(
            String, '/palletizing/place_capture_ready',
            self._place_capture_ready_callback, 1)
        self._place_capture_timeout_timer = None

        # 参数（必须在视觉订阅之前声明）
        self.declare_parameter('num_boxes', 4)
        self.declare_parameter('use_vision', False)
        self.declare_parameter('vision_timeout', 10.0)
        self.declare_parameter('vision_topic', '/palletizing/detected_blocks')
        # 阶段三 Step 5：多 SKU 模式
        self.declare_parameter('multi_sku', False)
        self.declare_parameter('vlm_plan_timeout', 60.0)
        self.declare_parameter('dynamic_pick_order', True)
        self.declare_parameter('candidate_beam_width', 160)
        self.declare_parameter('candidate_max_search_nodes', 350000)
        self.declare_parameter('controller_ready_timeout', 30.0)
        # Cartesian 失败时执行只规划不执行的约束对照实验。诊断请求会在
        # 原失败路径上分别关闭碰撞/jump 检测，并逐段定位首个失败 waypoint。
        self.declare_parameter('cartesian_failure_diagnostics', True)

        # 视觉模式
        self._use_vision = self.get_parameter('use_vision').value
        self._vision_timeout = self.get_parameter('vision_timeout').value
        self._vision_topic = self.get_parameter('vision_topic').value
        self._detected_poses = {}  # {box_name: [x, y, z, qx, qy, qz, qw]}
        self._vision_snapshot = None  # 首次视觉数据快照（运动中不再更新）
        self._vision_received = False
        self._last_vision_time = None

        # 阶段三 Step 5：多 SKU 模式初始化
        self._multi_sku = bool(self.get_parameter('multi_sku').value)
        self._vlm_plan_timeout = float(self.get_parameter('vlm_plan_timeout').value)
        self._dynamic_pick_order = bool(
            self.get_parameter('dynamic_pick_order').value)
        self._order_planner = SingleLayerCandidatePlanner(
            beam_width=int(
                self.get_parameter('candidate_beam_width').value),
            max_search_nodes=int(
                self.get_parameter('candidate_max_search_nodes').value),
        )
        if self._multi_sku:
            self._block_names = BLOCK_NAMES_VLM  # 6 个 box
            max_boxes = 6
            self.get_logger().info(
                'Multi-SKU mode enabled: 6 variable-size boxes, '
                'VLM plan subscription active')
        else:
            self._block_names = BLOCK_NAMES  # 4 个 box
            max_boxes = 4
        # VLM 码放计划缓存（multi_sku 模式下从 /palletizing/pallet_plan 订阅）
        self._vlm_plan = None
        self._vlm_plan_received = False
        # 每个 block 的码放 yaw（id → yaw 弧度）
        self._place_yaw_map = {}
        if self._multi_sku:
            self._plan_sub = self.create_subscription(
                String, '/palletizing/pallet_plan',
                self._plan_callback, 1)
            # 逐块闭环规划：订阅 VLM 单步动作 + 发布单步请求
            self._next_action_sub = self.create_subscription(
                String, '/palletizing/next_action',
                self._next_action_callback, 1)
            self._next_action_req_pub = self.create_publisher(
                String, '/palletizing/next_action_request', 1)
            # 逐块闭环状态跟踪
            self._placed_list = []       # 已放置 box 列表
            self._remaining_boxes = []   # 剩余 box 列表（含尺寸）
            self._next_pick_id = None    # VLM 返回的下一个要拿的 box id
            self._next_place_pose = None  # VLM 返回的放置位姿 [x,y,z,...]
            self._next_place_yaw = 0.0   # VLM 返回的 yaw
            self._next_action_source = None
            self._waiting_vlm = False    # 是否正在等待 VLM 响应
            self._waiting_place_capture = False
            self._current_request_id = None
            self._order_candidate_set = None
            self._unreachable_pick_ids = set()

        # 视觉检测结果订阅（仅视觉模式启用）
        if self._use_vision:
            self._vision_sub = self.create_subscription(
                PoseArray, self._vision_topic,
                self._vision_callback, 1)
            self.get_logger().info(
                f'Vision mode enabled, topic={self._vision_topic}, '
                f'timeout={self._vision_timeout}s')

        # Joint state subscriber
        self.joint_state_sub = self.create_subscription(
            JointState, '/joint_states', self.joint_state_callback, 1)

        # TF buffer (TCP到位检查)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # 状态变量
        self.current_state = self.IDLE
        self.current_joint_positions = {}
        self.block_index = 0
        self.num_boxes = min(self.get_parameter('num_boxes').value, max_boxes)
        self._retry_count = 0
        self._max_retries = 3
        self._executing = False
        self._ompl_pregrasp_used = False
        self._force_fallback_next = False
        self._pregrasp_motion_complete = False
        self._last_valid_joint_state_time = None
        self._motion_ready_timer = None
        self._motion_ready_wait_started = None
        self._controller_ready_timeout = float(
            self.get_parameter('controller_ready_timeout').value)
        self._cartesian_failure_diagnostics = bool(
            self.get_parameter('cartesian_failure_diagnostics').value)
        self._cartesian_diagnostic_active = False

        # TCP到位检查：记录最近一次Cartesian目标
        self._last_tip_target = None  # (x, y, z, state)

        # 已放置的物料块
        self._placed_blocks = []
        self._executed_place_map = {}
        self._removed_placed_blocks = []
        self._removed_unpicked_blocks = []
        self._pending_pose_target = None  # HOME→pose 两步规划的目标
        # Step 6：失败物料追踪 + 重规划触发
        self._failed_blocks = []          # 失败物料块名列表
        self._replan_requested = False    # 是否已请求过重规划（避免重复）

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
        if not self._gazebo_set_state_client.wait_for_service(timeout_sec=5.0):
            self.get_logger().warn(
                '/set_entity_state not available, trying /gazebo/set_entity_state')
            self._gazebo_set_state_client = self.create_client(
                SetEntityState, '/gazebo/set_entity_state')
            if not self._gazebo_set_state_client.wait_for_service(timeout_sec=5.0):
                self.get_logger().error('Gazebo SetEntityState service not available!')
        else:
            self.get_logger().info('Gazebo SetEntityState service ready!')

        if not self._gazebo_get_state_client.wait_for_service(timeout_sec=5.0):
            self.get_logger().warn(
                '/get_entity_state not available, trying /gazebo/get_entity_state')
            self._gazebo_get_state_client = self.create_client(
                GetEntityState, '/gazebo/get_entity_state')
            if not self._gazebo_get_state_client.wait_for_service(timeout_sec=5.0):
                self.get_logger().error('Gazebo GetEntityState service not available!')
        else:
            self.get_logger().info('Gazebo GetEntityState service ready!')

        self.get_logger().info('Waiting for suction services...')
        if not self._suction_attach_client.wait_for_service(timeout_sec=10.0):
            self.get_logger().error(
                '/suction/attach service not available after 10s!')
        else:
            self.get_logger().info('Suction attach service ready!')
        if not self._suction_detach_client.wait_for_service(timeout_sec=5.0):
            self.get_logger().error(
                '/suction/detach service not available after 5s!')
        else:
            self.get_logger().info('Suction detach service ready!')

        # 添加地面碰撞物体
        self._add_ground()

        # 自动启动（one-shot timer）
        self.get_logger().info('Auto-starting in 3 seconds...')
        self._start_timer = self.create_timer(3.0, self._auto_start)

    def joint_state_callback(self, msg):
        for i, name in enumerate(msg.name):
            if i < len(msg.position) and math.isfinite(msg.position[i]):
                self.current_joint_positions[name] = msg.position[i]

        stamp_is_valid = bool(
            msg.header.stamp.sec or msg.header.stamp.nanosec)
        if (stamp_is_valid
                and all(name in self.current_joint_positions
                        for name in JOINT_NAMES)):
            self._last_valid_joint_state_time = time.monotonic()

    def _motion_system_ready(self):
        """Return whether both ros2_control feedback and execution are ready."""
        trajectory_ready = self._joint_trajectory_client.wait_for_server(
            timeout_sec=0.0)
        joint_state_fresh = (
            self._last_valid_joint_state_time is not None
            and time.monotonic() - self._last_valid_joint_state_time < 2.0)
        return trajectory_ready and joint_state_fresh

    def _wait_for_motion_system(self):
        """Delay task start until active controllers provide fresh feedback."""
        if self.current_state != self.IDLE:
            if self._motion_ready_timer is not None:
                self.destroy_timer(self._motion_ready_timer)
                self._motion_ready_timer = None
            return

        if self._motion_system_ready():
            self.destroy_timer(self._motion_ready_timer)
            self._motion_ready_timer = None
            self.get_logger().info(
                'Motion-system gate passed: trajectory controller active and '
                'fresh complete /joint_states received')
            self._start_palletizing()
            return

        elapsed = time.monotonic() - self._motion_ready_wait_started
        if elapsed >= self._controller_ready_timeout:
            self.destroy_timer(self._motion_ready_timer)
            self._motion_ready_timer = None
            missing = [
                name for name in JOINT_NAMES
                if name not in self.current_joint_positions]
            self.get_logger().error(
                'Motion-system readiness timeout: ros2_control trajectory '
                f'action or fresh /joint_states unavailable; missing_joints={missing}')
            self.transition(self.ABORTED)
            return

        if int(elapsed) % 5 == 0:
            self.get_logger().warn(
                'Waiting for active joint_trajectory_controller and fresh '
                'complete /joint_states before starting palletizing')

    def _model_states_callback(self, msg):
        self._gazebo_pose_cache = {
            name: pose for name, pose in zip(msg.name, msg.pose)}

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
            if self._use_vision:
                if self._vision_received:
                    # 已经收到视觉数据，直接启动
                    self.get_logger().info('Vision data already received, starting!')
                    self._start_palletizing()
                else:
                    # 视觉模式：等待检测结果
                    self.get_logger().info('Vision mode: waiting for detected_blocks...')
                    self._vision_wait_timer = self.create_timer(1.0, self._check_vision)
            else:
                self._start_palletizing()

    def _vision_callback(self, msg):
        """接收视觉检测结果

        策略：只在首次收到有效数据时做快照，后续不再更新。
        原因：机械臂运动时会遮挡相机，持续更新会导致位置错误。
        """
        # 快照已采集，忽略后续更新
        if self._vision_snapshot is not None:
            return

        # 从 header.frame_id 解析 box 名称
        box_names = msg.header.frame_id.split(',')
        if len(box_names) != len(msg.poses):
            self.get_logger().warn(
                f'Vision data mismatch: {len(box_names)} names vs {len(msg.poses)} poses')
            return

        # 解析视觉数据
        detected = {}
        for name, pose in zip(box_names, msg.poses):
            detected[name] = [
                pose.position.x, pose.position.y, pose.position.z,
                pose.orientation.x, pose.orientation.y,
                pose.orientation.z, pose.orientation.w]

        # 检查数据有效性：所有 block 的 x/y 都不能接近 0（未匹配的 block 会被设为 0,0）
        all_valid = True
        for name in self._block_names[:self.num_boxes]:
            if name not in detected:
                all_valid = False
                break
            x, y = detected[name][0], detected[name][1]
            if abs(x) < 0.01 and abs(y) < 0.01:
                self.get_logger().warn(
                    f'{name} has invalid position ({x:.3f},{y:.3f}), '
                    f'waiting for valid vision data')
                all_valid = False
                break

        if not all_valid:
            return  # 等待下一帧有效数据

        # 快照：保存首次有效数据
        self._vision_snapshot = dict(detected)
        self._detected_poses = dict(detected)
        self._last_vision_time = self.get_clock().now().nanoseconds / 1e9
        self._vision_received = True

        positions = ', '.join(
            f'{n}:({p[0]:.3f},{p[1]:.3f},{p[2]:.3f})'
            for n, p in sorted(self._vision_snapshot.items()))
        self.get_logger().info(f'Vision snapshot captured: {positions}')

        # 如果已经在等待视觉，立即启动
        if self.current_state == self.IDLE and self._use_vision:
            if hasattr(self, '_vision_wait_timer') and self._vision_wait_timer:
                self.destroy_timer(self._vision_wait_timer)
                self._vision_wait_timer = None
            self.get_logger().info('Vision data received, starting palletizing!')
            self._start_palletizing()

    def _check_vision(self):
        """定时检查视觉检测结果，30秒超时 fallback

        Step 5：multi_sku 模式下，视觉到达后还需等待 VLM plan
        """
        if hasattr(self, '_vision_wait_count'):
            self._vision_wait_count += 1
        else:
            self._vision_wait_count = 1

        if self._vision_received:
            # 视觉成功
            if hasattr(self, '_vision_wait_timer') and self._vision_wait_timer:
                self.destroy_timer(self._vision_wait_timer)
                self._vision_wait_timer = None
            self.get_logger().info(
                f'Vision detection received after {self._vision_wait_count}s')
            # 逐块闭环模式：不再等一次性 VLM plan，直接启动（GO_HOME → ASK_VLM）
            self._start_palletizing()
            return

        if self._vision_wait_count >= 30:
            # 超时 fallback
            if hasattr(self, '_vision_wait_timer') and self._vision_wait_timer:
                self.destroy_timer(self._vision_wait_timer)
                self._vision_wait_timer = None
            self.get_logger().warn(
                'Vision detection timeout (30s), falling back to predefined poses')
            self._use_vision = False
            self._start_palletizing()
            return

        if self._vision_wait_count % 5 == 0:
            self.get_logger().info(
                f'Waiting for vision detection... ({self._vision_wait_count}s)')

    def _check_vlm_plan(self):
        """定时检查 VLM 码放计划是否到达，超时 fallback 到 PLACE_POSITIONS"""
        if hasattr(self, '_vlm_wait_count'):
            self._vlm_wait_count += 1
        else:
            self._vlm_wait_count = 1

        if self._vlm_plan_received:
            if hasattr(self, '_vlm_wait_timer') and self._vlm_wait_timer:
                self.destroy_timer(self._vlm_wait_timer)
                self._vlm_wait_timer = None
            self.get_logger().info(
                f'VLM plan received after {self._vlm_wait_count}s, '
                f'starting palletizing')
            self._start_palletizing()
            return

        if self._vlm_wait_count >= self._vlm_plan_timeout:
            # 超时：使用 fallback（_get_place_pose 会回退到 PLACE_POSITIONS/PLACE_AREA）
            if hasattr(self, '_vlm_wait_timer') and self._vlm_wait_timer:
                self.destroy_timer(self._vlm_wait_timer)
                self._vlm_wait_timer = None
            self.get_logger().warn(
                f'VLM plan timeout ({self._vlm_plan_timeout}s), '
                f'falling back to PLACE_POSITIONS/PLACE_AREA')
            self._start_palletizing()
            return

        if self._vlm_wait_count % 5 == 0:
            self.get_logger().info(
                f'Waiting for VLM pallet_plan... ({self._vlm_wait_count}s)')

    def _start_palletizing(self):
        """启动码垛任务（视觉模式和非视觉模式统一入口）"""
        # 所有启动路径（视觉回调、视觉超时、自动启动）都必须经过同一
        # 控制链门禁，避免 MoveIt 可规划但 Gazebo 控制器无法执行时继续
        # 排除物料或调用 VLM。
        if not self._motion_system_ready():
            if self._motion_ready_timer is None:
                self._motion_ready_wait_started = time.monotonic()
                self.get_logger().warn(
                    'Palletizing start deferred: waiting for ros2_control '
                    'trajectory controller and valid /joint_states')
                self._motion_ready_timer = self.create_timer(
                    1.0, self._wait_for_motion_system)
            return

        # 添加所有物料块为碰撞物体
        for name in self._block_names[:self.num_boxes]:
            pose = self._get_block_pose(name)
            self._add_block_as_collision(name, pose)
            self.get_logger().info(
                f'Added {name} as collision object at '
                f'({pose[0]:.2f}, {pose[1]:.2f}, {pose[2]:.2f})')

        # 逐块闭环模式：初始化剩余物料列表（含尺寸）
        if self._multi_sku:
            self._placed_list = []
            self._remaining_boxes = []
            for name in self._block_names[:self.num_boxes]:
                L, W, H = get_box_dimensions(name)
                pick_pose = self._get_block_pose(name)
                self._remaining_boxes.append({
                    'id': name,
                    'length': L,
                    'width': W,
                    'height': H,
                    'pick_x': pick_pose[0],
                    'pick_y': pick_pose[1],
                })
            self.get_logger().info(
                f'逐块闭环模式：初始化 {len(self._remaining_boxes)} 个剩余物料')

        self.block_index = 0
        self._retry_count = 0
        self._ompl_pregrasp_used = False
        self._force_fallback_next = False
        self._pregrasp_motion_complete = False
        if self._multi_sku:
            self._current_request_id = None
            self._order_candidate_set = None
            self._unreachable_pick_ids.clear()
        self.get_logger().info('=== Starting palletizing task! ===')
        self.transition(self.GO_HOME)

    def _get_block_pose(self, block_name):
        """获取 block 位姿（使用视觉快照 x/y，fallback 预定义）

        视觉模式：使用启动时采集的快照 x/y，z 和 orientation 使用预定义值。
        快照在运动前采集，不会因机械臂遮挡而失效。

        Returns:
            [x, y, z, qx, qy, qz, qw]
        """
        # 预定义位姿作为基础（multi_sku 模式下从 VLM 扩展表读取）
        if self._multi_sku and block_name in BLOCK_INITIAL_POSES_VLM:
            base_pose = list(BLOCK_INITIAL_POSES_VLM[block_name])
        else:
            base_pose = list(BLOCK_INITIAL_POSES[block_name])

        if not self._use_vision or self._vision_snapshot is None:
            return base_pose

        # 使用快照中的 x/y
        if block_name not in self._vision_snapshot:
            self.get_logger().warn(
                f'{block_name} not in vision snapshot, using fallback')
            return base_pose

        detected = self._vision_snapshot[block_name]
        x, y = detected[0], detected[1]

        # 安全检查：x/y 接近 0 说明数据无效
        if abs(x) < 0.01 and abs(y) < 0.01:
            self.get_logger().warn(
                f'{block_name} vision position invalid ({x:.3f},{y:.3f}), '
                f'using fallback')
            return base_pose

        # 使用视觉 x/y，保留预定义的 z 和 orientation
        vision_pose = list(base_pose)
        vision_pose[0] = x
        vision_pose[1] = y

        self.get_logger().info(
            f'{block_name} pick source=vision, '
            f'x/y=({x:.3f},{y:.3f}), z={vision_pose[2]:.3f}')
        return vision_pose

    # ==================================================================
    # 逐块闭环规划：请求 VLM 下一个动作 + 接收响应
    # ==================================================================
    def _request_next_action(self):
        """向 vlm_planner_node 发送单步规划请求

        请求 JSON: {
            "placed": [{"id":"box_0","x":..,"y":..,"yaw":..,
                        "length":..,"width":..}, ...],
            "remaining": [{"id":"box_1","length":..,"width":..}, ...],
            "place_area": {"center":[x,y],"size":[w,h],"z":z}
        }
        """
        if self._waiting_vlm:
            self.get_logger().warn('仍在等待上一个 VLM 响应，跳过请求')
            return

        # 规划下一块前读取 Gazebo 中已放物料的真实位置。摩擦/接触造成的
        # 微小漂移必须回写 placed，否则下一块仍按旧命令坐标规划，可能重叠。
        self._refresh_placed_from_gazebo()

        import json as _json
        req = {
            'placed': self._placed_list,
            'remaining': self._remaining_boxes,
            'selected_pick_id': self._next_pick_id,
            'required_pick_id': self._next_pick_id,
            'request_id': self._current_request_id,
            # 上一个 VLM 动作若在机器人侧不可执行，下一轮必须先使用已
            # 回归验证的几何前瞻动作恢复，不能再次采纳同一不可达动作。
            'force_fallback': self._force_fallback_next,
            'place_area': {
                'center': list(PLACE_AREA['center']),
                'size': list(PLACE_AREA['size']),
                'z': PLACE_AREA['z'],
            },
        }
        msg = String()
        msg.data = _json.dumps(req, ensure_ascii=False)
        # 先进入等待态再发布，避免 force_fallback 的本地几何规划很快返回
        # 时，next_action 回调因 _waiting_vlm 尚为 False 而被丢弃。
        self._waiting_vlm = True
        self._next_action_req_pub.publish(msg)
        self.get_logger().info(
            f'已请求 VLM 下一个动作 '
            f'(placed={len(self._placed_list)}, '
            f'remaining={len(self._remaining_boxes)}, '
            f'selected_pick_id={self._next_pick_id}, '
            f'request_id={self._current_request_id}, '
            f'force_fallback={self._force_fallback_next})')

    def _prepare_next_pick(self):
        """Jointly optimize the next pick ID and complete single-layer layout."""
        if not self._remaining_boxes:
            return False

        # Refresh unpicked poses before evaluating motion cost/reachability.
        refreshed = []
        for item in self._remaining_boxes:
            updated = dict(item)
            pose = self._get_block_pose(item['id'])
            updated['pick_x'] = pose[0]
            updated['pick_y'] = pose[1]
            refreshed.append(updated)

        self._refresh_placed_from_gazebo()
        place_area = {
            'center': list(PLACE_AREA['center']),
            'size': list(PLACE_AREA['size']),
            'z': PLACE_AREA['z'],
        }
        try:
            t0 = time.time()
            candidate_set = self._order_planner.plan(
                placed=self._placed_list,
                remaining=refreshed,
                place_area=place_area,
                excluded_root_ids=self._unreachable_pick_ids,
            )
            elapsed = time.time() - t0
        except Exception as exc:
            self.get_logger().error(
                f'Dynamic pick-order planning failed: {exc}')
            return False

        pick_id = candidate_set['selected_pick_id']
        # Keep refreshed pick coordinates in the authoritative remaining list.
        refreshed_by_id = {r['id']: r for r in refreshed}
        self._remaining_boxes = [
            refreshed_by_id.get(r['id'], r) for r in self._remaining_boxes]
        self._next_pick_id = pick_id
        self._current_request_id = candidate_set['request_id']
        self._order_candidate_set = candidate_set
        self._next_place_pose = None
        self._next_place_yaw = 0.0
        self._next_action_source = None
        self._pregrasp_motion_complete = False
        best = candidate_set['candidates'][0]
        self.get_logger().info(
            '=== 动态抓取顺序规划完成 ===\n'
            f'  selected_pick_id={pick_id}, '
            f'request_id={self._current_request_id}\n'
            f'  predicted_order={best.get("predicted_pick_order")}, '
            f'final_bbox={best.get("predicted_final_bbox_area"):.6f}m2, '
            f'compactness={best.get("predicted_final_compactness"):.3f}, '
            f'nodes={candidate_set.get("search_nodes")}, '
            f'elapsed={elapsed:.3f}s\n'
            '  VLM placement candidate selection will run at PRE_GRASP')
        return True

    def _refresh_placed_from_gazebo(self):
        """把已放物料的 Gazebo 实测 x/y 回写到规划和碰撞场景缓存。"""
        for placed in self._placed_list:
            block_id = placed.get('id')
            if not block_id:
                continue
            actual_pose = self._gazebo_pose_cache.get(block_id)
            if actual_pose is None:
                self.get_logger().warn(
                    f'No /model_states cache for placed block {block_id}; '
                    f'keeping last verified pose')
                continue
            actual = actual_pose.position
            old_x = float(placed.get('x', actual.x))
            old_y = float(placed.get('y', actual.y))
            drift = math.hypot(actual.x - old_x, actual.y - old_y)
            if drift > PLACEMENT_DRIFT_WARN:
                self.get_logger().warn(
                    f'Placed block drift detected: {block_id} '
                    f'planned=({old_x:.4f},{old_y:.4f}) '
                    f'actual=({actual.x:.4f},{actual.y:.4f}) '
                    f'drift={drift*1000:.1f}mm; updating next VLM input')
            placed['x'] = actual.x
            placed['y'] = actual.y
            cached = self._executed_place_map.get(block_id)
            if cached is not None:
                pose, yaw = cached
                pose = list(pose)
                pose[0] = actual.x
                pose[1] = actual.y
                pose[2] = actual.z
                self._executed_place_map[block_id] = (pose, yaw)

    def _next_action_callback(self, msg):
        """接收 vlm_planner_node 返回的单步动作

        动作 JSON: {
            "pick_id":"box_1","x":0.45,"y":0.20,"yaw":0.0,
            "source":"vlm"/"fallback","reason":"..."
        }
        """
        if not self._waiting_vlm:
            return  # 不在等待状态，忽略

        try:
            import json as _json
            action = _json.loads(msg.data)
        except Exception as e:
            self.get_logger().error(f'next_action JSON 解析失败: {e}')
            return

        pick_id = action.get('pick_id')
        if not pick_id:
            self.get_logger().error(f'next_action 缺少 pick_id: {action}')
            return
        response_request_id = action.get('request_id')
        if (self._current_request_id and response_request_id and
                response_request_id != self._current_request_id):
            self.get_logger().warn(
                f'Ignoring stale next_action request_id={response_request_id}; '
                f'current={self._current_request_id}')
            return
        if self._next_pick_id is not None and pick_id != self._next_pick_id:
            self.get_logger().error(
                f'next_action pick_id={pick_id} does not match required '
                f'pick {self._next_pick_id}; rejecting action')
            self._waiting_vlm = False
            self._force_fallback_next = True
            self._request_next_action()
            return

        x = float(action.get('x', 0.0))
        y = float(action.get('y', 0.0))
        yaw = float(action.get('yaw', 0.0))
        source = action.get('source', 'unknown')

        self._next_pick_id = pick_id
        self._next_place_pose = [x, y, PLACE_AREA['z'], 0.0, 0.0, 0.0, 1.0]
        self._next_place_yaw = yaw
        self._next_action_source = source
        self._force_fallback_next = False
        self._waiting_vlm = False

        self.get_logger().info(
            f'=== VLM 下一个动作 (source={source}) ===\n'
            f'  pick_id={pick_id}, x={x:.3f}, y={y:.3f}, yaw={yaw:.3f}\n'
            f'  candidate_id={action.get("candidate_id", "N/A")}, '
            f'request_id={response_request_id}\n'
            f'  reason={action.get("reason", "N/A")}')

        # 正常路径在 PRE_GRASP 到位、无遮挡 RGB-D ready 后才请求 VLM，
        # 所以收到坐标后直接进入 GRASP。执行失败恢复路径则需重新回到
        # PRE_GRASP，但不改变抓取对象。
        if (self.current_state == self.PRE_GRASP and
                self._pregrasp_motion_complete):
            self.transition(self.GRASP)
        else:
            self._pregrasp_motion_complete = False
            self.transition(self.PRE_GRASP)

    def _request_final_capture(self):
        """回 Home 后请求视觉节点锁存一帧无遮挡的 PLACE_AREA RGB-D。"""
        # 先进入等待态并建立超时，再发请求，避免视觉响应很快时丢掉 ACK。
        self.transition(self.WAIT_FINAL_CAPTURE)
        if self._final_capture_timeout_timer is not None:
            self.destroy_timer(self._final_capture_timeout_timer)
        self._final_capture_timeout_timer = self.create_timer(
            5.0, self._final_capture_timeout)
        msg = String()
        msg.data = 'capture_after_home'
        self._final_capture_req_pub.publish(msg)
        self.get_logger().info(
            'HOME reached; requested clean final RGB-D on '
            '/palletizing/final_place_rgbd_image')

    def _request_place_capture(self):
        """PRE_GRASP 到位后请求无遮挡 PLACE RGB-D，不改变机械状态。"""
        self._waiting_place_capture = True
        if self._place_capture_timeout_timer is not None:
            self.destroy_timer(self._place_capture_timeout_timer)
        self._place_capture_timeout_timer = self.create_timer(
            3.0, self._place_capture_timeout)
        msg = String()
        msg.data = f'capture_before_block_{self.block_index}'
        self._place_capture_req_pub.publish(msg)
        self.get_logger().info(
            'Robot is clear of PLACE_AREA; requested fresh RGB-D before '
            'planning the next block')

    def _place_capture_ready_callback(self, msg):
        if not self._waiting_place_capture:
            return
        self._waiting_place_capture = False
        if self._place_capture_timeout_timer is not None:
            self.destroy_timer(self._place_capture_timeout_timer)
            self._place_capture_timeout_timer = None
        self.get_logger().info(
            f'Fresh unobstructed PLACE_AREA RGB-D ready: {msg.data}')
        self._request_next_action()

    def _place_capture_timeout(self):
        if self._place_capture_timeout_timer is not None:
            self.destroy_timer(self._place_capture_timeout_timer)
            self._place_capture_timeout_timer = None
        if self._waiting_place_capture:
            self._waiting_place_capture = False
            self.get_logger().warn(
                'Fresh PLACE_AREA RGB-D timed out after 3s; planning with '
                'the latest available frame')
            self._request_next_action()

    def _final_capture_ready_callback(self, msg):
        if self.current_state != self.WAIT_FINAL_CAPTURE:
            return
        if self._final_capture_timeout_timer is not None:
            self.destroy_timer(self._final_capture_timeout_timer)
            self._final_capture_timeout_timer = None
        self.get_logger().info(f'Clean final RGB-D captured: {msg.data}')
        self.transition(self.DONE)

    def _final_capture_timeout(self):
        if self._final_capture_timeout_timer is not None:
            self.destroy_timer(self._final_capture_timeout_timer)
            self._final_capture_timeout_timer = None
        if self.current_state == self.WAIT_FINAL_CAPTURE:
            self.get_logger().warn(
                'Final RGB-D capture timed out after 5s; finishing task')
            self.transition(self.DONE)

    # ==================================================================
    # Step 5.4: VLM 码放计划订阅 + _get_place_pose
    # ==================================================================
    def _plan_callback(self, msg):
        """接收 VLM 码放计划 JSON

        plan 结构：
          {
            "strategy": "...",
            "placement": [{"id":"box_0","x":..,"y":..,"z":..,"yaw":..,
                           "length":..,"width":..}, ...],
            "pick_order": ["box_0", ...],
            "source": "vlm" / "fallback" / "replan_fallback"
          }
        """
        try:
            import json as _json
            plan = _json.loads(msg.data)
        except Exception as e:
            self.get_logger().error(f'VLM plan JSON 解析失败: {e}')
            return

        source = plan.get('source', 'unknown')
        # Step 6.2：重规划 plan 总是接受（替换旧 plan）
        # 首次 plan：接受；后续 latch 重发：忽略；replan_fallback：接受并替换
        if self._vlm_plan_received and source != 'replan_fallback':
            # 已有计划，忽略后续 latch 重发
            return

        self._vlm_plan = plan
        self._vlm_plan_received = True
        # 构建 id → yaw 映射
        self._place_yaw_map = {}
        for p in plan.get('placement', []):
            bid = p.get('id')
            if bid:
                self._place_yaw_map[bid] = float(p.get('yaw', 0.0))
        n = len(plan.get('placement', []))
        tag = ' [REPLAN]' if source == 'replan_fallback' else ''
        self.get_logger().info(
            f'Received VLM pallet_plan{tag}: source={source}, '
            f'{n} placements, strategy={plan.get("strategy", "N/A")[:60]}')

    def _get_place_pose(self, block_name):
        """获取码放位姿（VLM 优先，fallback PLACE_POSITIONS）

        Returns:
            ([x, y, z, qx, qy, qz, qw], yaw)
            yaw: 绕世界 Z 轴旋转弧度（0.0 或 π/2）
        """
        if self._multi_sku and self._vlm_plan is not None:
            for p in self._vlm_plan.get('placement', []):
                if p.get('id') == block_name:
                    yaw = float(p.get('yaw', 0.0))
                    x = float(p.get('x', 0.0))
                    y = float(p.get('y', 0.0))
                    z = float(p.get('z', BOX_HALF))
                    # orientation 用单位四元数，yaw 通过 _make_tip_pose 设置
                    place_pose = [x, y, z, 0.0, 0.0, 0.0, 1.0]
                    return place_pose, yaw

        # Fallback：阶段二固定位置
        if block_name in PLACE_POSITIONS:
            return list(PLACE_POSITIONS[block_name]), 0.0

        # 兜底：码放区域中心
        cx, cy = PLACE_AREA['center']
        z = PLACE_AREA['z']
        self.get_logger().warn(
            f'{block_name} 无码放位置，使用 PLACE_AREA 中心 ({cx},{cy})')
        return [cx, cy, z, 0.0, 0.0, 0.0, 1.0], 0.0

    def publish_state(self):
        state_msg = String()
        if self._multi_sku and self._next_pick_id is not None:
            block_name = self._next_pick_id
        else:
            block_name = self._block_names[self.block_index] \
                if self.block_index < self.num_boxes else 'none'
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
            self.get_logger().info(
                '=== All blocks palletized, home reached, final RGB-D captured! ===')
            self.current_state = self.IDLE
            return
        if state == self.ABORTED:
            self.get_logger().error(
                '=== Palletizing aborted due to unrecoverable motion failure ===')
            self.current_state = self.IDLE
            return

        # 最终收尾状态必须在 idx>=num 判断之前处理，否则最后一块完成后
        # 会直接 DONE，机械臂没有机会回 Home。
        if state == self.RETURN_HOME:
            self.get_logger().info(
                'All blocks placed; returning robot to HOME before final capture...')
            self._plan_and_execute_joints(HOME_JOINTS)
            return
        if state == self.WAIT_FINAL_CAPTURE:
            return
        if state == self.CLEAR_PLACE_VIEW:
            self._go_to_clear_place_view()
            return
        if state == self.WAIT_PLACE_CAPTURE:
            return

        if idx >= self.num_boxes:
            self.current_state = self.DONE
            self.get_logger().info('=== All blocks palletized! ===')
            self.current_state = self.IDLE
            return

        # GO_HOME 不需要提前解析 block/place pose，避免打印一条实际上不会
        # 执行的 FALLBACK_查表“放置坐标来源”。
        if state == self.GO_HOME:
            self._plan_and_execute_joints(HOME_JOINTS)
            return

        # 逐块闭环模式：ASK_VLM 状态请求 VLM 决定下一个 box
        if state == self.ASK_VLM:
            self._request_next_action()
            return

        # 逐块闭环模式：用 VLM 返回的 pick_id / place_pose
        if self._multi_sku and self._next_pick_id is not None:
            block_name = self._next_pick_id
            block_pose = self._get_block_pose(block_name)
            place_pose = self._next_place_pose
            place_yaw = self._next_place_yaw
            # PRE_GRASP 运动开始时 VLM坐标尚未请求；到位并采集无遮挡图
            # 后才获得 place_pose。其余状态必须已有规划坐标。
            if place_pose is None:
                self.get_logger().info(
                    f'Pick target prepared: {block_name}; '
                    'placement pending PRE_GRASP RGB-D + VLM')
            else:
                self.get_logger().info(
                    '=' * 70 + '\n'
                    f'[放置坐标来源] source={self._next_action_source or "unknown"} '
                    f'(pick_id={block_name})\n'
                    f'  place_pose = [x={place_pose[0]:.4f}, '
                    f'y={place_pose[1]:.4f}, z={place_pose[2]:.4f}]\n'
                    f'  place_yaw  = {place_yaw:.4f}\n'
                    f'  -> vlm_candidate=VLM选择几何候选；'
                    f'geometry_best/api_fallback=执行几何c01。'
                    f'最终连续坐标均从不可变 CandidateSet 回填\n'
                    + '=' * 70)
            # ========================================
        else:
            block_name = self._block_names[idx]
            block_pose = self._get_block_pose(block_name)
            place_pose, place_yaw = self._get_place_pose(block_name)
            # ===== [DEBUG] fallback 路径来源 =====
            self.get_logger().info(
                '=' * 70 + '\n'
                f'[放置坐标来源] source=FALLBACK_查表 (block={block_name})\n'
                f'  place_pose = [x={place_pose[0]:.4f}, '
                f'y={place_pose[1]:.4f}, z={place_pose[2]:.4f}]\n'
                f'  place_yaw  = {place_yaw:.4f}\n'
                f'  -> 这些坐标来自 _get_place_pose() 查 PLACE_POSITIONS 表\n'
                + '=' * 70)
            # =====================================

        if state == self.PRE_GRASP:
            # PRE_GRASP 在安全高度移动，不需要移除已放置 box 碰撞体
            # 安全高度 0.21m 远高于已放置 box 顶部 0.06m
            self._go_to_pre_grasp(block_pose)
        elif state == self.GRASP:
            # GRASP前移除当前box的碰撞体，允许吸盘接触
            self._remove_block_collision(block_name)
            self._plan_and_execute_cartesian(
                block_pose[0], block_pose[1], GRASP_Z)
        elif state == self.ATTACH:
            self._do_attach(block_name, block_pose)
        elif state == self.LIFT:
            # LIFT 在安全高度移动，不需要移除已放置 box 碰撞体
            # LIFT_Z=0.18m 远高于已放置 box 顶部 0.06m
            # 只移除未拾取 box 碰撞体（水平方向可能经过）
            self._temp_remove_unpicked_blocks(block_name)
            self._plan_and_execute_cartesian(
                block_pose[0], block_pose[1], LIFT_Z)
        elif state == self.PRE_PLACE:
            # PRE_PLACE 阶段临时移除未拾取 box 和已放置 box 的碰撞体
            # 安全高度确保物理上不会碰撞，但 MoveIt 碰撞模型可能误判
            self._temp_remove_unpicked_blocks(block_name)
            self._temp_remove_placed_blocks()
            self._go_to_pre_place(place_pose, place_yaw)
        elif state == self.PLACE:
            # PLACE 阶段临时移除已放置 box 碰撞体
            # attached box 与相邻已放置 box 间距小，MoveIt 碰撞 padding 会误判
            # PLACE_Z=0.065 有5mm间隙，物理上不会碰撞
            self._temp_remove_placed_blocks()
            self._plan_and_execute_cartesian(
                place_pose[0], place_pose[1], PLACE_Z, yaw=place_yaw)
        elif state == self.DETACH:
            self._do_detach(block_name, place_pose, place_yaw)
        elif state == self.RETREAT:
            # RETREAT 阶段临时移除已放置 box 碰撞体
            # 垂直上升时 attached box 可能与相邻 box 碰撞检测冲突
            self._temp_remove_placed_blocks()
            self._go_to_retreat(place_pose, place_yaw)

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

    def _add_block_as_collision(self, block_name, pose_list, yaw=0.0):
        """将物料块添加为碰撞物体（multi_sku 模式下使用动态尺寸 + yaw）"""
        co = CollisionObject()
        co.header.frame_id = 'base_link'
        co.id = block_name
        box = SolidPrimitive()
        box.type = SolidPrimitive.BOX
        # Step 5.3：多 SKU 动态尺寸
        L, W, H = get_box_dimensions(block_name)
        # yaw=π/2 时物料长宽方向交换（X 沿 width, Y 沿 length）
        if abs(yaw - math.pi / 2) < 1e-3:
            box.dimensions = [W, L, H]
        else:
            box.dimensions = [L, W, H]
        co.primitives.append(box)
        pose = Pose()
        pose.position.x = pose_list[0]
        pose.position.y = pose_list[1]
        pose.position.z = pose_list[2]
        # yaw 旋转用四元数表示（绕 Z 轴）
        # 仅 multi_sku 模式才传 yaw，阶段二保持单位四元数
        if abs(yaw) > 1e-6:
            half = yaw / 2.0
            pose.orientation.z = math.sin(half)
            pose.orientation.w = math.cos(half)
        else:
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

    def _attach_block(self, block_name, yaw=0.0):
        """将物料块附着到suction_tip_link（支持 yaw 旋转）"""
        # 先保险性移除world collision object
        self._remove_block_collision(block_name)

        aco = AttachedCollisionObject()
        aco.link_name = EE_LINK
        aco.object.id = block_name
        aco.object.header.frame_id = EE_LINK

        # Step 5.3：动态尺寸 + yaw 旋转后长宽交换
        L, W, H = get_box_dimensions(block_name)
        box = SolidPrimitive()
        box.type = SolidPrimitive.BOX
        if abs(yaw - math.pi / 2) < 1e-3:
            # 旋转 90°：在 tip 坐标系下 X 方向变 width, Y 方向变 length
            box.dimensions = [W, L, H]
        else:
            box.dimensions = [L, W, H]
        aco.object.primitives.append(box)

        # 物料块相对于suction_tip_link的位姿
        # suction_tip_link原点 = 吸盘接触面
        # 吸盘朝下时，suction_tip_link的+z方向指向世界坐标系下方
        # 物料中心在接触面下方H/2处 = tip的+z方向偏移H/2
        # yaw 旋转由 tip 自身的 orientation 体现（_make_tip_pose 设置），
        # attached object 在 tip 坐标系下不需要再旋转
        pose = Pose()
        pose.position.x = 0.0
        pose.position.y = 0.0
        pose.position.z = H / 2.0  # 物料块高度的一半
        pose.orientation.w = 1.0
        aco.object.primitive_poses.append(pose)
        aco.object.operation = CollisionObject.ADD

        aco.touch_links = [
            'suction_cup_link', 'suction_tip_link',
            'ee_link', 'wrist3_Link'
        ]

        self._apply_attached_collision_object(aco)
        self.get_logger().info(
            f'Attached {block_name} to {EE_LINK} in Planning Scene '
            f'(dims={box.dimensions}, yaw={yaw:.3f})')

    def _detach_block(self, block_name, place_pose_list, yaw=0.0):
        """从末端执行器解绑物料块，并添加到目标位置（含 yaw）"""
        # 1. 从末端解绑
        aco = AttachedCollisionObject()
        aco.link_name = EE_LINK
        aco.object.id = block_name
        aco.object.operation = CollisionObject.REMOVE
        self._apply_attached_collision_object(aco)

        # 2. 将物料块添加到目标位置作为world collision object（含 yaw）
        self._add_block_as_collision(block_name, place_pose_list, yaw=yaw)

        self._placed_blocks.append(block_name)
        self._executed_place_map[block_name] = (
            list(place_pose_list), float(yaw))
        self.get_logger().info(
            f'Detached {block_name}, added at place position '
            f'({place_pose_list[0]}, {place_pose_list[1]}, {place_pose_list[2]}) '
            f'yaw={yaw:.3f}')

    def _apply_collision_object(self, co):
        ps = PlanningScene()
        ps.is_diff = True
        ps.world.collision_objects.append(co)
        self._apply_planning_scene(ps)

    def _temp_remove_placed_blocks(self):
        """临时移除已放置 box 的碰撞体，避免阻挡 PRE_GRASP 路径

        未拾取的 box 保留，确保机械臂避开它们。
        在 ATTACH 阶段通过 _restore_placed_blocks 恢复。
        """
        self._removed_placed_blocks = []
        for block_name in self._placed_blocks:
            self._remove_block_collision(block_name)
            self._removed_placed_blocks.append(block_name)
        if self._removed_placed_blocks:
            self.get_logger().info(
                f'Temporarily removed placed blocks from scene: '
                f'{self._removed_placed_blocks}')

    def _temp_remove_unpicked_blocks(self, current_block_name):
        """临时移除未拾取 box 的碰撞体，避免 MoveIt 碰撞检测误判

        携带 box 运动时（LIFT/PRE_PLACE/PLACE/RETREAT），MoveIt 的碰撞检测
        可能因为机械臂 link 与未拾取 box 的接近而误判为碰撞，导致路径失败。
        安全高度确保物理上不会碰撞，但 MoveIt 碰撞模型可能过于保守。
        在 DETACH 阶段通过 _restore_all_temp_blocks 恢复。
        """
        self._removed_unpicked_blocks = []
        for name in self._block_names[:self.num_boxes]:
            # 跳过当前 block（已 attached）、已放置的 block
            if name == current_block_name or name in self._placed_blocks:
                continue
            # 只移除还在初始位置的未拾取 box
            self._remove_block_collision(name)
            self._removed_unpicked_blocks.append(name)
        if self._removed_unpicked_blocks:
            self.get_logger().info(
                f'Temporarily removed unpicked blocks from scene: '
                f'{self._removed_unpicked_blocks}')

    def _restore_placed_blocks(self):
        """恢复之前临时移除的已放置 box 碰撞体（含 yaw）"""
        for block_name in self._removed_placed_blocks:
            if block_name in self._executed_place_map:
                place_pose, yaw = self._executed_place_map[block_name]
            else:
                place_pose, yaw = self._get_place_pose(block_name)
            self._add_block_as_collision(block_name, place_pose, yaw=yaw)
        if self._removed_placed_blocks:
            self.get_logger().info(
                f'Restored placed blocks to scene: '
                f'{self._removed_placed_blocks}')
        self._removed_placed_blocks = []

    def _restore_all_temp_blocks(self):
        """恢复所有临时移除的碰撞体（已放置 + 未拾取）"""
        self._restore_placed_blocks()
        for block_name in self._removed_unpicked_blocks:
            pose = self._get_block_pose(block_name)
            # 未拾取 box 的 yaw 始终是 0（spawn 时无旋转）
            self._add_block_as_collision(block_name, pose, yaw=0.0)
        if self._removed_unpicked_blocks:
            self.get_logger().info(
                f'Restored unpicked blocks to scene: '
                f'{self._removed_unpicked_blocks}')
        self._removed_unpicked_blocks = []

    def _apply_attached_collision_object(self, aco):
        ps = PlanningScene()
        ps.is_diff = True
        ps.robot_state.is_diff = True
        ps.robot_state.attached_collision_objects.append(aco)
        self._apply_planning_scene(ps)

    def _apply_planning_scene(self, ps):
        req = ApplyPlanningScene.Request()
        req.scene = ps
        future = self._planning_scene_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)

    # ===== 吸盘绑定/解绑（服务调用）=====

    def _do_attach(self, block_name, block_pose):
        """Step 4+5: 先对齐box到吸盘位置，再调用suction/attach + MoveIt2 attached object

        流程：
        0. 安全检查：确保吸盘处于空闲状态（先detach残留绑定）
        1. 获取吸盘当前位置
        2. 用 SetEntityState 将 box 精确移动到吸盘正下方
           （使 box 顶部与吸盘齐平，避免 fixed joint 拉扯导致抽搐）
        3. 调用 /suction/attach 创建 fixed joint
        4. MoveIt2 更新 attached object
        5. 恢复已放置 box 碰撞体
        6. 延迟后进入 LIFT
        """
        # 0. 安全检查：先调用detach确保吸盘空闲（防止残留绑定导致"already attached"）
        detach_req = Trigger.Request()
        detach_future = self._suction_detach_client.call_async(detach_req)
        rclpy.spin_until_future_complete(self, detach_future, timeout_sec=3.0)
        if detach_future.result() and detach_future.result().success:
            self.get_logger().info('Pre-attach safety detach: suction cleared')

        # 1. 获取吸盘当前位置
        tip_pos = self._get_tip_position_base()
        if tip_pos is None:
            self.get_logger().warn(
                'Cannot get tip position for pre-attach alignment')
        else:
            # 2. 用 SetEntityState 将 box 移到吸盘正下方
            # box 中心 z = tip_z - BOX_HALF（box 顶部与吸盘齐平）
            box_z = tip_pos[2] - BOX_HALF
            new_state = EntityState()
            new_state.name = block_name
            new_state.pose.position.x = tip_pos[0]
            new_state.pose.position.y = tip_pos[1]
            new_state.pose.position.z = box_z
            new_state.pose.orientation.x = 0.0
            new_state.pose.orientation.y = 0.0
            new_state.pose.orientation.z = 0.0
            new_state.pose.orientation.w = 1.0
            new_state.reference_frame = 'world'
            new_state.twist = Twist()

            req_set = SetEntityState.Request()
            req_set.state = new_state
            future_set = self._gazebo_set_state_client.call_async(req_set)
            rclpy.spin_until_future_complete(
                self, future_set, timeout_sec=2.0)

            if future_set.result() is not None and future_set.result().success:
                self.get_logger().info(
                    f'Pre-aligned {block_name} to tip: '
                    f'({tip_pos[0]:.3f}, {tip_pos[1]:.3f}, {box_z:.3f})')
            else:
                self.get_logger().warn(
                    f'Failed to pre-align {block_name} before attach')

        # 3. 调用 /suction/attach 创建 fixed joint
        # 检查服务是否可用
        if not self._suction_attach_client.service_is_ready():
            self.get_logger().error(
                f'/suction/attach service not ready! '
                f'Available: {self._suction_attach_client.service_is_ready()}')
            # 等待服务可用
            self.get_logger().info('Waiting for /suction/attach service (10s)...')
            self._suction_attach_client.wait_for_service(timeout_sec=10.0)
            if not self._suction_attach_client.service_is_ready():
                self.get_logger().error(
                    '/suction/attach service still not available after 10s!')
                self._on_failure()
                return

        self.get_logger().info(f'Calling /suction/attach for {block_name}...')

        req = Trigger.Request()
        future = self._suction_attach_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=15.0)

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

        # 验证attached_model是否是当前block（仅警告，不中断流程）
        # pre-align 已将目标box移到吸盘正下方，正常情况下应该绑定正确
        if block_name not in result.message:
            self.get_logger().warn(
                f'Attached model may differ from expected {block_name}, '
                f'got: {result.message}. Continuing (pre-align ensures correct box).')

        # 4. MoveIt2更新attached object
        self._attach_block(block_name)

        # 5. 恢复之前临时移除的已放置 box 碰撞体
        self._restore_placed_blocks()

        # 6. 延迟1.0秒后进入LIFT，确保 Gazebo attach 稳定
        self._post_attach_timer = self.create_timer(
            1.0, self._delayed_lift_after_attach)

    def _delayed_lift_after_attach(self):
        """ATTACH 完成后延迟进入 LIFT"""
        if hasattr(self, '_post_attach_timer') and self._post_attach_timer:
            self.destroy_timer(self._post_attach_timer)
            self._post_attach_timer = None
        self.transition(self.LIFT)

    def _do_detach(self, block_name, place_pose, yaw=0.0):
        """Step 9+10: 先精确放置box，再停止吸盘跟随，再更新Planning Scene

        流程：
        1. SetEntityState 精确放置到目标位置（box仍被吸盘固定，先定位）
        2. 调用 /suction/detach → 停止跟随定时器 → box 恢复重力
        3. GetEntityState 验证放置位置
        4. 更新 Planning Scene
        5. 恢复所有临时移除的碰撞体
        """
        # 计算 yaw 对应的四元数（绕世界 Z 轴）
        half = yaw / 2.0
        qz = math.sin(half)
        qw = math.cos(half)

        # 1. 先用 SetEntityState 将箱子精确放置到目标位置
        # box 此时仍被吸盘固定，先定位到目标位置
        new_state = EntityState()
        new_state.name = block_name
        new_state.pose.position.x = place_pose[0]
        new_state.pose.position.y = place_pose[1]
        new_state.pose.position.z = place_pose[2]
        new_state.pose.orientation.x = 0.0
        new_state.pose.orientation.y = 0.0
        new_state.pose.orientation.z = qz
        new_state.pose.orientation.w = qw
        new_state.reference_frame = 'world'
        # twist=0: 确保放置到位时速度为零
        new_state.twist = Twist()

        req_set = SetEntityState.Request()
        req_set.state = new_state
        future_set = self._gazebo_set_state_client.call_async(req_set)
        rclpy.spin_until_future_complete(self, future_set, timeout_sec=2.0)

        if future_set.result() is not None and future_set.result().success:
            self.get_logger().info(
                f'Positioned {block_name} at ({place_pose[0]:.3f}, '
                f'{place_pose[1]:.3f}, {place_pose[2]:.3f}) yaw={yaw:.3f} via Gazebo')
        else:
            self.get_logger().warn(
                f'Failed to position {block_name} via Gazebo SetEntityState!')

        # 2. 调用 suction/detach 服务，停止跟随 → box 恢复重力
        self.get_logger().info(f'Calling /suction/detach for {block_name}...')
        req = Trigger.Request()
        future = self._suction_detach_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)

        result = future.result()
        if result is None:
            self.get_logger().error('suction/detach service call failed!')
        elif not result.success:
            self.get_logger().warn(f'suction/detach failed: {result.message}')
        else:
            self.get_logger().info(f'suction/detach success: {result.message}')

        # 2.5 detach后再次精确定位，防止物理碰撞导致box弹开
        # 紧密排列时box之间可能有微小重叠，detach后碰撞检测产生反弹力
        new_state2 = EntityState()
        new_state2.name = block_name
        new_state2.pose.position.x = place_pose[0]
        new_state2.pose.position.y = place_pose[1]
        new_state2.pose.position.z = place_pose[2]
        new_state2.pose.orientation.x = 0.0
        new_state2.pose.orientation.y = 0.0
        new_state2.pose.orientation.z = qz
        new_state2.pose.orientation.w = qw
        new_state2.reference_frame = 'world'
        new_state2.twist = Twist()

        req_set2 = SetEntityState.Request()
        req_set2.state = new_state2
        future_set2 = self._gazebo_set_state_client.call_async(req_set2)
        rclpy.spin_until_future_complete(self, future_set2, timeout_sec=2.0)

        if future_set2.result() is not None and future_set2.result().success:
            self.get_logger().info(
                f'Re-positioned {block_name} after detach at '
                f'({place_pose[0]:.3f}, {place_pose[1]:.3f}, {place_pose[2]:.3f}) '
                f'yaw={yaw:.3f}')
        else:
            self.get_logger().warn(
                f'Failed to re-position {block_name} after detach')

        # 3. 等待 ODE 接触约束和摩擦稳定后再验位。之前“立即验位=0误差”
        # 只验证了 teleport 结果，捕捉不到随后数百毫秒发生的滑移。
        time.sleep(PLACEMENT_SETTLE_SEC)
        settled = self._verify_gazebo_placement(block_name, place_pose)

        # 后续碰撞场景使用稳定后的 Gazebo 实测位姿，而不是 teleport 的命令
        # 位姿。这样当前块发生毫米级位移时，下一次运动规划不会仍把它放在
        # 旧位置，也不会掩盖真实接触状态。
        settled_pose = list(place_pose)
        if settled is not None:
            settled_pose[0] = settled[0]
            settled_pose[1] = settled[1]
            settled_pose[2] = settled[2]

        # 4. MoveIt2更新Planning Scene（含 yaw）
        self._detach_block(block_name, settled_pose, yaw=yaw)

        # 5. 恢复所有临时移除的碰撞体
        self._restore_all_temp_blocks()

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
            return None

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
        return (actual.x, actual.y, actual.z, max_err)

    # ===== MoveIt2 规划+执行 =====

    def _build_start_state(self):
        """构建空 start_state，让 MoveIt 使用内部当前状态

        不传关节值！MoveIt 执行完轨迹后会自动更新内部状态。
        传关节值会导致 /joint_states 与 MoveIt 内部状态不一致，
        特别是当 RRTstar 规划出超出 [-π,π] 范围的关节值时。
        """
        start_state = RobotState()
        start_state.is_diff = True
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
        goal_msg.planning_options.replan = False
        goal_msg.planning_options.replan_attempts = 0
        goal_msg.planning_options.replan_delay = 0.0

        send_future = self._move_group_client.send_goal_async(
            goal_msg, feedback_callback=self._feedback_callback)
        send_future.add_done_callback(self._goal_response_callback)

    def _go_home_then_pose(self, x, y, z):
        """先回 HOME 关节位姿，再 OMPL 规划到目标位姿

        用于 PRE_GRASP Cartesian fallback：先回到安全 HOME 位姿，
        再从 HOME 规划到目标，避免从当前位置直接 OMPL 产生不安全路径。
        """
        # 保存第二步的目标
        self._pending_pose_target = (x, y, z)

        # 第一步：回 HOME
        self.get_logger().info('Step 1/2: Going to HOME first')
        self._plan_and_execute_joints(HOME_JOINTS)

    def _plan_and_execute_pose(self, x, y, z, fast_mode=False):
        """规划并执行笛卡尔位姿目标（OMPL RRTstar）

        fast_mode: True 时使用 RRTConnect + 短时间，用于 Cartesian fallback
        """
        if self._executing:
            self.get_logger().warn('Still executing, waiting...')
            return

        # 根据 IK_TARGET_LINK 决定 z 偏移
        if IK_TARGET_LINK == 'ee_link':
            target_z = z + EE_TO_TIP_OFFSET
        else:
            target_z = z

        if fast_mode:
            planner_id = 'RRTConnectkConfigDefault'
            planning_time = 3.0
            planning_attempts = 5
        else:
            planner_id = PRE_GRASP_PLANNER_ID
            planning_time = PRE_GRASP_PLANNING_TIME
            planning_attempts = PRE_GRASP_PLANNING_ATTEMPTS

        self._executing = True
        self.get_logger().info(
            f'Planning OMPL pose goal: tip=({x:.3f},{y:.3f},{target_z:.3f}) '
            f'planner={planner_id} fast_mode={fast_mode}')

        goal_msg = MoveGroup.Goal()
        goal_msg.request = MotionPlanRequest()
        goal_msg.request.group_name = 'manipulator'
        goal_msg.request.planner_id = planner_id
        goal_msg.request.num_planning_attempts = planning_attempts
        goal_msg.request.allowed_planning_time = planning_time
        goal_msg.request.max_velocity_scaling_factor = MAX_VELOCITY_SCALE
        goal_msg.request.max_acceleration_scaling_factor = MAX_ACCELERATION_SCALE
        goal_msg.request.start_state = self._build_start_state()

        constraints = Constraints()

        # 位置约束（放宽到10mm容差，提高RRTstar规划成功率）
        pc = PositionConstraint()
        pc.header.frame_id = 'base_link'
        pc.link_name = IK_TARGET_LINK
        pc.target_point_offset.x = 0.0
        pc.target_point_offset.y = 0.0
        pc.target_point_offset.z = 0.0
        pc.constraint_region = BoundingVolume()
        box = SolidPrimitive()
        box.type = SolidPrimitive.BOX
        box.dimensions = [0.01, 0.01, 0.01]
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

        # 朝向约束（严格限制，防止多余旋转）
        oc = OrientationConstraint()
        oc.header.frame_id = 'base_link'
        oc.link_name = IK_TARGET_LINK
        oc.orientation = Quaternion(
            x=EE_ORIENTATION_DOWN[0], y=EE_ORIENTATION_DOWN[1],
            z=EE_ORIENTATION_DOWN[2], w=EE_ORIENTATION_DOWN[3])
        oc.absolute_x_axis_tolerance = 0.05   # 约3°
        oc.absolute_y_axis_tolerance = 0.05   # 约3°
        oc.absolute_z_axis_tolerance = 0.10   # 约6°
        oc.weight = 1.0
        constraints.orientation_constraints.append(oc)

        # wrist3 关节约束：防止 IK 在等效解之间跳变
        # 暂时禁用，先确认基本流程正确
        # cur_w3 = self.current_joint_positions.get('wrist3_joint', None)
        # if cur_w3 is not None:
        #     jc = JointConstraint()
        #     jc.joint_name = 'wrist3_joint'
        #     jc.position = self._wrap_to_pi(cur_w3)
        #     jc.tolerance_above = 0.35
        #     jc.tolerance_below = 0.35
        #     jc.weight = 0.5
        #     constraints.joint_constraints.append(jc)

        goal_msg.request.goal_constraints.append(constraints)

        goal_msg.planning_options = PlanningOptions()
        goal_msg.planning_options.plan_only = False
        goal_msg.planning_options.replan = False
        goal_msg.planning_options.replan_attempts = 0
        goal_msg.planning_options.replan_delay = 0.0

        send_future = self._move_group_client.send_goal_async(
            goal_msg, feedback_callback=self._feedback_callback)
        send_future.add_done_callback(self._goal_response_callback)

    def _make_tip_pose(self, x, y, z, yaw=0.0):
        """统一创建 suction_tip_link 目标位姿（用于 Cartesian waypoint）

        如果 IK_TARGET_LINK == 'ee_link'，需要补偿 EE_TO_TIP_OFFSET。
        如果 IK_TARGET_LINK == 'suction_tip_link'，z 直接就是目标值。
        yaw: 绕世界 Z 轴的旋转弧度（0 或 π/2）。吸盘本身是旋转对称的，
            通过 wrist3_joint 实现 yaw 旋转。EE_ORIENTATION_DOWN 表示
            "tool0 朝下"，再叠加绕 Z 轴的 yaw 旋转。
        """
        pose = Pose()
        pose.position.x = x
        pose.position.y = y
        if IK_TARGET_LINK == 'ee_link':
            pose.position.z = z + EE_TO_TIP_OFFSET
        else:
            pose.position.z = z

        if abs(yaw) < 1e-6:
            # 无旋转：直接使用朝下姿态
            pose.orientation = Quaternion(
                x=EE_ORIENTATION_DOWN[0], y=EE_ORIENTATION_DOWN[1],
                z=EE_ORIENTATION_DOWN[2], w=EE_ORIENTATION_DOWN[3])
        else:
            # 在朝下姿态基础上叠加绕世界 Z 轴的 yaw 旋转
            # 朝下四元数 q_down + yaw 四元数 q_yaw（绕 Z 轴）
            # 组合：q = q_yaw * q_down（世界坐标系下先应用 q_down，再旋转 yaw）
            qx, qy, qz, qw = EE_ORIENTATION_DOWN
            # yaw 绕 Z 轴的四元数
            half = yaw / 2.0
            yz = math.sin(half)
            yw = math.cos(half)
            # 四元数乘法 q = q_yaw * q_down
            # q_yaw = (0, 0, yz, yw), q_down = (qx, qy, qz, qw)
            # 标准乘法 (a1,a2,a3,a4) * (b1,b2,b3,b4):
            #   r1 = a4*b1 + a1*b4 + a2*b3 - a3*b2
            #   r2 = a4*b2 - a1*b3 + a2*b4 + a3*b1
            #   r3 = a4*b3 + a1*b2 - a2*b1 + a3*b4
            #   r4 = a4*b4 - a1*b1 - a2*b2 - a3*b3
            # 代入 a=(0,0,yz,yw), b=(qx,qy,qz,qw):
            pose.orientation = Quaternion(
                x=yw*qx - yz*qy,
                y=yw*qy + yz*qx,
                z=yw*qz + yz*qw,
                w=yw*qw - yz*qz)
        return pose

    def _get_tip_position_base(self):
        """通过 TF 查询 suction_tip_link 在 base_link 下的位置"""
        try:
            t = self.tf_buffer.lookup_transform(
                'base_link', 'suction_tip_link', rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.5))
            return (t.transform.translation.x,
                    t.transform.translation.y,
                    t.transform.translation.z)
        except TransformException:
            return None

    def _wrap_to_pi(self, angle):
        """将角度归一化到 [-pi, pi]"""
        return math.atan2(math.sin(angle), math.cos(angle))

    def _go_to_pre_grasp(self, block_pose):
        """PRE_GRASP 阶段：第一块用 RRTstar，后续用 Cartesian 安全过渡"""
        target_x, target_y = block_pose[0], block_pose[1]

        if not self._ompl_pregrasp_used:
            # 第一块物料的 PRE_GRASP 使用 OMPL；只有运动真正成功后才在
            # _on_success 中置位。首块内部重试或换一个首选物料时仍使用
            # OMPL，不能在一次失败的“尝试”后误切到 Cartesian。
            self.get_logger().info(
                f'PRE_GRASP first attempt: using {PRE_GRASP_PLANNER_ID}')
            self._plan_and_execute_pose(target_x, target_y, PRE_GRASP_Z)
            return

        # 第二块及以后：优先 Cartesian 多 waypoint 安全过渡
        tip_pos = self._get_tip_position_base()
        if tip_pos is None:
            self.get_logger().error(
                'Cannot get tip position for Cartesian PRE_GRASP; '
                'OMPL/HOME fallback is disabled after the first block')
            self._on_failure()
            return

        cur_x, cur_y, cur_z = tip_pos
        self.get_logger().info(
            f'PRE_GRASP block {self.block_index}: Cartesian safe transit '
            f'from ({cur_x:.3f},{cur_y:.3f},{cur_z:.3f}) '
            f'to ({target_x:.3f},{target_y:.3f},{PRE_GRASP_Z:.3f}) '
            f'safe_z={SAFE_TRANSIT_Z:.3f} jump_thresh=transit')

        waypoints = []
        # 如果当前低于安全高度，先升到安全高度
        if cur_z < SAFE_TRANSIT_Z - 0.01:
            waypoints.append(self._make_tip_pose(cur_x, cur_y, SAFE_TRANSIT_Z))
        # 后续抓取也走与 PRE_PLACE 相同的安全走廊，避免从上一次放置/失败
        # 位姿斜穿 IK 不连续区。全程仍是 Cartesian。
        if abs(cur_x - CLEAR_VIEW_X) > 0.01:
            waypoints.append(
                self._make_tip_pose(CLEAR_VIEW_X, cur_y, SAFE_TRANSIT_Z))
        if abs(cur_y - CLEAR_VIEW_Y) > 0.01:
            waypoints.append(
                self._make_tip_pose(
                    CLEAR_VIEW_X, CLEAR_VIEW_Y, SAFE_TRANSIT_Z))
        # 从走廊移动到目标上方
        waypoints.append(self._make_tip_pose(target_x, target_y, SAFE_TRANSIT_Z))
        # 下降到 PRE_GRASP 高度
        waypoints.append(self._make_tip_pose(target_x, target_y, PRE_GRASP_Z))

        self._plan_and_execute_cartesian_waypoints(waypoints)

    def _go_to_clear_place_view(self):
        """Cartesian 移到取料区上方，使码放区域在相机中无遮挡。"""
        tip_pos = self._get_tip_position_base()
        if tip_pos is None:
            self.get_logger().error(
                'Cannot get tip position for CLEAR_PLACE_VIEW')
            self._on_failure()
            return
        cur_x, cur_y, cur_z = tip_pos
        waypoints = []
        if cur_z < SAFE_TRANSIT_Z - 0.01:
            waypoints.append(
                self._make_tip_pose(cur_x, cur_y, SAFE_TRANSIT_Z))
        waypoints.append(
            self._make_tip_pose(CLEAR_VIEW_X, CLEAR_VIEW_Y, SAFE_TRANSIT_Z))
        self.get_logger().info(
            f'CLEAR_PLACE_VIEW: Cartesian transit from '
            f'({cur_x:.3f},{cur_y:.3f},{cur_z:.3f}) to pick-area clear '
            f'point ({CLEAR_VIEW_X:.3f},{CLEAR_VIEW_Y:.3f},'
            f'{SAFE_TRANSIT_Z:.3f}) before RGB-D capture')
        self._plan_and_execute_cartesian_waypoints(waypoints)

    def _go_to_pre_place(self, place_pose, yaw=0.0):
        """PRE_PLACE 阶段：使用安全高度过渡，避免碰撞未拾取的 box

        LIFT 后 tip 在 LIFT_Z (0.18m)，需要水平移动到 place 位置。
        直接水平移动可能穿过未拾取 box 的区域，导致碰撞。
        使用 SAFE_TRANSIT_Z 安全高度过渡。
        过渡段保持 yaw=0（刚拾取姿态），下降到 PRE_PLACE 时切换为 place_yaw，
        避免在过渡段旋转引发 IK 失败。
        """
        target_x, target_y = place_pose[0], place_pose[1]

        tip_pos = self._get_tip_position_base()
        if tip_pos is None:
            self.get_logger().warn(
                'Cannot get tip position, direct Cartesian for PRE_PLACE')
            self._plan_and_execute_cartesian(
                target_x, target_y, PRE_PLACE_Z, yaw=yaw)
            return

        cur_x, cur_y, cur_z = tip_pos
        self.get_logger().info(
            f'PRE_PLACE: Cartesian safe transit '
            f'from ({cur_x:.3f},{cur_y:.3f},{cur_z:.3f}) '
            f'to ({target_x:.3f},{target_y:.3f},{PRE_PLACE_Z:.3f}) '
            f'safe_z={SAFE_TRANSIT_Z:.3f} yaw={yaw:.3f}')

        waypoints = []
        # 如果当前低于安全高度，先升到安全高度（yaw=0，刚拾取状态）
        if cur_z < SAFE_TRANSIT_Z - 0.01:
            waypoints.append(self._make_tip_pose(cur_x, cur_y, SAFE_TRANSIT_Z))
        # 先走取放区之间的安全 Cartesian 走廊。直接从随机取料点斜穿
        # 到码放点会在 x≈0.35、y≈-0.12 附近进入该机械臂构型的 IK
        # 不连续区（box_1→(0.40,0.09) 实测只能完成 43.1%）。先沿 X
        # 到 x=0.45，再沿 Y 到 y=-0.10，可保持同一 IK 分支。
        if abs(cur_x - CLEAR_VIEW_X) > 0.01:
            waypoints.append(
                self._make_tip_pose(CLEAR_VIEW_X, cur_y, SAFE_TRANSIT_Z))
        if abs(cur_y - CLEAR_VIEW_Y) > 0.01:
            waypoints.append(
                self._make_tip_pose(
                    CLEAR_VIEW_X, CLEAR_VIEW_Y, SAFE_TRANSIT_Z))
        # 从安全走廊移动到目标上方（yaw=0，避免在过渡段旋转）
        waypoints.append(self._make_tip_pose(target_x, target_y, SAFE_TRANSIT_Z))
        # 下降到 PRE_PLACE 高度，并在此步切换到 place_yaw
        waypoints.append(self._make_tip_pose(target_x, target_y, PRE_PLACE_Z, yaw=yaw))

        self._plan_and_execute_cartesian_waypoints(waypoints)

    def _go_to_retreat(self, place_pose, yaw=0.0):
        """RETREAT 阶段：从 PLACE_Z 上升到安全高度

        DETACH 后 box 已放下，机械臂需要退回。
        直接升到 SAFE_TRANSIT_Z，为下一轮 PRE_GRASP 做准备。
        上升时保持 place_yaw，避免姿态突变（box 已 detach，无碰撞风险）。
        下一轮 PRE_GRASP 的第一个 waypoint 会重置 yaw=0。
        """
        target_x, target_y = place_pose[0], place_pose[1]

        tip_pos = self._get_tip_position_base()
        if tip_pos is None:
            self.get_logger().warn(
                'Cannot get tip position, direct Cartesian for RETREAT')
            self._plan_and_execute_cartesian(
                target_x, target_y, SAFE_TRANSIT_Z, yaw=yaw)
            return

        cur_x, cur_y, cur_z = tip_pos
        self.get_logger().info(
            f'RETREAT: Cartesian safe transit '
            f'from ({cur_x:.3f},{cur_y:.3f},{cur_z:.3f}) '
            f'to ({cur_x:.3f},{cur_y:.3f},{SAFE_TRANSIT_Z:.3f}) yaw={yaw:.3f}')

        # 只上升，不水平移动（避免碰撞已放置的 box）
        waypoints = []
        waypoints.append(self._make_tip_pose(cur_x, cur_y, SAFE_TRANSIT_Z, yaw=yaw))

        self._plan_and_execute_cartesian_waypoints(waypoints)

    def _plan_and_execute_cartesian(self, x, y, z, yaw=0.0):
        """计算并执行笛卡尔直线轨迹（单 waypoint 便捷方法）"""
        self._plan_and_execute_cartesian_waypoints(
            [self._make_tip_pose(x, y, z, yaw=yaw)])

    def _plan_and_execute_cartesian_waypoints(self, waypoints):
        """计算并执行笛卡尔多 waypoint 轨迹"""
        if self._executing:
            self.get_logger().warn('Still executing, waiting...')
            return

        # 记录最后一个 waypoint 用于 TCP 到位检查
        last_wp = waypoints[-1]
        self._last_tip_target = (
            last_wp.position.x, last_wp.position.y,
            last_wp.position.z, self.current_state)

        self._executing = True
        self._current_waypoints = waypoints  # 保存用于调试
        self._current_cartesian_start_state = self._build_start_state()
        self._current_cartesian_start_tip = self._get_tip_position_base()

        # 根据当前状态选择 jump_threshold
        jump_thresh = self._get_jump_threshold()

        self.get_logger().info(
            f'Computing Cartesian path: {len(waypoints)} waypoints, '
            f'final=({last_wp.position.x:.3f},'
            f'{last_wp.position.y:.3f},{last_wp.position.z:.3f}) '
            f'state={self.current_state} '
            f'jump_threshold={jump_thresh}, '
            f'start_joints=['
            f'{", ".join(f"{j:.4f}" for j in self._get_current_joints())}]')

        req = self._make_cartesian_request(
            self._current_cartesian_start_state, waypoints,
            avoid_collisions=True, jump_threshold=jump_thresh)

        future = self._cartesian_path_client.call_async(req)
        future.add_done_callback(self._on_cartesian_path_computed)

    def _make_cartesian_request(
            self, start_state, waypoints, *, avoid_collisions,
            jump_threshold):
        """Build a Cartesian request shared by execution and dry-run tests."""
        req = GetCartesianPath.Request()
        req.start_state = copy.deepcopy(start_state)
        req.group_name = 'manipulator'
        req.link_name = IK_TARGET_LINK
        req.waypoints = copy.deepcopy(waypoints)
        req.max_step = CARTESIAN_MAX_STEP
        req.jump_threshold = jump_threshold
        req.avoid_collisions = avoid_collisions
        return req

    def _trajectory_end_state(self, solution):
        """Convert the last trajectory point into a RobotState for dry-run chaining."""
        trajectory = solution.joint_trajectory
        if not trajectory.points:
            return None
        state = RobotState()
        state.is_diff = True
        state.joint_state.name = list(trajectory.joint_names)
        state.joint_state.position = list(trajectory.points[-1].positions)
        return state

    def _finish_cartesian_fraction_failure(self):
        """Resume the original safe failure handling after dry-run diagnostics."""
        self._cartesian_diagnostic_active = False
        self._executing = False
        # 同一起始构型和 waypoint 的 PRE_PLACE fraction 是确定性的；
        # 多 SKU 模式重复三次只会得到相同结果并让已吸附物料悬停。
        if self._multi_sku and self.current_state == self.PRE_PLACE:
            self._retry_count = self._max_retries - 1
        if self.current_state in NO_OMPL_FALLBACK_STATES:
            self.get_logger().error(
                f'State {self.current_state} does not allow OMPL fallback!')
            self._on_failure()
        else:
            self._fallback_to_ompl()

    def _start_cartesian_failure_diagnostics(self, original_fraction):
        """Classify collision, jump and continuous-IK causes without execution."""
        if self._cartesian_diagnostic_active:
            self._finish_cartesian_fraction_failure()
            return

        self._cartesian_diagnostic_active = True
        context = {
            'state': self.current_state,
            'original_fraction': float(original_fraction),
            'start_state': copy.deepcopy(self._current_cartesian_start_state),
            'waypoints': copy.deepcopy(self._current_waypoints),
            'variants': {},
            'pending': 3,
            'segment_index': 0,
            'segment_start_state': copy.deepcopy(
                self._current_cartesian_start_state),
            'segment_results': [],
        }
        self._cartesian_diagnostic_context = context
        start_tip = self._current_cartesian_start_tip
        start_tip_text = (
            f'({start_tip[0]:.3f},{start_tip[1]:.3f},{start_tip[2]:.3f})'
            if start_tip is not None else 'unknown')
        joints = self._get_current_joints()
        waypoint_text = '; '.join(
            f'w{i}=({p.position.x:.3f},{p.position.y:.3f},'
            f'{p.position.z:.3f})'
            for i, p in enumerate(context['waypoints']))
        self.get_logger().warn(
            '[Cartesian诊断] 开始约束对照（仅规划、不执行）: '
            f'state={context["state"]}, original={original_fraction:.6f}, '
            f'start_tip={start_tip_text}, '
            f'start_joints=[{", ".join(f"{j:.4f}" for j in joints)}], '
            f'{waypoint_text}')

        variants = (
            ('collision_off', False, CARTESIAN_JUMP_THRESH),
            ('jump_off', True, 0.0),
            ('collision_and_jump_off', False, 0.0),
        )
        for name, avoid_collisions, jump_threshold in variants:
            req = self._make_cartesian_request(
                context['start_state'], context['waypoints'],
                avoid_collisions=avoid_collisions,
                jump_threshold=jump_threshold)
            future = self._cartesian_path_client.call_async(req)
            future.add_done_callback(
                lambda f, variant=name:
                self._on_cartesian_diagnostic_variant(f, variant))

    def _on_cartesian_diagnostic_variant(self, future, variant):
        context = getattr(self, '_cartesian_diagnostic_context', None)
        if not self._cartesian_diagnostic_active or context is None:
            return
        result = future.result()
        fraction = -1.0 if result is None else float(result.fraction)
        points = (0 if result is None else
                  len(result.solution.joint_trajectory.points))
        context['variants'][variant] = fraction
        context['pending'] -= 1
        self.get_logger().warn(
            f'[Cartesian诊断] variant={variant}: '
            f'fraction={fraction:.6f}, points={points}')
        if context['pending'] == 0:
            self._run_next_cartesian_diagnostic_segment()

    def _run_next_cartesian_diagnostic_segment(self):
        context = self._cartesian_diagnostic_context
        index = context['segment_index']
        if index >= len(context['waypoints']):
            self._finish_cartesian_diagnostics()
            return
        req = self._make_cartesian_request(
            context['segment_start_state'], [context['waypoints'][index]],
            avoid_collisions=True,
            jump_threshold=CARTESIAN_JUMP_THRESH)
        future = self._cartesian_path_client.call_async(req)
        future.add_done_callback(
            lambda f, segment_index=index:
            self._on_cartesian_diagnostic_segment(f, segment_index))

    def _on_cartesian_diagnostic_segment(self, future, segment_index):
        context = getattr(self, '_cartesian_diagnostic_context', None)
        if not self._cartesian_diagnostic_active or context is None:
            return
        result = future.result()
        fraction = -1.0 if result is None else float(result.fraction)
        points = (0 if result is None else
                  len(result.solution.joint_trajectory.points))
        context['segment_results'].append((segment_index, fraction, points))
        self.get_logger().warn(
            f'[Cartesian诊断] segment=w{segment_index}: '
            f'fraction={fraction:.6f}, points={points}, collisions=on, jump=on')

        if result is not None and fraction >= 0.999:
            end_state = self._trajectory_end_state(result.solution)
            if end_state is not None:
                context['segment_start_state'] = end_state
                context['segment_index'] += 1
                self._run_next_cartesian_diagnostic_segment()
                return
        self._finish_cartesian_diagnostics()

    def _finish_cartesian_diagnostics(self):
        context = self._cartesian_diagnostic_context
        original = context['original_fraction']
        collision_off = context['variants'].get('collision_off', -1.0)
        jump_off = context['variants'].get('jump_off', -1.0)
        all_off = context['variants'].get('collision_and_jump_off', -1.0)
        eps = 0.01
        if collision_off > original + eps:
            cause = 'COLLISION_CONSTRAINT'
        elif jump_off > original + eps:
            cause = 'JOINT_JUMP_THRESHOLD'
        elif all_off > max(original, collision_off, jump_off) + eps:
            cause = 'COLLISION_AND_JUMP_COMBINED'
        else:
            cause = 'CONTINUOUS_IK_OR_KINEMATIC_BRANCH'
        failed_segments = [
            f'w{i}({fraction:.3f})'
            for i, fraction, _ in context['segment_results']
            if fraction < 0.999]
        failed_text = ','.join(failed_segments) if failed_segments else 'none'
        self.get_logger().error(
            '[Cartesian诊断结论] '
            f'state={context["state"]}, cause={cause}, '
            f'original={original:.6f}, collision_off={collision_off:.6f}, '
            f'jump_off={jump_off:.6f}, all_off={all_off:.6f}, '
            f'first_failed_segment={failed_text}')
        # 无论默认路线受 IK、碰撞还是 jump 哪项约束限制，替代路线都继续
        # 保持三项约束开启；因此只有真正安全且完整的路线才可能被执行。
        if context['state'] in [self.PRE_GRASP, self.PRE_PLACE]:
            self._start_cartesian_route_search()
        else:
            self._finish_cartesian_fraction_failure()

    def _cartesian_route_candidates(self):
        """Return alternative collision-checked Cartesian corridors."""
        context = self._cartesian_diagnostic_context
        start_tip = self._current_cartesian_start_tip
        if start_tip is None or not context['waypoints']:
            return []
        cur_x, cur_y, cur_z = start_tip
        final_pose = copy.deepcopy(context['waypoints'][-1])
        target_x = final_pose.position.x
        target_y = final_pose.position.y

        def pose(x, y, z):
            return self._make_tip_pose(x, y, z)

        def with_raise(safe_z):
            points = []
            if cur_z < safe_z - 0.01:
                points.append(pose(cur_x, cur_y, safe_z))
            return points

        routes = []
        # 最短的安全高度对角线通常比固定 clear-view 折线更容易保持当前
        # 肘/腕 IK 分支；碰撞检测仍开启，因此不会以安全性换成功率。
        points = with_raise(SAFE_TRANSIT_Z)
        points.extend([
            pose(target_x, target_y, SAFE_TRANSIT_Z),
            copy.deepcopy(final_pose),
        ])
        routes.append(('direct_at_safe_z', points))

        # 改变水平移动次序，绕开默认 X→Y 走廊上的局部奇异区。
        points = with_raise(SAFE_TRANSIT_Z)
        points.extend([
            pose(cur_x, CLEAR_VIEW_Y, SAFE_TRANSIT_Z),
            pose(target_x, CLEAR_VIEW_Y, SAFE_TRANSIT_Z),
            pose(target_x, target_y, SAFE_TRANSIT_Z),
            copy.deepcopy(final_pose),
        ])
        routes.append(('y_then_x_corridor', points))

        points = with_raise(SAFE_TRANSIT_Z)
        points.extend([
            pose(cur_x, target_y, SAFE_TRANSIT_Z),
            pose(target_x, target_y, SAFE_TRANSIT_Z),
            copy.deepcopy(final_pose),
        ])
        routes.append(('target_y_then_x', points))

        # safe_z 本身也可能靠近奇异区；额外测试较低和较高两条水平面。
        for safe_z, name in ((LIFT_Z, 'direct_at_lift_z'),
                             (SAFE_TRANSIT_Z + 0.03, 'direct_at_high_z')):
            points = with_raise(safe_z)
            points.extend([
                pose(target_x, target_y, safe_z),
                copy.deepcopy(final_pose),
            ])
            routes.append((name, points))
        return routes

    def _start_cartesian_route_search(self):
        """Dry-run alternative Cartesian routes before abandoning the block."""
        context = self._cartesian_diagnostic_context
        context['route_candidates'] = self._cartesian_route_candidates()
        context['route_index'] = 0
        self.get_logger().warn(
            '[Cartesian路线恢复] 默认路径受当前IK分支限制；开始测试 '
            f'{len(context["route_candidates"])} 条替代Cartesian路线，'
            '要求 collisions=on 且 fraction=100%')
        self._run_next_cartesian_route_candidate()

    def _run_next_cartesian_route_candidate(self):
        context = self._cartesian_diagnostic_context
        index = context['route_index']
        if index >= len(context.get('route_candidates', [])):
            self.get_logger().error(
                '[Cartesian路线恢复] 所有替代路线均未完整通过，执行安全恢复')
            self._finish_cartesian_fraction_failure()
            return
        name, waypoints = context['route_candidates'][index]
        req = self._make_cartesian_request(
            context['start_state'], waypoints,
            avoid_collisions=True,
            jump_threshold=CARTESIAN_JUMP_THRESH)
        future = self._cartesian_path_client.call_async(req)
        future.add_done_callback(
            lambda f, route_name=name, route_waypoints=waypoints:
            self._on_cartesian_route_candidate(
                f, route_name, route_waypoints))

    def _on_cartesian_route_candidate(self, future, route_name, waypoints):
        context = getattr(self, '_cartesian_diagnostic_context', None)
        if not self._cartesian_diagnostic_active or context is None:
            return
        result = future.result()
        fraction = -1.0 if result is None else float(result.fraction)
        points = (0 if result is None else
                  len(result.solution.joint_trajectory.points))
        max_jump = 0.0
        if result is not None:
            trajectory_points = result.solution.joint_trajectory.points
            for before, after in zip(
                    trajectory_points[:-1], trajectory_points[1:]):
                if before.positions and after.positions:
                    max_jump = max(
                        max_jump,
                        max(abs(a - b) for a, b in zip(
                            after.positions, before.positions)))
        self.get_logger().warn(
            f'[Cartesian路线恢复] route={route_name}: '
            f'fraction={fraction:.6f}, points={points}, '
            f'max_adjacent_joint_jump={max_jump:.4f}rad')
        if (result is not None and fraction >= 0.999
                and max_jump <= 0.5):
            self.get_logger().warn(
                f'[Cartesian路线恢复] 选择 route={route_name}；'
                '该轨迹已在当前关节状态、附着物和碰撞场景下完整预检')
            self._current_waypoints = copy.deepcopy(waypoints)
            self._cartesian_diagnostic_active = False
            self._execute_cartesian_solution(result.solution)
            return
        context['route_index'] += 1
        self._run_next_cartesian_route_candidate()

    def _execute_cartesian_solution(self, solution):
        """Execute a Cartesian solution already accepted by dry-run checks."""
        goal = ExecuteTrajectory.Goal()
        goal.trajectory = solution
        send_future = self._execute_trajectory_client.send_goal_async(
            goal, feedback_callback=self._execute_feedback_callback)
        send_future.add_done_callback(self._execute_goal_response_callback)

    def _get_required_fraction(self):
        """根据当前状态返回笛卡尔路径最低fraction"""
        state = self.current_state
        if state in [self.GRASP, self.PLACE]:
            return CARTESIAN_MIN_FRACTION_CONTACT
        elif state in [self.LIFT, self.PRE_PLACE, self.RETREAT]:
            return CARTESIAN_MIN_FRACTION_ATTACHED
        elif state == self.PRE_GRASP and self.block_index > 0:
            return CARTESIAN_MIN_FRACTION_PRE_GRASP_TRANSIT
        elif state == self.CLEAR_PLACE_VIEW:
            # 该状态只负责让机械臂离开码放区后拍照，不要求严格抵达
            # 名义观察点。对于最不利的 y=0.36 起点，70% 轨迹也会到达
            # y<0.04，已经越过 PLACE_AREA 的 y=0.06 下边界。
            return CARTESIAN_MIN_FRACTION_CLEAR_VIEW
        else:
            return CARTESIAN_MIN_FRACTION_NORMAL

    def _get_jump_threshold(self):
        """返回 jump_threshold（统一值）"""
        return CARTESIAN_JUMP_THRESH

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

        # 调试：输出起始状态和第一个 waypoint 的差异
        if fraction < 0.5 and num_points <= 1:
            start_joints = self._get_current_joints()
            wp0 = self._current_waypoints[0] if self._current_waypoints else None
            wp0_str = (f'({wp0.position.x:.3f},{wp0.position.y:.3f},{wp0.position.z:.3f})'
                       if wp0 else 'N/A')
            self.get_logger().warn(
                f'Cartesian path near-zero: fraction={fraction:.4f}, '
                f'points={num_points}, error_code={result.error_code.val}, '
                f'start_joints=[{", ".join(f"{j:.3f}" for j in start_joints)}], '
                f'waypoint0={wp0_str}')

        self.get_logger().info(
            f'{self.current_state} Cartesian path: {fraction*100:.1f}% achieved '
            f'(need {required*100:.1f}%), {num_points} points')

        if fraction < required:
            self.get_logger().warn(
                f'{self.current_state} Cartesian path only {fraction*100:.1f}% '
                f'(need {required*100:.1f}%)')
            if self._cartesian_failure_diagnostics:
                self._start_cartesian_failure_diagnostics(fraction)
            else:
                self._finish_cartesian_fraction_failure()
            return

        # 关节空间跳变检测：检查相邻点之间是否有异常大的关节角度变化
        # 这是防止 Cartesian 路径在奇异点附近产生剧烈关节运动的关键检查
        # 只对水平过渡阶段检测（垂直运动关节变化较大是正常的）
        if num_points > 1 and self.current_state in [
                self.PRE_GRASP, self.PRE_PLACE]:
            traj = result.solution.joint_trajectory
            max_joint_jump = 0.0
            max_jump_joint = -1
            max_jump_point = -1
            for i in range(1, len(traj.points)):
                for j in range(len(traj.points[i].positions)):
                    jump = abs(traj.points[i].positions[j] -
                               traj.points[i-1].positions[j])
                    if jump > max_joint_jump:
                        max_joint_jump = jump
                        max_jump_joint = j
                        max_jump_point = i
            if max_joint_jump > 0.5:  # 相邻点关节跳变超过0.5弧度（约29°）
                self.get_logger().error(
                    f'Cartesian path has dangerous joint jump: '
                    f'{max_joint_jump:.3f}rad at joint {max_jump_joint} '
                    f'point {max_jump_point}/{num_points}, rejecting!')
                self._executing = False
                if self.current_state in NO_OMPL_FALLBACK_STATES:
                    self._on_failure()
                else:
                    self._fallback_to_ompl()
                return

        self._execute_cartesian_solution(result.solution)

    def _fallback_to_ompl(self):
        """笛卡尔路径失败时回退到OMPL规划

        GRASP/PLACE 禁止 fallback（必须直线运动）。
        PRE_GRASP: 先回 HOME 再规划，避免从当前位置直接规划产生不安全路径。
        LIFT/PRE_PLACE/RETREAT: 直接 OMPL 规划到目标。
        """
        state = self.current_state
        block_name = self._block_names[self.block_index]
        block_pose = self._get_block_pose(block_name)
        place_pose, _ = self._get_place_pose(block_name)

        if state == self.PRE_GRASP:
            self.get_logger().error(
                'PRE_GRASP OMPL/HOME fallback is disabled; only block 0 '
                'may use OMPL explicitly')
            self._on_failure()
        elif state == self.LIFT:
            self._plan_and_execute_pose(
                block_pose[0], block_pose[1], LIFT_Z, fast_mode=True)
        elif state == self.PRE_PLACE:
            # OMPL fallback 不传 yaw（朝向约束固定 EE_ORIENTATION_DOWN），
            # yaw 切换由 PLACE 阶段的 Cartesian waypoint 处理
            self._plan_and_execute_pose(
                place_pose[0], place_pose[1], PRE_PLACE_Z, fast_mode=True)
        elif state == self.RETREAT:
            # RETREAT: 上升到安全高度
            tip_pos = self._get_tip_position_base()
            if tip_pos:
                self._plan_and_execute_pose(
                    tip_pos[0], tip_pos[1], SAFE_TRANSIT_Z, fast_mode=True)
            else:
                self.get_logger().error(
                    'Cannot get tip position for RETREAT OMPL fallback')
                self._on_failure()
        else:
            self.get_logger().error(
                f'OMPL fallback is forbidden for {state} in palletizing task')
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

            # # LIFT 执行失败时直接 OMPL fallback，不重复 Cartesian
            # # error=-4 通常是控制器状态不同步，重复 Cartesian 也会失败
            # if self.current_state == self.LIFT:
            #     self.get_logger().info(
            #         'LIFT execution failed, trying OMPL fallback')
            #     self._executing = False
            #     self._fallback_to_ompl()
            #     return
            # 抓取后禁止 OMPL fallback，避免规划到图二那种大幅换解构型
            if self.current_state in NO_OMPL_FALLBACK_STATES:
                self.get_logger().error(
                    f'{self.current_state} execution failed, '
                    f'OMPL fallback is forbidden while attached/contact.'
                )
                self._on_failure()
                return
            # self._on_failure()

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
                if self._multi_sku:
                    # 动态联合规划下一 pick，再进入其 PRE_GRASP；到位后
                    # 拍摄码放区并让 VLM 选择几何 Top-K 候选。
                    if self._prepare_next_pick():
                        self.transition(self.PRE_GRASP)
                else:
                    self.transition(self.PRE_GRASP)
            else:
                self.transition(self.DONE)
        elif state == self.RETURN_HOME:
            self._request_final_capture()
        elif state == self.CLEAR_PLACE_VIEW:
            self._request_place_capture()
        elif state == self.PRE_GRASP:
            # 检查是否有 pending pose target（HOME→pose 两步规划）
            if hasattr(self, '_pending_pose_target') and self._pending_pose_target:
                x, y, z = self._pending_pose_target
                self._pending_pose_target = None
                self.get_logger().info(
                    f'Step 2/2: Planning OMPL to target ({x:.3f},{y:.3f},{z:.3f})')
                self._plan_and_execute_pose(x, y, z, fast_mode=True)
                return
            if not self._ompl_pregrasp_used:
                self._ompl_pregrasp_used = True
                self.get_logger().info(
                    'First-block OMPL PRE_GRASP completed; subsequent blocks '
                    'will use Cartesian transit')
            self._pregrasp_motion_complete = True
            if self._multi_sku and self._next_place_pose is None:
                self._request_place_capture()
            else:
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
            # 逐块闭环模式：记录已放置 box，更新剩余列表，回到 ASK_VLM
            if self._multi_sku and self._next_pick_id is not None:
                L, W, _ = get_box_dimensions(self._next_pick_id)
                executed = self._executed_place_map.get(
                    self._next_pick_id,
                    (self._next_place_pose, self._next_place_yaw))
                actual_pose = executed[0]
                self._placed_list.append({
                    'id': self._next_pick_id,
                    'x': actual_pose[0],
                    'y': actual_pose[1],
                    'yaw': self._next_place_yaw,
                    'length': L,
                    'width': W,
                })
                # 从剩余列表移除
                self._remaining_boxes = [
                    r for r in self._remaining_boxes
                    if r['id'] != self._next_pick_id]
                self.get_logger().info(
                    f'Placed {self._next_pick_id} '
                    f'(placed={len(self._placed_list)}, '
                    f'remaining={len(self._remaining_boxes)})')
                # Robot/scene state changed after a successful place. A pick
                # that was unreachable from the previous RETREAT pose may be
                # reachable now, so allow it to compete again next round.
                self._unreachable_pick_ids.clear()

            self.block_index += 1
            self.get_logger().info(
                f'Block {self.block_index}/{self.num_boxes} placed!')
            if self.block_index < self.num_boxes:
                if self._multi_sku and self._remaining_boxes:
                    # RETREAT 后动态重算下一 pick，并进入其 Cartesian
                    # PRE_GRASP；到位后再拍图调用 VLM。
                    if self._prepare_next_pick():
                        self.transition(self.PRE_GRASP)
                else:
                    self.transition(self.PRE_GRASP)
            else:
                self.transition(self.RETURN_HOME)

    def _on_failure(self):
        """运动失败处理

        Step 6.1：失败物料追踪 + 重规划触发
        - 累计失败物料到 _failed_blocks
        - 若 multi_sku 模式且失败数 >= 2，标记 _replan_requested=True，
          请求 vlm_planner_node 重规划（通过 /palletizing/pallet_plan 重新发布）
        """
        self._executing = False
        # 清除两步规划状态
        self._pending_pose_target = None
        self._retry_count += 1

        # CLEAR_PLACE_VIEW 是一次放置完成后的辅助观察运动，不代表物料
        # 抓取或放置失败。过去复用通用失败分支会错误递增 block_index、
        # 清空 next_action 后转入静态查表 PRE_GRASP，造成重复抓取 box_4
        # 并最终绕过 RETURN_HOME。观察位连续失败时直接使用 RETREAT 后的
        # 最新 RGB-D 继续 ASK_VLM，绝不能修改物料计数或剩余集合。
        if self.current_state == self.CLEAR_PLACE_VIEW:
            if self._retry_count >= self._max_retries:
                self.get_logger().warn(
                    'CLEAR_PLACE_VIEW failed after max retries; keeping '
                    'block accounting unchanged and capturing from the '
                    'current safe RETREAT pose')
                self._retry_count = 0
                self._request_place_capture()
            else:
                self.get_logger().warn(
                    f'Retrying {self.current_state} '
                    f'({self._retry_count}/{self._max_retries})...')
                self._retry_timer = self.create_timer(
                    1.0, self._delayed_retry)
            return

        if self._retry_count >= self._max_retries:
            # 多 SKU 逐步闭环不能使用下方旧的“block_index++ 后查表继续”
            # 恢复方式。block_index 表示成功放置数，而不是尝试次数；递增
            # 会让 _next_pick_id 与数组索引失配，并可能瞬移无关实体。
            if self._multi_sku and self._next_pick_id is not None:
                failed_name = self._next_pick_id
                failed_state = self.current_state
                if failed_state == self.PRE_GRASP:
                    self.get_logger().warn(
                        f'PRE_GRASP for dynamically selected {failed_name} '
                        'remained unreachable; excluding it as the immediate '
                        'root and recomputing pick order')
                    self._unreachable_pick_ids.add(failed_name)
                    self._retry_count = 0
                    self._next_pick_id = None
                    self._next_place_pose = None
                    self._next_action_source = None
                    self._current_request_id = None
                    self._pregrasp_motion_complete = False
                    if self.block_index == 0:
                        self._ompl_pregrasp_used = False
                    if self._prepare_next_pick():
                        self.transition(self.PRE_GRASP)
                    else:
                        self.transition(self.ABORTED)
                    return
                self.get_logger().error(
                    f'Max retries reached for {failed_state} while handling '
                    f'{failed_name}; preserving placed count and requesting '
                    'a geometry fallback action')
                if failed_name not in self._failed_blocks:
                    self._failed_blocks.append(failed_name)

                if failed_state in [self.LIFT, self.PRE_PLACE, self.PLACE,
                                    self.DETACH, self.RETREAT]:
                    self.get_logger().info(
                        f'Emergency detach actual target {failed_name} '
                        'without Gazebo repositioning')
                    self._emergency_detach(failed_name)

                self._retry_count = 0
                self._restore_all_temp_blocks()
                self._next_place_pose = None
                self._next_action_source = None
                self._waiting_vlm = False
                self._force_fallback_next = True
                self._pregrasp_motion_complete = False
                self._request_next_action()
                return

            self.get_logger().error(
                f'Max retries reached for {self.current_state}, skipping block')

            # 记录失败物料（Step 6.1）
            if self.block_index < self.num_boxes:
                failed_name = self._block_names[self.block_index]
                if failed_name not in self._failed_blocks:
                    self._failed_blocks.append(failed_name)
                    self.get_logger().warn(
                        f'失败物料追踪: {failed_name} 加入失败列表 '
                        f'(累计 {len(self._failed_blocks)})')

            # 如果当前已吸附（ATTACH之后的状态），必须先DETACH
            if self.current_state in [
                    self.LIFT, self.PRE_PLACE, self.PLACE,
                    self.DETACH, self.RETREAT]:
                self.get_logger().info(
                    'Block was attached, calling emergency DETACH...')
                self._emergency_detach()

            self._retry_count = 0
            self.block_index += 1
            # 恢复所有临时移除的碰撞体
            self._restore_all_temp_blocks()

            # Step 6.1：失败数 >= 2 且 multi_sku，触发重规划
            if (self._multi_sku and not self._replan_requested
                    and len(self._failed_blocks) >= 2):
                self._replan_requested = True
                self.get_logger().warn(
                    f'累计失败 {len(self._failed_blocks)} 个物料，'
                    f'请求 VLM 重规划（清除已成功放置的物料，重新发布计划）')
                self._request_replan()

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

    def _request_replan(self):
        """请求 vlm_planner_node 重规划（Step 6.1）

        策略：通过 latch topic /palletizing/replan_request 发布失败物料列表。
        vlm_planner_node 订阅后，剔除已成功放置的物料和失败物料，重新生成计划。
        注意：当前实现仅记录请求，实际重规划由 vlm_planner_node 在
        Step 6.2 中实现（订阅 /palletizing/replan_request）。
        """
        try:
            from std_msgs.msg import String as _String
            import json as _json
            if not hasattr(self, '_replan_pub'):
                self._replan_pub = self.create_publisher(
                    _String, '/palletizing/replan_request', 1)
            msg = _String()
            msg.data = _json.dumps({
                'failed_blocks': self._failed_blocks,
                'placed_blocks': self._placed_blocks,
                'reason': 'max_retries_exceeded',
            })
            self._replan_pub.publish(msg)
            self.get_logger().info(
                f'已发布重规划请求: failed={self._failed_blocks}, '
                f'placed={self._placed_blocks}')
        except Exception as e:
            self.get_logger().error(f'发布重规划请求失败: {e}')

    def _delayed_retry(self):
        """延迟重试"""
        if hasattr(self, '_retry_timer') and self._retry_timer:
            self.destroy_timer(self._retry_timer)
            self._retry_timer = None
        self.execute_state()

    def _emergency_detach(self, block_name=None):
        """紧急解绑真实目标；绝不在失败路径中重定位任何 Gazebo 实体。"""
        # 1. 调用suction/detach
        req = Trigger.Request()
        future = self._suction_detach_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=3.0)
        if future.result() and future.result().success:
            self.get_logger().info('Emergency DETACH success')
        else:
            self.get_logger().warn('Emergency DETACH failed or not attached')

        # 2. 只清除真实吸附物料的 MoveIt attached object。物料由 Gazebo
        # 从吸盘当前位置自然落下；严禁按 block_index 选择另一个实体并
        # SetEntityState 到码放区，这正是无关物料瞬移/叠层的根因。
        actual_name = block_name or self._next_pick_id
        if actual_name is None and self.block_index < self.num_boxes:
            actual_name = self._block_names[self.block_index]
        if actual_name:
            # 仅从末端移除 attached collision；不能复用 _detach_block()，
            # 后者会把失败物料写入 _placed_blocks/_executed_place_map。
            aco = AttachedCollisionObject()
            aco.link_name = EE_LINK
            aco.object.id = actual_name
            aco.object.operation = CollisionObject.REMOVE
            self._apply_attached_collision_object(aco)

            # 给 Gazebo 一点时间让解绑物料自然落回取料面，再按实测位置
            # 恢复为普通 world collision object。这里没有实体重定位。
            time.sleep(0.3)
            live = self._gazebo_pose_cache.get(actual_name)
            if live is not None:
                pose = [live.position.x, live.position.y, live.position.z,
                        0.0, 0.0, 0.0, 1.0]
            else:
                pose = self._get_block_pose(actual_name)
            self._placed_blocks = [
                name for name in self._placed_blocks if name != actual_name]
            self._executed_place_map.pop(actual_name, None)
            self._add_block_as_collision(actual_name, pose, yaw=0.0)
            self.get_logger().info(
                f'Emergency detach restored {actual_name} as unpicked '
                f'collision at ({pose[0]:.3f},{pose[1]:.3f},{pose[2]:.3f})')


def main(args=None):
    rclpy.init(args=args)
    node = PalletizingTask()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
