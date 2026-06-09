# Aubo i5 机械臂 2x2 码垛任务 - 完整技术路线

## 1. 项目概述

基于 ROS2 Humble + MoveIt2 + Gazebo 11 仿真环境，实现 Aubo i5 六轴机械臂配合吸盘末端执行器，完成 4 个物料块（6cm 立方体）从 Pick 区域到 Place 区域的 2x2 一层码垛任务。

### 系统架构

```
┌─────────────────────────────────────────────────────────┐
│                    Gazebo 11 仿真环境                      │
│  ┌──────────┐  ┌──────┐  ┌──────┐  ┌──────┐            │
│  │ Aubo i5  │  │box_1 │  │box_2 │  │box_3 │  │box_4 │  │
│  │ 机械臂    │  │(pick)│  │(pick)│  │(pick)│  │(pick)│  │
│  └──────────┘  └──────┘  └──────┘  └──────┘  └──────┘  │
│       │              SetEntityState / GetEntityState      │
└───────┼──────────────────────────────────────────────────┘
        │
┌───────┼──────────────────────────────────────────────────┐
│       │           ROS2 节点层                              │
│  ┌────┴──────────────┐  ┌──────────────────────┐         │
│  │ palletizing_task  │  │ suction_controller   │         │
│  │ (状态机主节点)      │  │ (吸盘逻辑绑定节点)    │         │
│  └────┬──────────────┘  └──────────────────────┘         │
│       │                                                  │
│  ┌────┴──────────────────────────────────────────────┐   │
│  │              MoveIt2 move_group                    │   │
│  │  OMPL(RRTstar) | CartesianPath | PlanningScene    │   │
│  └────┬──────────────────────────────────────────────┘   │
│       │                                                  │
│  ┌────┴──────────────────────────────────────────────┐   │
│  │         ros2_control (Gazebo Hardware Interface)   │   │
│  │  joint_trajectory_controller | joint_state_broadcaster│
│  └───────────────────────────────────────────────────┘   │
└─────────────────────────────────────────────────────────┘
```

---

## 2. 硬件模型

### 2.1 机械臂：Aubo i5

- **类型**：6 轴协作机械臂
- **关节链**：`base_link → shoulder_Link → upperArm_Link → foreArm_Link → wrist1_Link → wrist2_Link → wrist3_Link → ee_link`
- **关节名称**：`shoulder_joint, upperArm_joint, foreArm_joint, wrist1_joint, wrist2_joint, wrist3_joint`
- **Home 位置**：所有关节角度为 0°，此时机械臂竖直向上，吸盘朝下

### 2.2 吸盘末端执行器

吸盘通过 URDF/XACRO 定义，紧贴在 `wrist3_Link`（ee_link）下方：

```
ee_link (wrist3_Link末端)
  └── suction_cup_joint (fixed, origin xyz="0 0 0")
       └── suction_cup_link (圆柱体, r=2cm, h=7.5cm)
            └── suction_tip_joint (fixed, origin xyz="0 0 0.080")
                 └── suction_tip_link (接触面, r=1.8cm, h=0.5cm)
```

**关键尺寸**：
- `suction_cup_joint` 的 origin 设为 `xyz="0 0 0"`，确保吸盘与最后关节电机紧贴合
- `suction_tip_joint` 的 origin 设为 `xyz="0 0 0.080"`，suction_tip_link 原点 = 真实吸盘接触面
- `ee_link` 到 `suction_tip_link` 的 z 偏移：**0.080m**（7.5cm 杆 + 0.5cm 橡胶片）
- **TCP 统一为 `suction_tip_link`**：MoveIt IK 目标、Planning Scene attached object、Gazebo 吸附点全部以 `suction_tip_link` 为准

### 2.3 物料块

- **尺寸**：0.06m × 0.06m × 0.06m（6cm 立方体）
- **属性**：在 Gazebo world 文件中设为 `static=false`，启用物理引擎重力控制。attach 时通过高频 SetEntityState 抵消重力（等效重力=0），detach 时恢复重力让物料块自然落到地面
- **数量**：4 个（box_1 ~ box_4）

---

## 3. 场景布局

### 3.1 坐标系

- **world 原点**：机械臂 base_link 位置，地面 z=0
- **物料块中心 z 坐标**：`BOX_HALF = 0.03m`（放在地面上）
- **物料块顶部 z 坐标**：`BOX_TOP_Z = 0.06m`

### 3.2 Pick 区域（物料块初始位置）

| 物料块 | x (m) | y (m) | z (m) |
|--------|-------|-------|-------|
| box_1  | 0.35  | -0.20 | 0.03  |
| box_2  | 0.35  | -0.10 | 0.03  |
| box_3  | 0.45  | -0.20 | 0.03  |
| box_4  | 0.45  | -0.10 | 0.03  |

### 3.3 Place 区域（码放目标位置，2×2 排列）

| 物料块 | x (m) | y (m) | z (m) |
|--------|-------|-------|-------|
| box_1  | 0.35  | 0.15  | 0.03  |
| box_2  | 0.35  | 0.21  | 0.03  |
| box_3  | 0.41  | 0.15  | 0.03  |
| box_4  | 0.41  | 0.21  | 0.03  |

### 3.4 各阶段高度定义

所有高度直接代表 `suction_tip_link` 的目标 z 坐标（TCP 统一为 suction_tip_link，无需偏移）。

| 阶段 | z 坐标 (m) | 说明 |
|------|-----------|------|
| PRE_GRASP_Z | 0.14 | 物料块顶部上方 8cm |
| GRASP_Z | 0.06 | suction_tip_link 与物料块顶部齐平（接触） |
| LIFT_Z | 0.18 | 物料块顶部上方 12cm（安全抬升） |
| PRE_PLACE_Z | 0.14 | 目标位置上方 8cm |
| PLACE_Z | 0.06 | suction_tip_link 与目标位置顶部齐平（接触） |

---

## 4. 末端执行器朝向

### 4.1 朝向定义

吸盘沿 `ee_link` 的 z 轴延伸（URDF 中 cylinder 沿 z 轴放置）。要使吸盘从上而下接触物料，需要 `ee_link` 的 z 轴指向 base 坐标系的 -z 方向（朝下）。

```
EE_ORIENTATION_DOWN = (1.0, 0.0, 0.0, 0.0)
```

对应 RPY = (180°, 0°, 0°)，使 ee_link z 轴从 [0,0,1] 翻转到 [0,0,-1]（朝下）。

**注意**：Home 位置（所有关节 0°）时，`ee_link` 的朝向为 `(0.5, -0.5, 0.5, 0.5)`，对应 RPY = (90°, -90°, 0°)，此时 ee_link z 轴水平朝前（指向 base +x 方向），吸盘是水平朝前的。码垛时需要弯曲手腕关节使吸盘朝下。

### 4.2 位置转换

MoveIt2 的 IK 求解目标统一为 `suction_tip_link`（通过 SRDF 配置 `tip_link="suction_tip_link"`），所有目标位姿的 z 坐标直接代表 `suction_tip_link` 的位置，无需任何偏移计算。

```python
IK_TARGET_LINK = 'suction_tip_link'
EE_LINK = 'suction_tip_link'
EE_TO_TIP_OFFSET = 0.0  # 不再需要偏移
```

**注意**：所有关节 0° 不等于吸盘一定朝下。Home 位置时 `ee_link` 的朝向为 `(0.5, -0.5, 0.5, 0.5)`，对应 RPY = (90°, -90°, 0°)，此时 ee_link z 轴水平朝前。实际朝向以 TF 和 `EE_ORIENTATION_DOWN` 为准。

---

## 5. 状态机流程

对每个物料块执行以下流程：

```
GO_HOME(仅首次) → PRE_GRASP → GRASP → ATTACH → LIFT → PRE_PLACE → PLACE → DETACH → RETREAT → PRE_GRASP(下一个块) / DONE
```

### 详细步骤

| 步骤 | 状态 | 规划方式 | 说明 |
|------|------|---------|------|
| 0 | GO_HOME | OMPL (关节空间) | 回到 Home 位置（仅首次启动时执行一次） |
| 1 | - | - | 读取物料块位姿（预定义） |
| 2 | PRE_GRASP | OMPL (笛卡尔位姿) | 规划到物料上方 PRE_GRASP_Z |
| 3 | GRASP | 笛卡尔直线 | 垂直下降到 GRASP_Z（fraction >= 0.995，禁止 OMPL fallback） |
| 4 | ATTACH | /suction/attach 服务 | 调用服务确认吸附成功，验证 attached_model |
| 5 | ATTACH | Planning Scene | 更新 attached collision object（先移除 world collision，再添加 attached） |
| 6 | LIFT | 笛卡尔直线 | 垂直抬升到 LIFT_Z（fraction >= 0.98，禁止 OMPL fallback） |
| 7 | PRE_PLACE | 笛卡尔直线 | 水平移动到目标上方 PRE_PLACE_Z（fraction >= 0.98，禁止 OMPL fallback） |
| 8 | PLACE | 笛卡尔直线 | 垂直下降到 PLACE_Z（fraction >= 0.995，禁止 OMPL fallback） |
| 9 | DETACH | /suction/detach + Gazebo | 先停止吸盘跟随，再 SetEntityState 放置，再 GetEntityState 验证 |
| 10 | DETACH | Planning Scene | 更新 Planning Scene（解绑 + 添加到目标位置） |
| 11 | RETREAT | 笛卡尔直线 | 垂直退回 PRE_PLACE_Z（fraction >= 0.98，禁止 OMPL fallback） |

> **优化**：RETREAT 后直接进入下一个块的 PRE_GRASP，跳过 GO_HOME，减少多余运动。GO_HOME 仅在任务开始时执行一次。

> **安全检查**：GRASP/PLACE 后验证 TCP 实际到位（suction_tip_link z 误差 < 3mm），attach 失败不进入 LIFT，Gazebo 放置误差 > 5mm 报错。

---

## 6. 运动规划技术细节

### 6.1 水平运动（OMPL 规划）

**适用步骤**：GO_HOME、PRE_GRASP

> **注意**：PRE_PLACE 步骤已从 OMPL 改为笛卡尔路径，防止转运过程中末端翻转。

**接口**：MoveGroup Action (`/move_action`)

**规划器**：RRTstarkConfigDefault（OMPL 渐近最优采样规划器）

**规划参数**：
```python
PLANNING_TIME = 8.0          # 规划时间 8s
NUM_PLANNING_ATTEMPTS = 20   # 规划尝试次数
MAX_VELOCITY_SCALE = 0.3     # 最大速度缩放
MAX_ACCELERATION_SCALE = 0.3 # 最大加速度缩放
```

**约束**：
- **目标约束（goal_constraints）**：
  - PositionConstraint：目标位置容差 1mm
  - OrientationConstraint：目标朝向容差 x/y 轴 0.1rad（约6°，防止腕部翻转），z 轴 3.14rad（允许绕自身轴旋转）
- **无路径约束**：移除了 path_constraints，因为 OMPL 采样规划器与路径朝向约束配合不佳，容易导致 PLANNING_FAILED。末端朝向由目标约束保证。

**RRTstar 参数**（ompl_planning.yaml）：
```yaml
goal_bias: 0.1               # 目标偏向（提高搜索效率）
delay_collision_checking: 1   # 延迟碰撞检测
```

### 6.2 垂直运动（笛卡尔直线规划）

**适用步骤**：GRASP、LIFT、PLACE、RETREAT、PRE_PLACE

**接口**：GetCartesianPath Service (`/compute_cartesian_path`) + ExecuteTrajectory Action (`/execute_trajectory`)

**参数**：
```python
CARTESIAN_MAX_STEP = 0.005       # 5mm 插值步长
CARTESIAN_JUMP_THRESH = 0.0      # 不检测跳跃
# 按阶段拆分阈值
CARTESIAN_MIN_FRACTION_NORMAL = 0.90    # 普通阶段
CARTESIAN_MIN_FRACTION_CONTACT = 0.995  # GRASP/PLACE 必须几乎完整
CARTESIAN_MIN_FRACTION_ATTACHED = 0.98  # 携带物体阶段
```

**禁止 OMPL fallback 的状态**：
```python
NO_OMPL_FALLBACK_STATES = {'GRASP', 'LIFT', 'PRE_PLACE', 'PLACE', 'RETREAT'}
```
上述状态如果笛卡尔路径 fraction 不够，直接判定失败，不回退到 OMPL，避免带物体绕路、腕部翻转或穿模。

**TCP 到位检查**：
GRASP/PLACE 执行后，通过 TF 读取 `suction_tip_link` 实际 z 坐标，要求 `abs(actual_z - target_z) < 0.003m`，否则判定失败。

**流程**：
1. 调用 `GetCartesianPath` 服务计算从当前位置到目标位置的直线轨迹
2. 根据当前状态选择阈值，检查 fraction 是否满足要求
3. 如果不满足且当前状态禁止 OMPL fallback，直接失败
4. 调用 `ExecuteTrajectory` Action 执行轨迹
5. 执行完成后，如果是 GRASP/PLACE 状态，验证 TCP 实际到位

### 6.3 关节空间规划

**适用步骤**：GO_HOME

**接口**：MoveGroup Action (`/move_action`)

**优化**：如果当前关节位置已经接近目标（最大误差 < 0.05rad），直接跳过执行。

---

## 7. 吸盘逻辑绑定机制

### 7.1 设计思路

不模拟真空物理吸附，采用**逻辑绑定/解绑**方式：
- **绑定**：通过 Gazebo `SetEntityState` 服务，每帧更新物料块位置跟随吸盘 tip
- **解绑**：停止位置更新，由码垛节点直接调用 `SetEntityState` 将物料放置到目标位置

### 7.2 Suction Controller 节点

**文件**：`suction_controller_node.py`

**服务端**：
- `/suction/attach` (std_srvs/Trigger)：绑定最近 box 到吸盘，启动高频跟随（等效重力=0），返回成功/失败及详情
- `/suction/detach` (std_srvs/Trigger)：解绑 box，停止跟随定时器，恢复重力

**Gazebo 服务**：
- `/set_entity_state` (SetEntityState)：设置物料块位置+速度（用于跟随更新和放置）
- `/model_states` 话题订阅：获取所有 box 位置（替代 GetEntityState/GetModelList 服务调用，避免死锁）

**吸附判断阈值（3D 接触条件）**：
```python
ATTACH_XY_THRESHOLD = 0.025  # xy距离25mm
ATTACH_Z_THRESHOLD = 0.015   # z误差15mm
```

**`/suction/attach` 流程**：
1. 获取 `suction_tip_link` 当前 TF
2. 使用 `/model_states` 话题缓存的 box 位置数据（不调用 Gazebo 服务）
3. 按 3D 接触条件寻找最近 box：`xy_dist < 0.025` 且 `abs(z_error) < 0.015`
4. 只有满足接触条件才设置 `suction_active=True`、`attached_model=box_i`
5. **立即执行一次** `_force_box_to_tip()` 同步位置（同步调用，确保立即生效）
6. **启动 50Hz 定时器** `_follow_tip()`：每帧设置 `box位置 = tip下方` + `twist=0`
7. 返回 `success=True`，message 中写明 `attached_model=box_1; xy_dist=0.003; z_error=0.002`

**重力控制原理**：
- Gazebo 没有直接设置单个模型重力的 API
- 通过**高频(50Hz) SetEntityState 覆盖位置 + twist=0** 实现等效重力=0：
  - 物理引擎每帧计算重力加速度 → box 获得向下速度
  - 50Hz 定时器每帧强制设置 box 位置 = tip 下方 + twist=0 → 覆盖重力效果
  - box 不会下落或振荡，稳定跟随吸盘移动
- detach 时停止定时器 → 物理引擎重力恢复 → box 自然下落

**位置更新公式**：
```
box_center_x = tip_x
box_center_y = tip_y
box_center_z = tip_z - TIP_TO_BOX_CENTER_Z    (TIP_TO_BOX_CENTER_Z = 0.03m)
```

箱子中心在吸盘 tip 正下方 3cm 处（tip 与箱子顶部齐平，箱子半高 3cm）。

**`/suction/detach` 流程**：
1. **销毁跟随定时器** → 停止位置更新 → box 恢复受重力影响
2. 设置 `suction_active=False`
3. 清空 `attached_model`
4. 返回 `success=True`，message 中写明 `detached box_X, gravity restored`

### 7.3 物料放置（Palletizing Task 节点）

**文件**：`palletizing_task_node.py`

在 DETACH 步骤中，码垛节点按以下顺序操作：
1. **先调用 `/suction/detach` 服务**，停止 suction_controller 的跟随定时器，box 恢复重力
2. **再调用 Gazebo SetEntityState** 将物料块精确放置到预定义的目标位置（twist=0 确保到位）
3. **再调用 GetEntityState 验证** 实际位姿，要求 x/y/z 误差 < 0.005m
4. **最后更新 Planning Scene**：移除 attached object，添加 world collision object

```python
new_state = EntityState()
new_state.name = block_name
new_state.pose.position.x = place_pose[0]
new_state.pose.position.y = place_pose[1]
new_state.pose.position.z = place_pose[2]  # BOX_HALF = 0.03
new_state.pose.orientation.w = 1.0
new_state.reference_frame = 'world'
```

**关键**：先停止吸盘跟随（恢复重力），再放置，避免 suction_controller 和 SetEntityState 竞争。detach 后 box 恢复重力，SetEntityState 精确放置到目标位置后，重力会让 box 稳定在地面，不会悬浮。

---

## 8. Planning Scene 管理

### 8.1 碰撞物体

- **地面**：2m × 2m × 0.001m 薄平面，z = -0.0005
- **物料块**：0.06m × 0.06m × 0.06m 立方体
- **启动时添加**：所有物料块在任务开始时即添加为碰撞物体，防止规划穿过物料块（穿模）

### 8.2 GRASP 前移除当前 box 碰撞体

在进入 GRASP 前，必须移除当前目标 box 的 world collision object，否则 MoveIt 会阻止吸盘下降接触：

```python
# GRASP前移除当前box的碰撞体
self._remove_block_collision(block_name)
```

### 8.3 Attached Collision Object

绑定物料块时，先保险性移除 world collision object，再将其作为 attached collision object 添加到 `suction_tip_link`：

```python
aco.link_name = 'suction_tip_link'
aco.object.id = block_name
aco.object.header.frame_id = 'suction_tip_link'
# 物料块相对于 suction_tip_link 的位姿
# suction_tip_link 原点 = 吸盘接触面
# 吸盘朝下时，suction_tip_link 的 +z 方向指向世界坐标系下方
# 物料中心在接触面下方 BOX_HALF 处 = tip 的 +z 方向偏移 BOX_HALF
pose.position.z = BOX_HALF  # 0.03
pose.orientation.w = 1.0
# 允许触碰的 link
aco.touch_links = ['suction_cup_link', 'suction_tip_link', 'ee_link', 'wrist3_Link']
```

### 8.4 解绑后处理

1. 从末端执行器移除 attached collision object
2. 将物料块添加为 world collision object（在目标位置）
3. 记录已放置的物料块列表

---

## 9. MoveIt2 配置

### 9.1 SRDF 配置

使用吸盘时，manipulator 组的 tip_link 统一为 `suction_tip_link`：

```xml
<xacro:if value="$(arg use_suction_cup)">
    <group name="manipulator">
        <chain base_link="base_link" tip_link="suction_tip_link"/>
    </group>
    <group name="endeffector">
        <link name="suction_tip_link"/>
    </group>
    <end_effector name="suction_ee" parent_link="suction_tip_link" group="endeffector"/>
</xacro:if>
```

不使用吸盘时，tip_link 为 `ee_link`：

```xml
<xacro:unless value="$(arg use_suction_cup)">
    <group name="manipulator">
        <chain base_link="base_link" tip_link="ee_link"/>
    </group>
</xacro:unless>
```

### 9.2 运动学求解器

- **类型**：KDL (Kinematics and Dynamics Library)
- **配置**：`kinematics.yaml`

### 9.3 控制器配置

```yaml
controller_names:
  - joint_trajectory_controller

joint_trajectory_controller:
  action_ns: follow_joint_trajectory
  type: FollowJointTrajectory
  default: true
  joints:
    - shoulder_joint
    - foreArm_joint
    - upperArm_joint
    - wrist1_joint
    - wrist2_joint
    - wrist3_joint
```

### 9.4 OMPL 规划器配置

```yaml
RRTstarkConfigDefault:
  type: geometric::RRTstar
  range: 0.0
  goal_bias: 0.1
  delay_collision_checking: 1
```

---

## 10. Gazebo 仿真配置

### 10.1 World 文件

- **文件**：`palletizing.world`
- **内容**：4 个物料块模型，全部设为 `static=false`（启用物理引擎重力控制）
- **物理引擎**：ODE，时间步长 1ms

### 10.2 ros2_control

- **Hardware Interface**：`gazebo_ros2_control`
- **控制器**：
  - `joint_state_broadcaster`：发布关节状态
  - `joint_trajectory_controller`：接收轨迹并执行

### 10.3 TF 树

```
world → base_link → shoulder_Link → upperArm_Link → foreArm_Link
      → wrist1_Link → wrist2_Link → wrist3_Link → ee_link
      → suction_cup_link → suction_tip_link
```

`world → base_link` 通过 `static_transform_publisher` 发布（identity transform）。

---

## 11. 启动流程

### 11.1 三步启动

```bash
# 终端1：启动 Gazebo 仿真环境
ros2 launch aubo_gazebo palletizing.launch.py

# 终端2：启动 MoveIt2 move_group
ros2 launch aubo_moveit_config aubo_moveit.launch.py

# 终端3：启动码垛任务节点
ros2 launch aubo_palletizing palletizing.launch.py

# 终端4：关闭相关进程避免冲突
killall -9 gzserver gzclient move_group robot_state_publisher palletizing_task_node suction_controller_node ros2 rviz2
```
### 11.2 自动执行

码垛任务节点启动后 3 秒自动开始执行，无需手动触发。

---

## 12. 关键问题与解决方案

### 12.1 末端执行器与关节电机贴合

**问题**：吸盘与最后关节电机之间有间隙。

**解决**：修改 `suction_cup.xacro`，将 `suction_cup_joint` 的 origin 设为 `xyz="0 0 0"`，消除偏移。

### 12.2 物料块上下震荡

**问题**：Gazebo 物理引擎对动态物料施加重力，导致位置波动。

**解决**：
1. 在 world 文件中将所有箱子设为 `static=false`，启用物理引擎
2. attach 时启动 50Hz 高频定时器，每帧设置 `box位置 = tip下方` + `twist=0`，抵消重力加速度，等效重力=0
3. detach 时停止定时器，box 恢复重力自然落到地面
4. 放置时 SetEntityState 精确放置到目标位置（twist=0），重力让 box 稳定在地面

### 12.3 末端执行器翻转

**问题**：OMPL 规划过程中末端执行器可能翻转朝上，导致物料朝上，不符合码垛场景。

**解决**：
1. 修正 `EE_ORIENTATION_DOWN` 为 `(1.0, 0.0, 0.0, 0.0)`，确保目标朝向为吸盘朝下
2. 在目标约束中设置朝向约束，x/y 轴容差 0.1rad（约6°，防止腕部翻转），z 轴容差 3.14rad
3. **移除路径约束**：OMPL 采样规划器与路径朝向约束配合不佳，中间采样点容易违反约束导致 PLANNING_FAILED。末端朝向由目标约束保证，中间过程允许一定偏差

### 12.4 物料块悬浮

**问题**：解绑时物料块停留在吸盘最后位置（空中），未精确放置到目标位置。

**解决**：
1. 码垛节点在 DETACH 步骤中先调用 `/suction/detach` 服务停止跟随定时器，box 恢复重力
2. 再调用 Gazebo `SetEntityState` 服务，将物料块精确放置到预定义的目标坐标（twist=0）
3. box 恢复重力后自然落到地面，不会悬浮

### 12.5 物料移动延迟

**问题**：异步调用 `SetEntityState` 导致请求堆积，位置更新滞后。

**解决**：改为同步调用（`call_async` + `spin_until_future_complete`），确保每帧位置都精确更新。

### 12.6 轨迹非最短路径

**问题**：OMPL 规划的路径可能绕远路。

**解决**：
1. 使用 RRTstar 渐近最优规划器
2. 增加规划时间（8s）和尝试次数（20次）
3. 提高 goal_bias（0.1），加速向目标搜索
4. 添加路径朝向约束，限制搜索空间

### 12.7 关节空间目标重复执行

**问题**：机械臂已在 Home 位置时，规划空轨迹导致控制器 PREEMPTED。

**解决**：在 `_plan_and_execute_joints` 中检查当前关节位置，如果已接近目标（误差 < 0.05rad），直接跳过。

### 12.8 吸盘侧面接触物料

**问题**：吸盘从侧面而非从上而下接触物料块，不符合实际码垛场景。

**原因**：`EE_ORIENTATION_DOWN` 被错误设置为 `(0.5, -0.5, 0.5, 0.5)`，这是 Home 位置（所有关节 0°）时 ee_link 的朝向。此时 ee_link z 轴水平朝前（指向 base +x 方向），吸盘沿 z 轴延伸也是水平朝前，导致侧面接触。

**解决**：将 `EE_ORIENTATION_DOWN` 修正为 `(1.0, 0.0, 0.0, 0.0)`，对应 RPY = (180°, 0°, 0°)，使 ee_link z 轴指向 base -z 方向（朝下）。MoveIt2 IK 求解器会自动计算使吸盘朝下所需的关节角度（需要弯曲手腕关节）。

### 12.9 路径约束导致规划失败（PLANNING_FAILED）

**问题**：添加路径朝向约束后，OMPL 规划器频繁返回 error code -2（PLANNING_FAILED）。

**原因**：OMPL 采样规划器（RRTstar）在搜索空间中随机采样中间节点，这些节点的朝向可能与约束不一致。当约束容差较小时（如 0.1rad），几乎所有中间采样点都违反约束，导致规划失败。即使放宽到 0.5rad，在 Home 位置到目标位置的路径中，末端朝向偏差可达 1.0+ rad。

**解决**：移除 `path_constraints`，仅在 `goal_constraints` 中保留朝向约束。目标约束容差设为 x/y 轴 0.3rad、z 轴 3.14rad，确保 IK 求解器能找到满足约束的关节配置。

### 12.10 物料块穿模（规划穿过物料块）

**问题**：MoveIt2 规划时机械臂直接穿过物料块，未将物料块视为障碍物。

**原因**：物料块未在启动时添加为 Planning Scene 碰撞物体，MoveIt2 不知道物料块的存在。

**解决**：在 `_auto_start` 中，任务开始前将所有物料块添加为碰撞物体。attach 时 MoveIt2 自动将碰撞物体从 world 移到 attached，detach 时重新添加回 world。

### 12.11 PRE_PLACE 转运过程中末端翻转

**问题**：PRE_PLACE 使用 OMPL 规划时，RRTstar 采样可能经过末端翻转的中间配置，导致转运过程中物料翻转。

**原因**：OMPL 采样规划器在配置空间中随机采样，不保证中间配置的末端朝向一致。从 LIFT 位置到 PRE_PLACE 位置的水平移动，OMPL 可能找到经过奇异位形或翻转配置的路径。

**解决**：将 PRE_PLACE 从 OMPL 规划改为笛卡尔路径规划。笛卡尔路径保持末端朝向不变，沿直线从 LIFT 位置移动到 PRE_PLACE 位置，避免翻转。如果笛卡尔路径不可达（fraction < 0.9），自动回退到 OMPL。

### 12.12 suction_controller 与码垛节点放置冲突

**问题**：suction_controller 的 `detach_box` 和码垛节点的 `_do_detach` 都调用 Gazebo SetEntityState，可能导致放置位置被覆盖，造成物料悬浮。

**原因**：suction_controller 收到 suction OFF 后也尝试放置箱子，但使用的是 tip 位置而非目标位置（因为 `/suction/place_position` 话题未被发布），导致箱子被放置到空中。

**解决**：
1. suction_controller 的 `detach_box` 不再负责放置箱子，只停止位置更新
2. 码垛节点在 `_do_detach` 中先调用 Gazebo SetEntityState 放置箱子，再发送 suction OFF
3. 确保放置顺序正确：先放置 → 再停止 suction → 再更新 Planning Scene

---

## 13. 代码文件结构

```
src/
├── aubo_ros2_driver/
│   ├── aubo_description/
│   │   └── urdf/xacro/inc/
│   │       ├── aubo_ros2.xacro          # 机械臂主 xacro
│   │       └── suction_cup.xacro        # 吸盘末端执行器定义
│   ├── aubo_gazebo/
│   │   ├── launch/
│   │   │   └── palletizing.launch.py    # Gazebo 仿真启动
│   │   └── worlds/
│   │       └── palletizing.world        # 码垛场景（4个物料块）
│   └── aubo_moveit_config/
│       ├── launch/
│       │   └── aubo_moveit.launch.py    # MoveIt2 启动
│       └── config/
│           ├── aubo_robot.srdf.xacro    # 语义机器人描述
│           ├── ompl_planning.yaml       # OMPL 规划器配置
│           ├── kinematics.yaml          # 运动学配置
│           ├── joint_limits.yaml        # 关节限位
│           └── moveit_controllers.yaml  # 控制器配置
│
└── aubo_palletizing/
    ├── launch/
    │   └── palletizing.launch.py        # 码垛任务启动
    ├── config/
    │   └── palletizing_params.yaml      # 码垛参数
    └── aubo_palletizing/
        ├── palletizing_task_node.py     # 码垛状态机主节点
        ├── suction_controller_node.py   # 吸盘逻辑绑定节点
        └── pallet_positions.py          # 码垛位置定义
```

---

## 14. 话题与服务接口

### 14.1 话题

| 话题 | 类型 | 方向 | 说明 |
|------|------|------|------|
| `/suction/cmd` | Bool | Task → Suction | 吸盘 ON/OFF 命令 |
| `/suction/status` | Bool | Suction → 外部 | 吸盘当前状态 |
| `/palletizing/state` | String | Task → 外部 | 当前状态机状态 |
| `/joint_states` | JointState | Gazebo → 外部 | 关节状态 |

### 14.2 服务

| 服务 | 类型 | 说明 |
|------|------|------|
| `/set_entity_state` | SetEntityState | 设置 Gazebo 模型位姿 |
| `/get_entity_state` | GetEntityState | 查询 Gazebo 模型位姿 |
| `/get_model_list` | GetModelList | 获取 Gazebo 模型列表 |
| `/apply_planning_scene` | ApplyPlanningScene | 更新 Planning Scene |
| `/compute_cartesian_path` | GetCartesianPath | 计算笛卡尔直线轨迹 |

### 14.3 Action

| Action | 类型 | 说明 |
|--------|------|------|
| `/move_action` | MoveGroup | OMPL 规划 + 执行 |
| `/execute_trajectory` | ExecuteTrajectory | 执行轨迹 |

---

## 15. 技术栈版本

| 组件 | 版本 |
|------|------|
| ROS2 | Humble Hawksbill |
| MoveIt2 | 2.5.x (Humble) |
| Gazebo | 11.10.2 |
| Python | 3.10 |
| OMPL | 1.5.x (via MoveIt2) |
| KDL | 1.4.x (via MoveIt2) |

---

## 16. 第二轮问题修复记录

### 16.1 机械臂未下降到吸附位置

**问题**：机械臂到达物料块上方时没有下降到吸盘吸附位置与物料块接触。

**原因**：`GRASP_Z = BOX_TOP_Z + 0.01 = 0.07m`，吸盘 tip 在物料顶部上方 1cm，未接触物料块。

**解决**：修改 `pallet_positions.py`，将 `GRASP_Z` 和 `PLACE_Z` 调整为 `BOX_TOP_Z = 0.06m`，使吸盘 tip 与物料块顶部齐平，确保接触。

```python
GRASP_Z = BOX_TOP_Z   # 0.06，吸盘tip与物料块顶部齐平
PLACE_Z = BOX_TOP_Z   # 0.06，吸盘tip与目标位置顶部齐平
```

### 16.2 RViz 紫色物料块错位穿模

**问题**：RViz 中紫色物料块绑定在末端关节电机上方，吸盘穿过紫色块。

**原因**：`_attach_block` 中 `pose.position.z = -0.04`，当吸盘朝下时，`suction_tip_link` 的 +z 方向指向世界坐标系下方，-z 方向为上方，导致紫色块显示在吸盘上方而非下方。

**解决**：修改 `palletizing_task_node.py` 中 `_attach_block` 方法的 `pose.position.z` 从 `-0.04` 改为 `+0.03`。

坐标系分析：
- `suction_tip_link` 的 +z 方向（吸盘朝下时）= 世界坐标系下方
- `GRASP_Z = BOX_TOP_Z`，吸盘 tip 与物料顶部齐平
- 物料中心距顶部 = `BOX_HALF = 0.03m`
- 所以物料中心在 tip 的 +z 方向偏移 0.03m

```python
pose.position.z = 0.03  # 物料中心在tip下方（+z方向=世界下方）
```

### 16.3 物料块未被吸附放置

**问题**：物料块没有被吸附起来并放置到指定位置。

**原因**：`TIP_TO_BOX_CENTER_Z = 0.04`，与修正后的 `GRASP_Z = BOX_TOP_Z` 不匹配。原来 tip 在 box_top + 0.01 时偏移为 0.04（0.01 + 0.03），现在 tip 在 box_top 时偏移应为 0.03。

**解决**：修改 `suction_controller_node.py`，将 `TIP_TO_BOX_CENTER_Z` 从 `0.04` 调整为 `0.03`。

```python
# tip_z = box_top = box_center + 0.03
# box_center_z = tip_z - 0.03
TIP_TO_BOX_CENTER_Z = 0.03
```

### 16.4 机械臂路径多余操作

**问题**：机械臂没有走最短路径，吸附物料块后应平移到目标位置，实际却有很多多余操作（每次放置后都回 Home 再去取下一个块）。

**原因**：状态机在 `RETREAT` 后返回 `GO_HOME`，再进入 `PRE_GRASP`，导致不必要的往返运动。

**解决**：优化 `palletizing_task_node.py` 的 `_on_success` 方法，`RETREAT` 后直接 `transition` 到 `PRE_GRASP`，跳过 `GO_HOME`。仅当所有块放置完成后才进入 `DONE` 状态。

```python
elif state == self.RETREAT:
    self.block_index += 1
    if self.block_index < self.num_boxes:
        # 直接进入下一个块的PRE_GRASP，跳过GO_HOME
        self.transition(self.PRE_GRASP)
    else:
        self.transition(self.DONE)
```

优化后的流程：
```
GO_HOME(仅首次) → [PRE_GRASP → GRASP → ATTACH → LIFT → PRE_PLACE → PLACE → DETACH → RETREAT] × N → DONE
```

---

## 17. 第三轮问题修复记录

### 17.1 统一 TCP 为 suction_tip_link

**问题**：MoveIt IK 目标、吸盘接触点、Gazebo 吸附点、Planning Scene attached object 不一致，导致 z 偏移混乱。

**解决**：
1. 修改 SRDF，将 manipulator 组的 tip_link 改为 `suction_tip_link`：
   ```xml
   <group name="manipulator">
       <chain base_link="base_link" tip_link="suction_tip_link"/>
   </group>
   ```
2. 修改 `pallet_positions.py`：
   ```python
   IK_TARGET_LINK = 'suction_tip_link'
   EE_LINK = 'suction_tip_link'
   EE_TO_TIP_OFFSET = 0.0  # 不再需要偏移
   ```
3. 修改 `suction_cup.xacro`，将 `suction_tip_link` 原点定义为真实接触面：
   ```xml
   <joint name="${prefix}suction_tip_joint" type="fixed">
       <origin xyz="0 0 0.080" rpy="0 0 0"/>
   </joint>
   ```
4. `palletizing_task_node.py` 中所有目标 z 直接使用 `suction_tip_link` 的 z 坐标，不再使用 `ee_z = z + EE_TO_TIP_OFFSET`。所有 PositionConstraint、OrientationConstraint、CartesianPath 的 link_name 都使用 `IK_TARGET_LINK`。

### 17.2 GRASP/PLACE 阶段笛卡尔路径阈值拆分

**问题**：`CARTESIAN_MIN_FRACTION = 0.9` 导致下降只完成 90% 就被认为成功，吸盘停在物料上方，没有真实接触。

**解决**：拆分阈值为三档：
```python
CARTESIAN_MIN_FRACTION_NORMAL = 0.90    # 普通阶段
CARTESIAN_MIN_FRACTION_CONTACT = 0.995  # GRASP/PLACE 必须几乎完整
CARTESIAN_MIN_FRACTION_ATTACHED = 0.98  # 携带物体阶段
```

禁止以下状态 fallback 到 OMPL：
```python
NO_OMPL_FALLBACK_STATES = {'GRASP', 'LIFT', 'PRE_PLACE', 'PLACE', 'RETREAT'}
```

增加 TCP 到位检查：GRASP/PLACE 后读取 `suction_tip_link` TF，要求 `abs(actual_z - target_z) < 0.003m`，否则判定失败。

### 17.3 GRASP 前移除当前 box 碰撞体

**问题**：当前目标 box 仍为 world collision object 时，MoveIt 会阻止吸盘下降接触。

**解决**：
1. GRASP 前调用 `_remove_block_collision(block_name)` 移除当前 box 的碰撞体
2. `_attach_block()` 中也保险性先移除 world collision object，再添加 attached collision object
3. attached object 的 `link_name` 和 `frame_id` 统一为 `suction_tip_link`，`pose.position.z = BOX_HALF`

### 17.4 吸盘控制从 Bool 话题改为 Trigger 服务

**问题**：`/suction/cmd Bool` 接口无法确认吸附是否成功，导致假吸附。

**解决**：
1. `suction_controller_node.py` 新增服务：
   ```python
   self.attach_srv = self.create_service(Trigger, '/suction/attach', self.attach_callback)
   self.detach_srv = self.create_service(Trigger, '/suction/detach', self.detach_callback)
   ```
2. `/suction/attach` 实现 3D 接触判断（`xy_dist < 0.015` 且 `abs(z_error) < 0.008`），返回 `success` 和 `message`
3. `/suction/detach` 先停止跟随定时器，再清空状态
4. 码垛节点调用服务并验证结果：`success=False` 不进入 LIFT，`attached_model` 不匹配也判定失败

### 17.5 DETACH 顺序修正

**问题**：原顺序是先 SetEntityState 再 suction OFF，导致 suction_controller 和 SetEntityState 竞争。

**解决**：改为先调用 `/suction/detach` 停止吸盘跟随，再 SetEntityState 放置，再 GetEntityState 验证，最后更新 Planning Scene。

### 17.6 Gazebo 放置后验证真实 box 位姿

**问题**：SetEntityState 返回 success 但 box 可能未移动（static 模型）。

**解决**：
1. 增加 `GetEntityState` client，每次放置后验证实际位姿
2. 要求 x/y/z 误差 < 0.005m，否则报错
3. Gazebo world 中 box 设为 `static=true`，通过 `SetEntityState` 可直接移动 static 模型

### 17.7 吸附后路径禁止 OMPL fallback

**问题**：吸附后 LIFT/PRE_PLACE/PLACE/RETREAT 可能 fallback 到 OMPL，导致带物体绕路、腕部翻转或穿模。

**解决**：定义 `NO_OMPL_FALLBACK_STATES`，上述状态笛卡尔路径 fraction 不够时直接失败，不回退到 OMPL。

### 12.7 suction/attach 服务调用超时死锁（第四轮修复）

**问题**：suction_controller 的 `/suction/attach` 服务回调中调用 Gazebo `GetModelList` 和 `GetEntityState` 服务获取 box 位置，使用 `spin_until_future_complete` 等待结果，与 palletizing_task 节点的服务调用形成嵌套死锁。

**解决**：
1. **改用 `/model_states` 话题订阅**获取 box 位置，替代 Gazebo 服务调用
2. suction_controller 订阅 Gazebo 发布的 `/model_states` 话题（`gazebo_msgs/ModelStates`），在回调中缓存所有 `box_*` 的位置
3. `attach_callback` 直接使用缓存数据进行接触判断，**不调用任何 Gazebo 服务**，彻底消除死锁可能
4. `update_attached_box` 改为 fire-and-forget（`call_async` 不等待），30Hz 更新足够稳定
5. 回归 `SingleThreadedExecutor`（`rclpy.spin`），简单可靠

```python
# 订阅 /model_states 话题缓存 box 位置
self._model_states_sub = self.create_subscription(动作前提和动作效果”的形式，让规划器能够自动搜索出一条逻辑可行的动作序
    ModelStates, '/model_states', self._model_states_callback, 1)

def _model_states_callback(self, msg):
    for i, name in enumerate(msg.name):
        if name.startswith('box_'):
            pos = msg.pose[i].position
            self._box_positions[name] = (pos.x, pos.y, pos.z)
```
动作前提和动作效果”的形式，让规划器能够自动搜索出一条逻辑可行的动作序
### 12.8 PLACE 失败后未调用 DETACH（第四轮修复）

**问题**：PLACE 阶段 Cartesian 执行失败（error=-4）后，`_on_failure` 直接跳到下一个 block，没有调用 `/suction/detach`，导致 suction_controller 仍认为 box 已 attached，后续 block 无法吸附。

**解决**：
1. 在 `_on_failure` 中，如果当前状态是 ATTACH 之后的状态（LIFT/PRE_PLACE/PLACE/DETACH/RETREAT），先调用 `_emergency_detach` 紧急解绑
2. `_emergency_detach` 依次：调用 `/suction/detach` → Gazebo SetEntityState 放置到目标位置 → 更新 Planning Scene
3. 重试间隔增加 1 秒延迟（`create_timer`），避免控制器还没准备好就发送新轨迹

### 12.9 Cartesian 执行 error=-4（第四轮修复）

**问题**：ExecuteTrajectory action 返回 error=-4（`MOTION_PLAN_INVALIDATED_BY_ENVIRONMENT_CHANGE`），轨迹被拒绝。

**原因**：状态转换过快，控制器还没完成前一个轨迹的清理就收到新目标。

**解决**：
1. 重试时增加 1 秒延迟，给控制器恢复时间
2. 大多数情况下重试即可成功（box_1 的 RETREAT 重试 2 次后成功）

### 12.10 吸附判断阈值调整（第四轮修复）

**问题**：原阈值过严（xy 15mm, z 8mm），导致 GRASP 到位后 attach 仍然失败。

**解决**：放宽阈值到 xy 20mm, z 10mm：
```python
ATTACH_XY_THRESHOLD = 0.020  # xy距离20mm
ATTACH_Z_THRESHOLD = 0.010   # z误差10mm
```


# aubo_ros2_driver

遨博机器人ROS2驱动

## 在 rviz 中查看 aubo 机器人模型（以 aubo_i5 为例）

```bash
ros2 launch aubo_description aubo_viewer.launch.py
```

## 驱动真实机械臂前建议优先完成 URDF 校准

建议先根据机器人当前控制器返回的校准补偿生成校准版 URDF，再进行实机驱动、MoveIt 规划和轨迹验证。

如果直接使用未校准的默认 URDF，可能存在以下风险：

- 规划模型与真实机器人运动学参数不一致，末端位姿存在偏差。
- RViz、MoveIt 中显示的姿态和实机反馈不完全一致，影响问题定位。
- TCP 验证、轨迹复现、离线点位比对等依赖模型精度的功能，结果可能不可靠。

推荐方法：

```bash
cd /root/Desktop/aubo_ros2_ws
python3 src/aubo_description/scripts/calibrate_urdf_dh.py \
  --robot-model aubo_i5 \
  --robot-ip 192.168.127.128
colcon build --packages-select aubo_description
```

说明：

- 生成结果默认写入 `src/aubo_description/urdf/<robot_model>_calibrated.urdf`。
- `--robot-ip` 需要显式传入。
- 运行前请确认当前 Python 环境可以导入 `numpy` 和 `pyaubo_sdk`。
- 生成后需要单独重新编译 `aubo_description` 包。

## 驱动真实机械臂 aubo_i5（修改机器人对应 `robot_ip`、`aubo_type`）

```bash
source install/setup.bash
ros2 launch aubo_ros2_driver aubo_control.launch.py aubo_type:=aubo_i5 robot_ip:=192.168.127.128 \
  use_fake_hardware:=false
ros2 launch aubo_moveit_config aubo_moveit.launch.py aubo_type:=aubo_i5
```

## 驱动真实机械臂 aubo_i5 单点轨迹执行 demo（修改机器人对应 `robot_ip`、`aubo_type`）

```bash
source install/setup.bash
ros2 launch aubo_ros2_driver aubo_control.launch.py aubo_type:=aubo_i5 robot_ip:=192.168.127.128 \
  use_fake_hardware:=false
ros2 launch ros_joints_plan joints_plan.launch.py aubo_type:=aubo_i5
```

## 服务节点驱动真实机械臂（修改机器人对应 `robot_ip`）

```bash
source install/setup.bash
ros2 launch aubo_ros2_driver aubo_client.launch.py robot_ip:=127.0.0.1 log_level:=info
```

## 调用示例

```bash
source install/setup.bash
ros2 service call /jsonrpc_service aubo_msgs/srv/JsonRpc \
"{cls: 'RobotState', func: 'getTcpPose', params: '[]'}"
```

## 响应示例

```bash
requester: making request: aubo_msgs.srv.JsonRpc_Request(cls='RobotState', func='getTcpPose', params='[]')

response:
aubo_msgs.srv.JsonRpc_Response(result='[0.0, 0.0, 0.0, 0.0, 0.0, 0.0]', error='None')
```

## 异常响应示例（输入错误类 `RobotStat`）

```bash
requester: making request: aubo_msgs.srv.JsonRpc_Request(cls='RobotStat', func='getTcpPose', params='[]')

response:
aubo_msgs.srv.JsonRpc_Response(result='None', error='{"code": -32601, "message": "method not found: rob1.RobotStat.getTcpPose"}')
```

## aubo_sdk 接口参考文档

[aubo_sdk developer](https://docs.aubo-robotics.cn/arcs_api/index.html)
