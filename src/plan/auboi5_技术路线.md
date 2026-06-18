# Aubo i5 视觉码垛系统 — 完整技术路线

---

## 一、项目概述

基于 ROS2 Humble + MoveIt2 + Gazebo 11 仿真环境，实现 Aubo i5 六轴机械臂配合吸盘末端执行器，完成 4 个物料块（6cm 立方体）从 Pick 区域到 Place 区域的 2×2 一层码垛任务。当前使用伪视觉方案（spawn_boxes_node 直接传递物料块位置），后续将接入真视觉（颜色分割 + 深度图）和 VLM 策略规划。

---

## 二、系统架构

```
┌─────────────────────────────────────────────────────────────────┐
│                        Gazebo 11 仿真环境                        │
│  ┌──────────┐  ┌──────┐  ┌──────┐  ┌──────┐  ┌──────┐        │
│  │ Aubo i5  │  │box_0 │  │box_1 │  │box_2 │  │box_3 │        │
│  │ 机械臂    │  │(随机)│  │(随机)│  │(随机)│  │(随机)│        │
│  └──────────┘  └──────┘  └──────┘  └──────┘  └──────┘        │
│  ┌──────────────┐                                               │
│  │overhead_camera│  RGB-D 相机 (1.5m 高度，朝下)                │
│  └──────────────┘                                               │
│       IFRA LinkAttacher (fixed joint)                           │
└───────┬─────────────────────────────────────────────────────────┘
        │
┌───────┼─────────────────────────────────────────────────────────┐
│       │              ROS2 节点层                                  │
│  ┌────┴──────────────┐  ┌──────────────────────┐                │
│  │ palletizing_task  │  │ suction_controller   │                │
│  │ (状态机主节点)      │  │ (IFRA fixed joint)   │                │
│  └────┬──────────────┘  └──────────────────────┘                │
│  ┌────┴──────────────┐  ┌──────────────────────┐                │
│  │ spawn_boxes_node  │  │ vision_node          │                │
│  │ (随机spawn+伪视觉) │  │ (ArUco检测，待启用)    │                │
│  └───────────────────┘  └──────────────────────┘                │
│       │                                                  │
│  ┌────┴──────────────────────────────────────────────┐   │
│  │              MoveIt2 move_group                    │   │
│  │  OMPL(RRTConnect) | CartesianPath | PlanningScene │   │
│  └────┬──────────────────────────────────────────────┘   │
│  ┌────┴──────────────────────────────────────────────┐   │
│  │         ros2_control (Gazebo Hardware Interface)   │   │
│  │  joint_trajectory_controller | joint_state_broadcaster│
│  └───────────────────────────────────────────────────┘   │
└─────────────────────────────────────────────────────────┘
```

---

## 三、快速启动

### 方式一：分步启动（推荐，便于调试）

```bash
# 终端1：Gazebo 仿真环境
cd ~/aubo_ros2_ws && source /opt/ros/humble/setup.bash && source install/setup.bash && \
ros2 launch aubo_gazebo palletizing.launch.py

# 终端2：MoveIt2（等 Gazebo 加载完成后）
cd ~/aubo_ros2_ws && source /opt/ros/humble/setup.bash && source install/setup.bash && \
ros2 launch aubo_moveit_config aubo_moveit.launch.py use_sim_time:=true

# 终端3：随机 spawn 物料块
cd ~/aubo_ros2_ws && source /opt/ros/humble/setup.bash && source install/setup.bash && \
ros2 run aubo_palletizing spawn_boxes_node

# 终端4：吸盘控制器
cd ~/aubo_ros2_ws && source /opt/ros/humble/setup.bash && source install/setup.bash && \
ros2 run aubo_palletizing suction_controller_node

# 终端5：码垛任务（伪视觉模式）
cd ~/aubo_ros2_ws && source /opt/ros/humble/setup.bash && source install/setup.bash && \
ros2 run aubo_palletizing palletizing_task_node --ros-args -p use_vision:=true
```

### 方式二：一键启动

```bash
cd ~/aubo_ros2_ws && source /opt/ros/humble/setup.bash && source install/setup.bash && \
ros2 launch aubo_palletizing vision_palletizing.launch.py
```

### 启动顺序

1. **Gazebo** → 加载仿真世界、机械臂、相机、IFRA LinkAttacher 插件
2. **MoveIt2** → 依赖 `/joint_states`，等 Gazebo 完全加载后启动
3. **spawn_boxes_node** → 随机生成 4 个 box，发布位置到 `/palletizing/detected_blocks`
4. **suction_controller_node** → 提供 attach/detach 服务
5. **palletizing_task_node** → 订阅 detected_blocks 获取位置，执行码垛

### 调试命令

```bash
ros2 topic echo /palletizing/spawn_result --once      # spawn 结果
ros2 topic echo /palletizing/detected_blocks --once   # 视觉检测结果
ros2 topic echo /palletizing/state                     # 状态机当前状态
ros2 run tf2_ros tf2_echo world camera_link            # 相机 TF
ros2 topic list | grep camera                          # 相机话题
rqt_image_view                                         # 查看相机画面
```

---

## 四、ROS2 话题与服务

### 4.1 话题

| 话题 | 类型 | 发布者 | 订阅者 | 说明 |
|------|------|--------|--------|------|
| `/palletizing/detected_blocks` | `PoseArray` | spawn_boxes_node | palletizing_task_node | 物料块位姿（伪视觉） |
| `/palletizing/spawn_result` | `String` | spawn_boxes_node | - | spawn 结果通知 |
| `/palletizing/state` | `String` | palletizing_task_node | - | 状态机当前状态 |
| `/camera/rgb/image_raw` | `Image` | Gazebo 相机插件 | vision_node | RGB 图像 |
| `/camera/depth/image_raw` | `Image` | Gazebo 相机插件 | vision_node | 深度图 |
| `/camera/rgb/camera_info` | `CameraInfo` | Gazebo 相机插件 | vision_node | 相机内参 |
| `/joint_states` | `JointState` | ros2_control | palletizing_task_node | 关节状态 |
| `/model_states` | `ModelStates` | Gazebo | suction_controller_node | 模型位置 |

### 4.2 服务

| 服务 | 类型 | 提供者 | 说明 |
|------|------|--------|------|
| `/suction/attach` | `std_srvs/Trigger` | suction_controller_node | 绑定最近 box |
| `/suction/detach` | `std_srvs/Trigger` | suction_controller_node | 解绑 box |
| `ATTACHLINK` | `AttachLink` | IFRA_LinkAttacher | Gazebo fixed joint |
| `DETACHLINK` | `DetachLink` | IFRA_LinkAttacher | 删除 fixed joint |
| `/spawn_entity` | `SpawnEntity` | Gazebo | 动态生成模型 |
| `/set_entity_state` | `SetEntityState` | Gazebo | 设置模型位姿 |
| `/get_entity_state` | `GetEntityState` | Gazebo | 获取模型位姿 |
| `/move_action` | `MoveGroup` | MoveIt2 | OMPL 规划+执行 |
| `/compute_cartesian_path` | `GetCartesianPath` | MoveIt2 | 笛卡尔路径计算 |
| `/apply_planning_scene` | `ApplyPlanningScene` | MoveIt2 | 更新碰撞场景 |

### 4.3 TF 树

```
world
├── base_link → shoulder_Link → upperArm_Link → foreArm_Link → wrist1_Link → wrist2_Link → wrist3_Link → ee_link
│                                                                                                        → suction_cup_link → suction_tip_link
└── camera_link (静态 TF，由 spawn_boxes_node 发布)
    位置: (0.40, -0.15, 1.5)
    朝向: pitch=π (朝下)，四元数=(0, 1, 0, 0)
```

---

## 五、硬件模型

### 5.1 机械臂：Aubo i5

- **类型**：6 轴协作机械臂
- **关节链**：`base_link → shoulder_Link → upperArm_Link → foreArm_Link → wrist1_Link → wrist2_Link → wrist3_Link → ee_link`
- **关节名称**：`shoulder_joint, upperArm_joint, foreArm_joint, wrist1_joint, wrist2_joint, wrist3_joint`
- **Home 位置**：所有关节角度为 0°，机械臂竖直向上
- **URDF**：`aubo_description/urdf/aubo_i5.urdf.xacro`，通过 xacro 宏系统生成

### 5.2 吸盘末端执行器

URDF 定义在 `aubo_description/urdf/xacro/inc/suction_cup.xacro`：

```
ee_link (wrist3_Link末端)
  └── suction_cup_joint (fixed, origin xyz="0 0 0")
       └── suction_cup_link (圆柱体, r=2cm, h=7.5cm)
            └── suction_tip_joint (fixed, origin xyz="0 0 0.080")
                 └── suction_tip_link (接触面, r=1.8cm, h=0.5cm)
```

- `ee_link` 到 `suction_tip_link` 的 z 偏移：**0.080m**（7.5cm 杆 + 0.5cm 橡胶片）
- **TCP 统一为 `suction_tip_link`**：MoveIt IK 目标、Planning Scene attached object、Gazebo 吸附点全部以此为基准
- 启用时通过 xacro 参数 `use_suction_cup:=true` 加载

### 5.3 物料块

- **尺寸**：0.06m × 0.06m × 0.06m（6cm 立方体）
- **命名**：box_0 ~ box_3（与 ArUco marker ID 对应）
- **颜色**：蓝色(box_0)、绿色(box_1)、橙色(box_2)、粉色(box_3)
- **质量**：0.5kg（model.sdf 中定义）
- **属性**：`static=false`，启用物理引擎重力控制
- **位置**：随机生成（spawn_boxes_node），区域 x∈[0.25,0.55], y∈[-0.30,-0.05]，最小间距 0.10m
- **SDF 模型**：`aubo_gazebo/models/box/model.sdf`，碰撞尺寸 0.1m（含 padding）

### 5.4 俯视 RGB-D 相机

- **位置**：(0.40, -0.15, 1.5)，Pick 区域中心正上方 1.5m
- **朝向**：pitch=π（朝下），z 轴指向世界 -z 方向
- **参数**：640×480, FOV 60°, 10Hz
- **话题**：`/camera/rgb/image_raw`, `/camera/depth/image_raw`, `/camera/rgb/camera_info`
- **定义位置**：`palletizing.world` 中直接定义

---

## 六、场景布局

### 6.1 坐标系

- **world 原点**：机械臂 base_link 位置，地面 z=0
- **物料块中心 z**：`BOX_HALF = 0.03m`（放在地面上）
- **物料块顶部 z**：`BOX_TOP_Z = 0.06m`

### 6.2 Pick 区域

物料块由 spawn_boxes_node 随机生成，区域范围：
- x: [0.25, 0.55]
- y: [-0.30, -0.05]
- 最小间距：0.10m（中心距）

### 6.3 Place 区域（2×2 码放）

| 物料块 | x (m) | y (m) | z (m) |
|--------|-------|-------|-------|
| box_0  | 0.35  | 0.15  | 0.03  |
| box_1  | 0.35  | 0.21  | 0.03  |
| box_2  | 0.41  | 0.15  | 0.03  |
| box_3  | 0.41  | 0.21  | 0.03  |

间距 = 0.06m（紧密排列，空间利用率优先）

### 6.4 各阶段高度

| 阶段 | z 坐标 (m) | 说明 |
|------|-----------|------|
| PRE_GRASP_Z | 0.14 | 物料块顶部上方 8cm |
| GRASP_Z | 0.065 | 吸盘在物料块上方 5mm 处 |
| LIFT_Z | 0.18 | 物料块顶部上方 12cm |
| PRE_PLACE_Z | 0.14 | 目标位置上方 8cm |
| PLACE_Z | 0.065 | 吸盘在目标位置上方 5mm 处 |
| SAFE_TRANSIT_Z | 0.21 | 安全过渡高度 |

**5mm 间隙设计**：GRASP/PLACE 时吸盘不直接接触 box，而是在上方 5mm 处操作。attach 前通过 SetEntityState 将 box 精确对齐到吸盘正下方，避免 fixed joint 创建时物理引擎拉扯导致 box 抽搐。

---

## 七、末端执行器朝向

吸盘沿 `ee_link` 的 z 轴延伸。要使吸盘从上而下接触物料，需要 `ee_link` 的 z 轴指向 base 坐标系的 -z 方向（朝下）。

```python
EE_ORIENTATION_DOWN = (1.0, 0.0, 0.0, 0.0)  # RPY = (180°, 0°, 0°)
```

**注意**：Home 位置（所有关节 0°）时 `ee_link` 朝向为 `(0.5, -0.5, 0.5, 0.5)`，对应 RPY = (90°, -90°, 0°)，此时吸盘水平朝前，不是朝下。码垛时需要弯曲手腕关节使吸盘朝下。

MoveIt2 的 IK 求解目标统一为 `suction_tip_link`（SRDF 配置 `tip_link="suction_tip_link"`），所有目标位姿的 z 坐标直接代表 `suction_tip_link` 的位置，无需偏移。

```python
IK_TARGET_LINK = 'suction_tip_link'
EE_LINK = 'suction_tip_link'
EE_TO_TIP_OFFSET = 0.0  # 不再需要偏移
```

---

## 八、状态机流程

对每个物料块执行以下流程：

```
GO_HOME(仅首次) → PRE_GRASP → GRASP → ATTACH → LIFT → PRE_PLACE → PLACE → DETACH → RETREAT → PRE_GRASP(下一个) / DONE
```

| 步骤 | 状态 | 规划方式 | 说明 |
|------|------|---------|------|
| 0 | GO_HOME | OMPL 关节空间 | 回 Home（仅首次启动时执行一次） |
| 1 | PRE_GRASP | RRTConnect(第1块) / Cartesian安全过渡(第2块起) | 到物料上方 PRE_GRASP_Z |
| 2 | GRASP | 笛卡尔直线 | 垂直下降到 GRASP_Z（禁止 OMPL fallback） |
| 3 | ATTACH | /suction/attach | 先 detach 清理残留，再 SetEntityState 对齐，再 attach |
| 4 | LIFT | 笛卡尔直线 | 垂直抬升到 LIFT_Z（执行失败时 OMPL fallback） |
| 5 | PRE_PLACE | 笛卡尔直线 | 安全高度过渡到目标上方（OMPL fallback 允许） |
| 6 | PLACE | 笛卡尔直线 | 垂直下降到 PLACE_Z（禁止 OMPL fallback） |
| 7 | DETACH | /suction/detach + Gazebo | 先 SetEntityState 精确放置，再 detach，再重新定位 |
| 8 | RETREAT | 笛卡尔直线 | 垂直退回安全高度 |

**优化**：RETREAT 后直接进入下一个块的 PRE_GRASP，跳过 GO_HOME，减少多余运动。

**安全检查**：GRASP/PLACE 后验证 TCP 实际到位（suction_tip_link z 误差 < 6mm），attach 失败不进入 LIFT。

---

## 九、运动规划技术细节

### 9.1 OMPL 规划

**适用步骤**：GO_HOME、PRE_GRASP（仅第 1 块）

**规划器**：RRTConnectkConfigDefault（快速双向 RRT，优先速度而非最优路径）

**规划参数**：
```python
PRE_GRASP_PLANNER_ID = 'RRTConnectkConfigDefault'
PRE_GRASP_PLANNING_TIME = 5.0
PRE_GRASP_PLANNING_ATTEMPTS = 10
PLANNING_TIME = 4.0
NUM_PLANNING_ATTEMPTS = 10
MAX_VELOCITY_SCALE = 0.5
MAX_ACCELERATION_SCALE = 0.5
```

**约束**：
- **目标约束**：PositionConstraint 容差 5mm，OrientationConstraint x/y 轴 0.05rad、z 轴 0.10rad
- **无路径约束**：移除了 path_constraints，OMPL 采样规划器与路径朝向约束配合不佳

**RRTstar 参数**（ompl_planning.yaml，备用）：
```yaml
goal_bias: 0.1
delay_collision_checking: 1
```

### 9.2 笛卡尔直线规划

**适用步骤**：GRASP、LIFT、PLACE、RETREAT、PRE_PLACE、PRE_GRASP（第 2 块起）

**接口**：GetCartesianPath Service (`/compute_cartesian_path`) + ExecuteTrajectory Action (`/execute_trajectory`)

**参数**：
```python
CARTESIAN_MAX_STEP = 0.005       # 5mm 插值步长
CARTESIAN_JUMP_THRESH = 2.0      # jump 检测阈值
CARTESIAN_MIN_FRACTION_NORMAL = 0.90
CARTESIAN_MIN_FRACTION_CONTACT = 0.90    # GRASP/PLACE
CARTESIAN_MIN_FRACTION_ATTACHED = 0.90   # 携带物体阶段
CARTESIAN_MIN_FRACTION_PRE_GRASP_TRANSIT = 0.95
```

**OMPL Fallback 策略**：
```python
NO_OMPL_FALLBACK_STATES = {'GRASP', 'PLACE'}  # 必须垂直直线运动
# LIFT/PRE_PLACE/RETREAT 允许 OMPL fallback
# LIFT 执行失败(error=-4)时直接 OMPL fallback
```

**TCP 到位检查**：GRASP/PLACE 执行后验证 `suction_tip_link` 实际 z 坐标，误差 < 6mm。

### 9.3 关节空间规划

**适用步骤**：GO_HOME

如果当前关节位置已经接近目标（最大误差 < 0.05rad），直接跳过执行。

---

## 十、吸盘绑定机制

### 10.1 IFRA LinkAttacher

通过 Gazebo fixed joint 物理绑定，不模拟真空吸附：
- **绑定**：创建 fixed joint，物理引擎自动跟随，无震荡
- **解绑**：删除 fixed joint，box 恢复自由体，受重力落地面

**IFRA LinkAttacher 使用全局变量 `IsAttached`**，一次只能绑定一个 joint，符合码垛场景。

### 10.2 Attach 流程

1. **安全 detach**：先调用 `/suction/detach` 确保吸盘空闲（防止残留绑定导致 "already attached"）
2. **临时移除碰撞体**：移除当前 box 和已放置 box 的碰撞体，避免 MoveIt 误判
3. **SetEntityState 对齐**：将 box 精确移动到吸盘正下方（box 顶部与吸盘齐平）
4. **调用 `/suction/attach`**：IFRA LinkAttacher 创建 fixed joint
5. **MoveIt2 更新**：添加 attached collision object
6. **恢复碰撞体**：恢复之前临时移除的已放置 box 碰撞体
7. **延迟 1.0s**：确保 Gazebo attach 稳定后进入 LIFT

### 10.3 Detach 流程

1. **SetEntityState 精确放置**：box 仍被固定，先定位到目标位置
2. **调用 `/suction/detach`**：删除 fixed joint，box 恢复重力
3. **SetEntityState 重新定位**：防止物理碰撞导致 box 弹开
4. **GetEntityState 验证**：检查放置位置误差
5. **MoveIt2 更新**：解绑 + 添加到目标位置作为 world collision object

### 10.4 Suction Controller 关键参数

```python
robot_model_name = 'aubo'        # Gazebo 中机器人模型名
robot_link_name = 'wrist3_Link'  # 物理引擎中实际存在的 link
box_link_name = 'link'           # box 的 link 名
ATTACH_XY_THRESHOLD = 0.06       # xy 距离阈值 60mm
ATTACH_Z_THRESHOLD = 0.02        # z 误差阈值 20mm
```

> `robot_link_name` 必须使用 `wrist3_Link`，因为 `suction_cup_link` 和 `suction_tip_link` 通过 fixed joint 连接到 `wrist3_Link`，Gazebo 物理引擎会将它们合并到父 link。

---

## 十一、碰撞体管理策略

### 11.1 临时移除规则

| 阶段 | 移除对象 | 原因 |
|------|---------|------|
| GRASP | 当前 box | 允许吸盘接触 |
| LIFT | 未拾取 box | 避免 MoveIt 误判碰撞 |
| PRE_PLACE | 未拾取 box + 已放置 box | 安全高度确保物理不碰撞 |
| PLACE | 已放置 box | attached box 与相邻 box 间距小，MoveIt padding 误判 |
| RETREAT | 已放置 box | 垂直上升时可能碰撞检测冲突 |

### 11.2 恢复时机

- **已放置 box**：在 ATTACH 成功后恢复（`_restore_placed_blocks`）
- **所有临时移除**：在 DETACH 完成后恢复（`_restore_all_temp_blocks`）

---

## 十二、伪视觉机制

### 12.1 当前方案

spawn_boxes_node 同时承担两个角色：
1. **随机生成器**：生成随机位置并 spawn box 到 Gazebo
2. **伪视觉**：将 spawn 位置发布到 `/palletizing/detected_blocks`（PoseArray 格式）

palletizing_task_node 订阅该话题获取 box 位置，而非使用写死的 `BLOCK_INITIAL_POSES`。

### 12.2 PoseArray 编码规则

```python
# header.frame_id 存放 box 名称（逗号分隔）
msg.header.frame_id = 'box_0,box_1,box_2,box_3'
# poses 列表按名称排序，一一对应
msg.poses = [pose_box_0, pose_box_1, pose_box_2, pose_box_3]
```

### 12.3 视觉模式启动

```bash
ros2 run aubo_palletizing palletizing_task_node --ros-args -p use_vision:=true
```

- 收到视觉数据后自动启动码垛
- 30 秒超时后 fallback 到预定义位姿
- `_get_block_pose()` 优先使用视觉位姿，fallback 到 `BLOCK_INITIAL_POSES`
- `_fallback_to_ompl()` 中也通过 `_get_block_pose()` 获取位置，确保视觉模式下路径回退正确

### 12.4 vision_node 状态

vision_node（ArUco 检测）已实现但当前未启用，原因：
- Gazebo 中 ArUco 标记材质路径未正确配置，标记不可见
- 相机深度图在无头模式下可能不可用

---

## 十三、关节限制配置

MoveIt2 关节限制由三层配置决定（优先级从低到高）：

### 第一层：URDF / ros2_control（物理硬限制）

文件：`aubo_description/urdf/xacro/inc/aubo.ros2_control.xacro`

| 关节 | min (rad) | max (rad) |
|------|-----------|-----------|
| shoulder_joint | -2π | 2π |
| upperArm_joint | -2π | 2π |
| foreArm_joint | -2.41 | 2.41 |
| wrist1_joint | -2.66 | 2.66 |
| wrist2_joint | -2π | 2π |
| wrist3_joint | -2.23 | 2.23 |

### 第二层：joint_limits.yaml（运动规划限制，覆盖 URDF）

文件：`aubo_moveit_config/config/joint_limits.yaml`

```yaml
default_velocity_scaling_factor: 1.0
default_acceleration_scaling_factor: 0.1

joint_limits:
  wrist3_joint:
    has_position_limits: true
    min_position: -3.14159   # 限制到 ±π，防止 IK 等效解跳变
    max_position: 3.14159
  # 其他关节保持 URDF 默认值
```

### 第三层：代码运行时参数

```python
self._move_group.set_max_velocity_scaling_factor(0.3)
self._move_group.set_max_acceleration_scaling_factor(0.1)
```

**修改生效**：URDF 需重启 Gazebo+MoveIt2；yaml 只需重启 MoveIt2；代码只需重启 task_node。

---

## 十四、MoveIt2 配置

### 14.1 运动学求解器

文件：`aubo_moveit_config/config/kinematics.yaml`

```yaml
manipulator:
    kinematics_solver: kdl_kinematics_plugin/KDLKinematicsPlugin
    kinematics_solver_search_resolution: 0.005
    kinematics_solver_timeout: 0.5
    kinematics_solver_attempts: 5
```

### 14.2 SRDF 语义机器人描述

文件：`aubo_moveit_config/config/aubo_i5.srdf`

- **manipulator 组**：chain `base_link → ee_link`
- **endeffector 组**：`ee_link`
- **虚拟关节**：`fixed_base`（world → base_link）
- **末端执行器**：`moveit_ee`（parent_link=ee_link）

> 注意：SRDF 中 manipulator chain 的 tip_link 是 `ee_link`，但代码中 IK 目标统一使用 `suction_tip_link`。

### 14.3 OMPL 规划器配置

文件：`aubo_moveit_config/config/ompl_planning.yaml`

- 默认规划器：`RRTConnectkConfigDefault`
- 可用规划器：SBL, EST, LBKPIECE, BKPIECE, KPIECE, RRT, RRTConnect, RRTstar, TRRT, PRM, PRMstar
- `longest_valid_segment_fraction: 0.01`

### 14.4 控制器配置

文件：`aubo_moveit_config/config/moveit_controllers.yaml`

```yaml
controller_names:
  - joint_trajectory_controller
joint_trajectory_controller:
  action_ns: follow_joint_trajectory
  type: FollowJointTrajectory
  default: true
  joints: [shoulder_joint, foreArm_joint, upperArm_joint, wrist1_joint, wrist2_joint, wrist3_joint]
```

### 14.5 Pilz 笛卡尔限制

文件：`aubo_moveit_config/config/pilz_cartesian_limits.yaml`

```yaml
cartesian_limits:
  max_trans_vel: 1.0
  max_trans_acc: 2.25
  max_trans_dec: -5.0
  max_rot_vel: 1.57
```

---

## 十五、Gazebo 仿真配置

### 15.1 World 文件

文件：`aubo_gazebo/worlds/palletizing.world`

- 物理引擎：ODE，步长 0.001s
- 插件：`gazebo_ros_state`（SetEntityState/GetEntityState）、`gazebo_link_attacher`（IFRA LinkAttacher）
- 场景：地面 + 俯视相机（overhead_camera）
- box 不在 world 中写死，由 spawn_boxes_node 动态生成

### 15.2 ros2_control 配置

文件：`aubo_gazebo/config/aubo_controllers.yaml`

```yaml
controller_manager:
  ros__parameters:
    update_rate: 500  # Hz
    joint_state_broadcaster:
      type: joint_state_broadcaster/JointStateBroadcaster
    joint_trajectory_controller:
      type: joint_trajectory_controller/JointTrajectoryController

joint_trajectory_controller:
  ros__parameters:
    joints: [shoulder_joint, upperArm_joint, foreArm_joint, wrist1_joint, wrist2_joint, wrist3_joint]
    command_interfaces: [position]
    state_interfaces: [position, velocity]
    state_publish_rate: 100.0
    action_monitor_rate: 20.0
    allow_partial_joints_goal: false
```

### 15.3 Launch 启动链

`palletizing.launch.py` 启动顺序：
1. 设置 `GAZEBO_MODEL_PATH` 和 `GAZEBO_PLUGIN_PATH`
2. xacro 生成 robot_description（`use_gazebo:=true`, `use_suction_cup:=true`）
3. 启动 `robot_state_publisher`
4. 启动 Gazebo + 加载 palletizing.world
5. spawn 机械臂到 (0, 0, 0)
6. 依次加载 `joint_state_broadcaster` → `joint_trajectory_controller`

---

## 十六、关键设计决策

| 决策 | 原因 |
|------|------|
| RRTConnect 替代 RRTstar | 速度快，路径更直接，码垛场景不需要最优路径 |
| Cartesian 安全过渡 | PRE_GRASP 第 2 块起用多 waypoint 过渡，避免 OMPL 绕路 |
| 5mm 间隙 attach | 避免吸盘与 box 贴合太近导致 fixed joint 拉扯抽搐 |
| attach 前 detach | 防止残留绑定导致 "already attached" 死循环 |
| 碰撞体临时移除 | MoveIt 碰撞 padding 过于保守，紧密排列时误判碰撞 |
| 双次 SetEntityState 放置 | detach 后重新定位，防止物理碰撞导致 box 弹开 |
| 伪视觉方案 | ArUco 在 Gazebo 中不可见，spawn 位置直传更可靠 |
| BLOCK_NAMES 从 box_0 开始 | 与 ArUco marker ID 对应（0~3） |
| wrist3_Link 作为 attach link | Gazebo 物理引擎合并 fixed joint 子 link，suction_cup/tip 不独立存在 |
| KDL 运动学求解器 | MoveIt2 默认数值 IK，适用于 6 轴机械臂 |

---

## 十七、项目目录与文件说明

> 以下仅列出与码垛系统直接相关的核心文件，不含 plan 文件夹。

### aubo_palletizing/ — 码垛任务包

| 文件 | 作用 |
|------|------|
| `aubo_palletizing/palletizing_task_node.py` | 状态机主节点，控制 11 步码垛流程（规划、抓取、放置、状态转换） |
| `aubo_palletizing/suction_controller_node.py` | 吸盘控制器节点，通过 IFRA LinkAttacher 实现 box 的物理绑定/解绑 |
| `aubo_palletizing/spawn_boxes_node.py` | 随机生成物料块并 spawn 到 Gazebo，同时发布位置作为伪视觉输入 |
| `aubo_palletizing/vision_node.py` | 视觉检测节点（ArUco 标记识别，当前未启用） |
| `aubo_palletizing/pallet_positions.py` | 码垛参数定义模块（位置、高度、朝向、关节名等常量） |
| `config/palletizing_params.yaml` | 码垛参数配置文件（box 数量、尺寸、层数、行列） |
| `launch/palletizing.launch.py` | 非视觉码垛启动文件（spawn 固定位置 box + task_node） |
| `launch/vision_palletizing.launch.py` | 视觉码垛一键启动文件（含定时启动各节点） |
| `setup.py` | Python 包配置，定义 4 个 console_scripts 入口点 |
| `setup.cfg` | 包元数据配置 |
| `package.xml` | ROS2 包描述文件，声明依赖 |

### aubo_description/ — 机器人描述包

| 文件 | 作用 |
|------|------|
| `urdf/xacro/inc/aubo_ros2.xacro` | 顶层 xacro 文件，组合机器人宏、吸盘、ros2_control |
| `urdf/xacro/inc/aubo_ros2_macro.xacro` | Aubo 机器人 URDF 宏定义（关节、link、材质） |
| `urdf/xacro/inc/suction_cup.xacro` | 吸盘末端执行器 URDF 定义（suction_cup_link + suction_tip_link） |
| `urdf/xacro/inc/aubo.ros2_control.xacro` | ros2_control 硬件接口定义（Gazebo/Fake/Real 三种模式） |
| `urdf/xacro/inc/aubo.xacro` | Aubo 原始 xacro 入口（ROS1 兼容） |
| `urdf/xacro/inc/aubo_macro.xacro` | Aubo 原始 URDF 宏定义 |
| `urdf/aubo_i5.urdf.xacro` | Aubo i5 专用 xacro 入口 |
| `urdf/aubo_i5.urdf` | 生成的 Aubo i5 URDF 文件 |
| `meshes/aubo_i5_FB/` | Aubo i5 外壳网格模型（.DAE + .3ds） |
| `launch/aubo_viewer.launch.py` | RViz 可视化启动文件 |
| `rviz/view_robot.rviz` | RViz 配置文件 |

### aubo_gazebo/ — Gazebo 仿真包

| 文件 | 作用 |
|------|------|
| `worlds/palletizing.world` | 码垛仿真世界文件（物理引擎、地面、相机、IFRA 插件） |
| `launch/palletizing.launch.py` | 码垛 Gazebo 启动文件（加载 world + spawn 机械臂 + 控制器） |
| `launch/aubo_gazebo.launch.py` | 通用 Gazebo 启动文件 |
| `launch/aubo_gazebo_simple.launch.py` | 简化版 Gazebo 启动文件 |
| `config/aubo_controllers.yaml` | ros2_control 控制器配置（joint_trajectory_controller 等） |
| `models/box/model.sdf` | 物料块 SDF 模型定义（0.1m 碰撞盒、0.5kg） |
| `models/box/model.config` | 物料块模型配置 |
| `media/materials/scripts/aruco.material` | ArUco 标记材质脚本 |
| `media/materials/textures/aruco_marker_*.png` | ArUco 标记纹理图片（0~3） |

### aubo_moveit_config/ — MoveIt2 配置包

| 文件 | 作用 |
|------|------|
| `launch/aubo_moveit.launch.py` | MoveIt2 启动文件（move_group + RViz + 静态 TF） |
| `config/aubo_i5.srdf` | Aubo i5 语义机器人描述（组、末端执行器、碰撞禁用对） |
| `config/aubo_i5.srdf.xacro` | SRDF xacro 版本（支持 suction_cup 参数） |
| `config/aubo_robot.srdf.xacro` | 通用 SRDF xacro 入口 |
| `config/ompl_planning.yaml` | OMPL 规划器配置（RRTConnect 默认，含 11 种规划器） |
| `config/kinematics.yaml` | 运动学求解器配置（KDL，超时 0.5s） |
| `config/joint_limits.yaml` | 关节限制配置（速度、加速度、wrist3 位置限制 ±π） |
| `config/moveit_controllers.yaml` | MoveIt 控制器配置（joint_trajectory_controller） |
| `config/pilz_cartesian_limits.yaml` | Pilz 笛卡尔运动限制（速度、加速度） |
| `config/view_robot.rviz` | RViz 配置文件（MoveIt 插件） |
| `config/moveit.rviz` | RViz 配置文件（备选） |

### IFRA_LinkAttacher/ — Gazebo 物理绑定插件

| 文件 | 作用 |
|------|------|
| `ros2_LinkAttacher/src/gazebo_link_attacher.cpp` | Gazebo 插件源码，实现 ATTACHLINK/DETACHLINK 服务 |
| `linkattacher_msgs/srv/AttachLink.srv` | 绑定服务接口定义（model1/link1 + model2/link2） |
| `linkattacher_msgs/srv/DetachLink.srv` | 解绑服务接口定义 |
| `ros2_LinkAttacher/CMakeLists.txt` | 插件编译配置 |
| `linkattacher_msgs/CMakeLists.txt` | 消息包编译配置 |

### aubo_dashboard_msgs/ — 仪表板消息包

| 文件 | 作用 |
|------|------|
| `msg/ProgramState.msg` | 程序状态消息 |
| `msg/RobotMode.msg` | 机器人模式消息 |
| `msg/SafetyMode.msg` | 安全模式消息 |
| `srv/AddToLog.srv` | 日志添加服务 |
| `srv/GetLoadedProgram.srv` | 获取已加载程序服务 |
| `action/SetMode.action` | 设置模式动作 |

---

## 十八、下一阶段规划

详见 `src/plan/VLM+RL_plan.md`：

1. **真视觉定位**：颜色分割 + 深度图，替代伪视觉
2. **VLM 策略规划**：Qwen2.5-VL 场景理解 + 码垛策略
3. **遮挡处理**：深度图遮挡检测 + 拓扑排序抓取顺序
4. **RL 精密放置**：SAC 算法微调末端，实现紧密贴合
5. **系统集成**：VLM 规划 → MoveIt2 粗定位 → RL 精放置
