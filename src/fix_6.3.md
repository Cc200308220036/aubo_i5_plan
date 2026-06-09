# Aubo i5 码垛项目 - 技术路线与修改记录

> 整理日期: 2026-06-05
> 目标: ROS2 + MoveIt2 + Gazebo + Aubo i5 实现码垛仿真

---

## 一、技术路线

### 1.1 基础环境
- ROS2 Humble (Ubuntu 22.04)
- Gazebo Classic 11.10.2
- MoveIt2 (Humble)
- Aubo i5 机械臂

### 1.2 整体架构

```
┌─────────────┐     ┌──────────────────┐     ┌──────────────────┐
│  Gazebo 11   │────▶│ ros2_control     │────▶│ Joint Trajectory │
│  (物理仿真)  │     │ (控制器管理)      │     │ Controller       │
└─────────────┘     └──────────────────┘     └──────────────────┘
       │                                            ▲
       │                                            │
       ▼                                            │
┌─────────────┐     ┌──────────────────┐     ┌──────────────────┐
│  robot_state │────▶│  TF / joint_states│    │ palletizing_task │
│  _publisher  │     │  (状态发布)       │    │ _node (状态机)    │
└─────────────┘     └──────────────────┘     └──────────────────┘
                                                      │
                                                      ▼
                                              ┌──────────────────┐
                                              │ suction_controller│
                                              │ _node (吸盘附着)  │
                                              └──────────────────┘
```

### 1.3 码垛流程状态机

```
IDLE → HOME → APPROACH_PICK → PICK → RETRACT_PICK → HOME
  → APPROACH_PLACE → PLACE → RETRACT_PLACE → HOME → (循环) → DONE
```

- 每次pick和place之间都回到HOME位置，避免碰撞
- 使用关节空间规划（非笛卡尔空间），避免IK求解失败

---

## 二、代码修改记录

### 2.1 aubo_gazebo 包

#### (1) `aubo_gazebo/launch/aubo_gazebo.launch.py`
**修改原因**: 原版launch文件存在多个问题导致Gazebo中看不到机械臂或控制器无法加载

**修改内容**:
- **添加 GAZEBO_MODEL_PATH 环境变量**: Gazebo需要此变量来找到mesh文件，否则机械臂只显示碰撞体
  ```python
  gazebo_model_path = SetEnvironmentVariable(
      name="GAZEBO_MODEL_PATH",
      value=PathJoinSubstitution([FindPackageShare("aubo_description"), ".."]),
  )
  ```
- **添加 use_gazebo:=true 和 use_suction_cup:=true 参数**: 传给xacro处理器，启用Gazebo插件和吸盘模型
- **重构控制器加载时序**: 原版直接用spawner节点，控制器加载早于gazebo_ros2_control插件初始化，导致失败。改为事件链：
  ```
  spawn_entity → load joint_state_broadcaster → load joint_trajectory_controller
  ```
  使用 `RegisterEventHandler(OnProcessExit(...))` 实现顺序执行
- **robot_state_publisher 添加 use_sim_time**: 与Gazebo时钟同步

#### (2) `aubo_gazebo/CMakeLists.txt`
**修改原因**: 需要安装新增的world文件、model文件和launch文件

**修改内容**: 添加 `palletizing.world`、`palletizing.launch.py`、box模型等的安装规则

#### (3) `aubo_gazebo/worlds/palletizing.world` (新增)
**修改原因**: 创建码垛仿真场景

**修改内容**:
- 3个可抓取箱子(box_1/2/3)堆叠在pick区域 (x=0.35, y=-0.2)
- 3个place标记(place_marker_1/2/3)并排在place区域 (x=0.35, y=0.12/0.19/0.26)
- 添加 `libgazebo_ros_state.so` 插件，启用 `/get_entity_state` 和 `/set_entity_state` 服务
- 箱子质量0.3kg，尺寸0.06m立方体

#### (4) `aubo_gazebo/launch/palletizing.launch.py` (新增)
**修改原因**: 码垛专用launch文件，简化启动流程

**修改内容**: 一键启动Gazebo + spawn机械臂 + 控制器 + home位置轨迹

#### (5) `aubo_gazebo/models/box/` (新增)
**修改原因**: Gazebo模型路径需要model.config和model.sdf

### 2.2 aubo_description 包

#### (1) `aubo_description/urdf/xacro/inc/suction_cup.xacro` (新增)
**修改原因**: 添加吸盘末端执行器模型

**修改内容**:
- `suction_cup_link`: 吸盘本体（圆柱体，高0.03m，半径0.025m）
- `suction_tip_link`: 吸盘尖端（小球体，半径0.005m，用于附着检测）
- 包含视觉、碰撞、惯性属性
- Gazebo插件配置

#### (2) `aubo_description/urdf/xacro/inc/aubo_ros2_macro.xacro`
**修改原因**: 集成吸盘模型到机器人URDF

**修改内容**:
- 添加 `use_suction_cup` 参数（默认false）
- 条件加载吸盘xacro
- 吸盘连接到 `wrist3_Link`（通过ee_link）
- 添加 `world` → `base_link` 固定关节（Gazebo仿真用）
- 添加 `use_gazebo` 参数控制是否加载 ros2_control 插件

#### (3) `aubo_description/urdf/xacro/inc/aubo_ros2.xacro`
**修改原因**: 顶层xacro文件需要传递新参数

**修改内容**: 添加 `use_suction_cup` 和 `use_gazebo` 参数声明和传递

### 2.3 aubo_moveit_config 包

#### (1) `aubo_moveit_config/launch/aubo_moveit.launch.py`
**修改原因**: MoveIt2与Gazebo集成需要多个修改

**修改内容**:
- **添加 use_gazebo:=true 和 use_suction_cup:=true**: 使MoveIt2使用与Gazebo相同的URDF
- **SRDF也传入 use_suction_cup:=true**: 确保吸盘link的碰撞配置正确
- **添加 use_sim_time 参数**: move_group 和 rviz2 都需要与Gazebo时钟同步，否则规划会超时失败
  ```python
  {"use_sim_time": use_sim_time},  # 传给 move_group 和 rviz2
  ```
- **修复缩进问题**: 原版 `publish_planning_scene` 配置缩进错误

#### (2) `aubo_moveit_config/config/aubo_robot.srdf`
**修改原因**: 添加吸盘相关link的碰撞禁用配置

**修改内容**: 添加 suction_cup_link 和 suction_tip_link 与其他link的碰撞禁用规则

#### (3) `aubo_moveit_config/config/kinematics.yaml`
**修改原因**: 原版IK求解参数过于保守，经常求解失败

**修改内容**:
- `kinematics_solver_timeout`: 0.005 → 0.5（增加100倍）
- `kinematics_solver_attempts`: 3 → 5

### 2.4 aubo_palletizing 包 (新增)

#### (1) `palletizing_task_node.py`
**功能**: 码垛任务状态机主节点

**关键设计**:
- 直接使用 `FollowJointTrajectory` Action 与Gazebo控制器通信（不依赖MoveIt2）
- 关节空间规划：所有目标位置预计算为关节角度，避免笛卡尔空间IK求解失败
- 使用Nelder-Mead优化算法（纯numpy实现）计算关节配置
- 轨迹执行时间3-4秒，避免机械臂抽搐
- 吸盘控制：在PICK状态开启吸盘，PLACE状态关闭吸盘

#### (2) `suction_controller_node.py`
**功能**: 吸盘物理附着控制

**关键设计**:
- 使用TF获取吸盘tip位置（robot_state_publisher已发布）
- 使用Gazebo的 `GetModelList` → `GetEntityState` → `SetEntityState` 服务实现物理附着
- 附着逻辑：找到最近的box → 计算偏移 → 30Hz更新box位置跟随吸盘tip
- 释放逻辑：停止更新，box自由落体

#### (3) `pallet_positions.py`
**功能**: 预计算的码垛位置关节配置

#### (4) `launch/palletizing.launch.py`
**功能**: 启动码垛任务节点和吸盘控制器

---

## 三、当前存在的问题

### 3.1 Gazebo中看不到机械臂（已排查）

**现象**: 使用原始launch命令启动时，Gazebo中看不到Aubo机械臂

**命令**:
```bash
ros2 launch aubo_gazebo aubo_gazebo.launch.py robot_type:=aubo_i5 launch_rviz:=false
ros2 launch aubo_moveit_config aubo_moveit.launch.py aubo_type:=aubo_i5 use_sim_time:=true
```

**排查结果 (2026-06-05)**:
经测试，上述两条命令在修改后的代码下**可以正常工作**，Gazebo中可以看到机械臂。

**之前看不到机械臂的可能原因**:
1. **旧Gazebo进程未完全退出**: 端口冲突导致新Gazebo无法正常加载模型。解决：`pkill -9 -f gzserver; pkill -9 -f gzclient` 后重新启动
2. **使用了修改前的launch文件**: 修改前的文件缺少 GAZEBO_MODEL_PATH 环境变量和控制器时序修复
3. **编译后未source**: 修改代码后需要 `colcon build` 并重新 `source install/setup.bash`

**验证步骤**:
```bash
# 1. 确保无残留Gazebo进程
pkill -9 -f gzserver; pkill -9 -f gzclient; sleep 2

# 2. 编译并source
cd ~/aubo_ros2_ws && colcon build --packages-select aubo_gazebo aubo_palletizing
source install/setup.bash

# 3. 启动Gazebo
ros2 launch aubo_gazebo aubo_gazebo.launch.py robot_type:=aubo_i5 launch_rviz:=false

# 4. 另一终端启动MoveIt2
source install/setup.bash
ros2 launch aubo_moveit_config aubo_moveit.launch.py aubo_type:=aubo_i5 use_sim_time:=true

# 5. 验证机械臂状态
ros2 topic echo /joint_states --once
ros2 control list_controllers
```

### 3.2 吸盘附着功能未完成调试

**已修复的bug**:
- `GetModelList_Response.model_names`（不是 `.models`）— 属性名写错导致崩溃
- Gazebo Classic需要 `libgazebo_ros_state.so` 插件才能提供 `/get_entity_state` 和 `/set_entity_state` 服务
- `GetEntityState` 无法获取link状态（如 `aubo::suction_tip_link`），只能获取model状态

**当前状态**: 代码已修复，但尚未完成端到端测试验证

### 3.3 关节角度预计算可能不准确

**问题**: 预计算的关节角度基于正向运动学数值优化，但在Gazebo中实际到达位置可能有偏差

**原因**:
- Gazebo物理引擎的关节阻尼和摩擦
- 轨迹插值方式（线性插值 vs 三次样条）
- 机械臂初始姿态偏差

---

## 四、启动指令

### 4.1 码垛仿真（推荐）

```bash
# 终端1: 启动Gazebo + 机械臂 + 控制器
source /opt/ros/humble/setup.bash && source ~/aubo_ros2_ws/install/setup.bash
ros2 launch aubo_gazebo palletizing.launch.py

# 终端2: 启动码垛任务节点 + 吸盘控制器
source /opt/ros/humble/setup.bash && source ~/aubo_ros2_ws/install/setup.bash
ros2 launch aubo_palletizing palletizing.launch.py

# 终端3: 发送启动命令
source /opt/ros/humble/setup.bash && source ~/aubo_ros2_ws/install/setup.bash
ros2 topic pub --once /palletizing/start std_msgs/msg/Bool '{data: true}'
```

### 4.2 MoveIt2 + Gazebo（手动规划）

```bash
# 终端1: 启动Gazebo
source /opt/ros/humble/setup.bash && source ~/aubo_ros2_ws/install/setup.bash
ros2 launch aubo_gazebo aubo_gazebo.launch.py robot_type:=aubo_i5 launch_rviz:=false

# 终端2: 启动MoveIt2
source /opt/ros/humble/setup.bash && source ~/aubo_ros2_ws/install/setup.bash
ros2 launch aubo_moveit_config aubo_moveit.launch.py aubo_type:=aubo_i5 use_sim_time:=true
```

---

## 五、关键文件索引

| 文件 | 说明 |
|------|------|
| `aubo_gazebo/launch/aubo_gazebo.launch.py` | Gazebo启动（修改版，含GAZEBO_MODEL_PATH和控制器时序） |
| `aubo_gazebo/launch/palletizing.launch.py` | 码垛专用启动文件 |
| `aubo_gazebo/worlds/palletizing.world` | 码垛场景SDF |
| `aubo_description/urdf/xacro/inc/suction_cup.xacro` | 吸盘URDF模型 |
| `aubo_description/urdf/xacro/inc/aubo_ros2_macro.xacro` | 机器人URDF宏（含吸盘集成） |
| `aubo_moveit_config/launch/aubo_moveit.launch.py` | MoveIt2启动（修改版，含use_sim_time） |
| `aubo_moveit_config/config/kinematics.yaml` | 运动学配置（增大超时和尝试次数） |
| `aubo_moveit_config/config/aubo_robot.srdf` | 语义机器人描述（含吸盘碰撞配置） |
| `aubo_palletizing/palletizing_task_node.py` | 码垛状态机主节点 |
| `aubo_palletizing/suction_controller_node.py` | 吸盘物理附着控制节点 |
| `aubo_palletizing/pallet_positions.py` | 预计算关节配置 |
| `aubo_palletizing/launch/palletizing.launch.py` | 码垛节点启动文件 |

---

## 六、待解决问题

1. **吸盘附着端到端测试**: 代码已修复属性名bug和Gazebo插件问题，但尚未完成全流程验证
2. **关节角度精度**: 预计算的关节角度在Gazebo中可能不够精确，需要根据实际效果微调
3. **Gazebo原始命令看不到机械臂**: 需要确认是否因为使用了修改前的launch文件
