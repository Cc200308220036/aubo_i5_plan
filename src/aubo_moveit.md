# Aubo i5 + ROS2 + MoveIt2 + Gazebo 仿真指南

## 一、修改内容对比

### 1. `aubo_description/urdf/xacro/inc/aubo_ros2_macro.xacro`

| 项目 | 原版 | 修改后 |
|------|------|--------|
| Gazebo插件 | 仅有ROS1注释掉的`libgazebo_ros_control.so` | 添加ROS2的`libgazebo_ros2_control.so`插件，指向控制器配置文件 |
| Gazebo材质 | 无 | 为每个link添加`<material>Gazebo/Grey</material>`，确保Gazebo中可见 |
| 自碰撞 | 无 | 为每个link添加`<selfCollide>true</selfCollide>` |
| base_link Gazebo标签 | 无 | 添加`<gazebo reference="base_link">`材质标签 |

**原版关键缺失**：没有任何Gazebo ROS2控制插件，Gazebo无法与ros2_control通信。

### 2. `aubo_description/urdf/xacro/inc/aubo.ros2_control.xacro`

| 项目 | 原版 | 修改后 |
|------|------|--------|
| 硬件接口 | 仅支持`fake_components/GenericSystem`和`aubo_driver/AuboHardwareInterface` | 新增`use_gazebo`条件分支，使用`gazebo_ros2_control/GazeboSystem` |

**原版关键缺失**：没有Gazebo仿真硬件接口，Gazebo无法驱动关节。

### 3. `aubo_gazebo/launch/aubo_gazebo.launch.py`

| 项目 | 原版 | 修改后 |
|------|------|--------|
| GAZEBO_MODEL_PATH | 未设置 | 设置为`aubo_description`包的父目录，解决Gazebo找不到mesh文件的问题 |
| 控制器加载方式 | 使用Node启动controller_spawner | 改用`ExecuteProcess` + `RegisterEventHandler`事件链，确保加载时序 |
| URDF参数 | 未传`use_gazebo` | 添加`use_gazebo:=true`，启用Gazebo硬件接口 |
| robot_state_publisher | 无`use_sim_time` | 添加`use_sim_time: True` |
| 控制器加载时序 | 无依赖关系，可能超时 | spawn_entity → joint_state_broadcaster → joint_trajectory_controller 串行链 |
| joint_trajectory_controller | 未启动 | 添加到启动流程中 |

**原版关键缺失**：
- `GAZEBO_MODEL_PATH`未设置 → Gazebo无法解析`model://`URI找到mesh文件 → 机器人不可见
- 控制器加载无时序保证 → gazebo_ros2_control未就绪时加载控制器会失败

### 4. `aubo_moveit_config/config/aubo_robot.srdf`

| 项目 | 原版 | 修改后 |
|------|------|--------|
| robot name | `aubo_i5_robot` | `aubo_robot`（与URDF一致） |
| virtual_joint child_link | `world` | `base_link` |

**原版关键问题**：SRDF与URDF的robot name不匹配，virtual_joint指向错误的link。

### 5. `aubo_moveit_config/launch/aubo_moveit.launch.py`

| 项目 | 原版 | 修改后 |
|------|------|--------|
| joint_state_publisher_gui | 启动 | 移除（Gazebo已发布joint_states，重复发布会冲突） |
| robot_state_publisher | 启动 | 移除（Gazebo launch已有，避免重复） |
| use_sim_time | 仅硬编码给move_group | 声明为launch参数，传递给所有节点 |
| URDF参数 | 未传`use_gazebo` | 添加`use_gazebo:=true` |
| static_tf_publisher | 无`use_sim_time` | 添加`use_sim_time`参数 |

**原版关键问题**：
- `joint_state_publisher_gui`覆盖Gazebo的joint_states → RViz中机器人不动
- 缺少`use_sim_time` → MoveIt2与Gazebo时钟不同步

---

## 二、数据流向

### 整体架构

```
┌─────────────────────────────────────────────────────────────────┐
│                        终端1: Gazebo Launch                      │
│                                                                  │
│  aubo_ros2.xacro ──(xacro+use_gazebo:=true)──→ URDF XML        │
│        │                                              │          │
│        │ includes                                     │          │
│        ├── aubo_i5.urdf.xacro (link/joint/mesh定义)   │          │
│        ├── aubo_ros2_macro.xacro (transmission/Gazebo)│          │
│        └── aubo.ros2_control.xacro (硬件接口)          │          │
│                                                       │          │
│  robot_description topic ◄────────────────────────────┘          │
│        │                                                         │
│        ▼                                                         │
│  ┌──────────────────┐    ┌──────────────────┐                    │
│  │ robot_state_     │    │ gazebo_ros2_     │                    │
│  │ publisher        │    │ control plugin   │                    │
│  │                  │    │ (in gzserver)     │                    │
│  └────────┬─────────┘    └────────┬─────────┘                    │
│           │                       │                              │
│  /tf + /tf_static         controller_manager                     │
│           │                       │                              │
│           │              ┌────────┴────────┐                     │
│           │              │                 │                     │
│           │    joint_state_      joint_trajectory_               │
│           │    broadcaster        controller                     │
│           │              │                 │                     │
│           ▼              ▼                 ▼                     │
│      /tf, /tf_static  /joint_states  /joint_trajectory_         │
│                                       controller/               │
│                                       follow_joint_trajectory   │
│                                     (action server)             │
└─────────────────────────────────────────────────────────────────┘
                            │                ▲
                            │  /joint_states │  action goal
                            ▼                │
┌─────────────────────────────────────────────────────────────────┐
│                     终端2: MoveIt2 Launch                         │
│                                                                  │
│  ┌──────────────┐  读取/joint_states  ┌──────────────────┐      │
│  │ move_group   │◄────────────────────│ planning_scene_  │      │
│  │ (规划核心)    │                      │ monitor          │      │
│  │              │                      └──────────────────┘      │
│  │  - OMPL规划器 │                                                │
│  │  - 运动学求解 │  moveit_controllers.yaml 告知:               │
│  │  - 碰撞检测   │  控制器名=joint_trajectory_controller         │
│  │              │  action_ns=follow_joint_trajectory             │
│  │              │  type=FollowJointTrajectory                    │
│  └──────┬───────┘                                                │
│         │                                                        │
│         │ 规划结果通过 action goal 发送给                         │
│         │ /joint_trajectory_controller/follow_joint_trajectory   │
│         │                                                        │
│         ▼                                                        │
│  ┌──────────────┐                                                │
│  │ rviz2        │  显示机器人状态、规划路径、交互控制              │
│  │ (可视化)      │                                                │
│  └──────────────┘                                                │
└─────────────────────────────────────────────────────────────────┘
```

### 关键数据流说明

1. **URDF生成**：`aubo_ros2.xacro` + `use_gazebo:=true` → xacro处理器 → 完整URDF XML → 发布到`/robot_description` topic

2. **Gazebo加载机器人**：`spawn_entity.py`订阅`/robot_description` → 调用Gazebo的`/spawn_entity`服务 → 机器人模型出现在Gazebo中

3. **Gazebo控制插件**：`libgazebo_ros2_control.so`读取URDF中的`<ros2_control>`标签 → 创建`controller_manager` → 加载`GazeboSystem`硬件接口

4. **控制器加载链**：
   - `spawn_entity`完成 → 触发加载`joint_state_broadcaster`
   - `joint_state_broadcaster`加载完成 → 触发加载`joint_trajectory_controller`

5. **关节状态发布**：Gazebo仿真 → `GazeboSystem`读取关节位置/速度 → `joint_state_broadcaster` → `/joint_states` topic

6. **MoveIt2规划**：
   - `planning_scene_monitor`订阅`/joint_states`获取当前关节状态
   - 用户在RViz中设置目标 → `move_group`使用OMPL规划路径
   - 规划结果通过`FollowJointTrajectory` action发送给`joint_trajectory_controller`

7. **轨迹执行**：`joint_trajectory_controller`接收轨迹 → 插值生成位置指令 → `GazeboSystem`写入Gazebo关节 → Gazebo物理引擎驱动机器人运动

---

## 三、重要代码文件含义

### 包结构

```
aubo_ros2_driver/
├── aubo_description/        # 机器人描述包（URDF/XACRO/mesh文件）
├── aubo_gazebo/             # Gazebo仿真包（launch/配置）
├── aubo_moveit_config/      # MoveIt2配置包（SRDF/运动学/控制器配置）
├── aubo_driver/             # 真实硬件驱动包
└── aubo_msgs/               # 自定义消息包
```

### aubo_description 包

| 文件 | 含义 |
|------|------|
| `urdf/xacro/inc/aubo_ros2.xacro` | **顶层XACRO入口**，引入机器人宏和ros2_control宏，定义`use_gazebo`/`use_fake_hardware`/`robot_ip`等参数 |
| `urdf/xacro/inc/aubo_ros2_macro.xacro` | **机器人核心宏**，定义ee_link、6个transmission（关节到执行器的映射）、Gazebo插件和材质 |
| `urdf/xacro/inc/aubo.ros2_control.xacro` | **ros2_control硬件接口**，根据`use_gazebo`/`use_fake_hardware`选择GazeboSystem/GenericSystem/AuboHardwareInterface，定义6个关节的command和state接口 |
| `urdf/aubo_i5.urdf.xacro` | **Aubo i5具体型号定义**，包含DH参数、link的visual/collision几何和mesh引用、joint限位 |
| `meshes/aubo_i5/visual/*.DAE` | 各link的视觉网格模型（COLLADA格式），Gazebo和RViz用于渲染 |
| `meshes/aubo_i5/collision/*.STL` | 各link的碰撞检测网格（STL格式），用于碰撞检测计算 |

### aubo_gazebo 包

| 文件 | 含义 |
|------|------|
| `launch/aubo_gazebo.launch.py` | **Gazebo仿真主启动文件**，启动gzserver/gzclient、spawn机器人、加载控制器，设置GAZEBO_MODEL_PATH |
| `config/aubo_controllers.yaml` | **控制器配置**，定义controller_manager的更新率(500Hz)、joint_state_broadcaster和joint_trajectory_controller的参数（关节名、接口类型、约束等） |

### aubo_moveit_config 包

| 文件 | 含义 |
|------|------|
| `launch/aubo_moveit.launch.py` | **MoveIt2主启动文件**，启动move_group和rviz2，加载URDF/SRDF/运动学/OMPL/控制器配置 |
| `config/aubo_robot.srdf` | **语义机器人描述**，定义规划组(manipulator/endeffector)、预设位姿(up/home)、末端执行器、虚拟关节(world→base_link)、碰撞禁用对 |
| `config/moveit_controllers.yaml` | **MoveIt2控制器配置**，告知MoveIt2通过`joint_trajectory_controller`的`follow_joint_trajectory` action来执行轨迹 |
| `config/kinematics.yaml` | **运动学求解器配置**，指定KDL作为manipulator组的运动学求解器 |
| `config/ompl_planning.yaml` | **OMPL规划器配置**，定义可用的规划算法（RRT/PRM/LBKPIECE等）及其参数 |
| `config/joint_limits.yaml` | **关节限位配置**，定义每个关节的位置/速度/加速度限制，用于规划和约束 |
| `config/view_robot.rviz` | **RViz配置文件**，预配置MotionPlanning显示面板、TF、RobotModel等 |

### 关键概念解释

- **URDF (Unified Robot Description Format)**：机器人物理结构描述，定义link（刚体）和joint（连接）
- **XACRO**：URDF的宏扩展语言，支持参数化，编译后生成纯URDF
- **SRDF (Semantic Robot Description Format)**：机器人语义描述，定义规划组、预设位姿等MoveIt2特有信息
- **ros2_control**：ROS2控制框架，抽象硬件接口，管理控制器的加载和切换
- **GazeboSystem**：ros2_control的Gazebo仿真硬件接口插件，桥接Gazebo物理引擎和ros2_control
- **joint_state_broadcaster**：读取关节状态接口，发布`/joint_states` topic
- **joint_trajectory_controller**：接收轨迹action goal，插值后写入关节位置指令接口
- **MoveIt Simple Controller Manager**：MoveIt2的控制器管理插件，通过action client与ros2_control的控制器通信

---

## 四、操作指令

### 前置条件

```bash
cd ~/aubo_ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select aubo_description aubo_gazebo aubo_moveit_config
source install/setup.bash
```

### 启动流程（两个终端）

**终端1 — 启动Gazebo仿真**：

```bash
cd ~/aubo_ros2_ws && source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 launch aubo_gazebo aubo_gazebo.launch.py robot_type:=aubo_i5 launch_rviz:=false
```

等待看到以下输出表示成功：
- `Successfully spawned entity [aubo]`
- `Successfully loaded controller joint_state_broadcaster into state active`
- `Successfully loaded controller joint_trajectory_controller into state active`

**终端2 — 启动MoveIt2 + RViz**：

```bash
cd ~/aubo_ros2_ws && source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 launch aubo_moveit_config aubo_moveit.launch.py aubo_type:=aubo_i5 use_sim_time:=true
```

等待看到 `You can start planning now!` 表示成功。

### 在RViz中操作

1. 在MotionPlanning面板中，**拖动交互球**设置目标位姿
2. 点击 **Plan & Execute** — MoveIt2规划路径并自动发送给Gazebo执行
3. Gazebo和RViz中的机械臂会同步运动

### 命令行测试（可选）

发送关节轨迹目标：

```bash
ros2 action send_goal /joint_trajectory_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory \
  "{trajectory: {joint_names: [shoulder_joint, upperArm_joint, foreArm_joint, wrist1_joint, wrist2_joint, wrist3_joint], \
  points: [{positions: [0.5, -0.5, 0.8, -0.5, 0.5, 0.3], velocities: [0,0,0,0,0,0], time_from_start: {sec: 3}}]}}"
```

### 调试命令

```bash
# 查看已加载的控制器
ros2 control list_controllers

# 查看关节状态
ros2 topic echo /joint_states

# 查看控制器状态
ros2 topic echo /joint_trajectory_controller/state

# 查看TF树
ros2 run tf2_tools view_frames

# 查看Gazebo中的模型信息
gz model -m aubo -i
```

### 停止仿真

```bash
killall -9 gzserver gzclient rviz2 move_group
```

> 注意：每次重启Gazebo前，务必等待所有进程完全退出（约5秒），否则可能出现`Entity already exists`错误。
