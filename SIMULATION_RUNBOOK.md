# Aubo i5 在 Gazebo 下使用 MoveIt + ROS2 仿真运行手册

本手册基于当前工作区 `aubo_ros2_driver`（分支 main），演示在 Gazebo 环境中用 MoveIt + ROS2 驱动 Aubo i5 机械臂的完整步骤、检查点与常见问题。假设主机 OS 为 Linux，ROS2 已安装（推荐 Foxy/Galactic/Humble/ Rolling - 以你使用的发行版为准）。

说明：以下命令均在工作区根目录（本例：`/home/cyw/aubo_ros2_ws`）运行。

## 1. 前提与依赖

- 安装 ROS2（与你的发布版相对应），并能使用 `ros2` 命令。
- 安装 Gazebo Classic（通常 ROS2 的 `gazebo_ros_pkgs` 会要求特定版本）。
- 安装 MoveIt2（与 ROS2 发行版匹配）。
- 推荐安装 `ros2_control`、`ros2_controllers`、`gazebo_ros`、`gazebo_ros_pkgs`。

示例（以 ROS2 Humble 为例）：

```bash
# 安装 MoveIt2（参考官方文档）
sudo apt update
sudo apt install -y ros-humble-moveit
sudo apt install -y ros-humble-gazebo-ros-pkgs ros-humble-gazebo-ros-control
sudo apt install -y ros-humble-ros2-control ros-humble-ros2-controllers
```

提示：如果你使用的是 Foxy/Galactic/其他，请把 `humble` 替换为对应的发行名。

## 2. 构建工作区

```bash
# 进入工作区
cd /home/cyw/aubo_ros2_ws
# 安装依赖
rosdep update
rosdep install --from-paths src --ignore-src -r -y
# 构建
colcon build --symlink-install
# source 环境（每个新 shell 都需要）
source install/setup.bash
```

如果你只想构建部分 package（例如仅读取仿真和 MoveIt 配置），可以：

```bash
colcon build --packages-select aubo_gazebo aubo_description aubo_moveit_config
source install/setup.bash
```

## 3. 启动 Gazebo 仿真（机器人上 Gazebo plugin + ros2_control）

仓库提供的 launch 文件：`aubo_gazebo/launch/aubo_gazebo.launch.py`，它会做：
- 通过 xacro 生成 `robot_description`
- 启动 `robot_state_publisher`
- 启动 `controller_manager` 并 spawn `joint_state_broadcaster`
- 启动 Gazebo 并把 robot spawn 到仿真

建议的启动命令：

```bash
# 启动 gazebo 仿真并自动 spawn aubo_i5
ros2 launch aubo_gazebo aubo_gazebo.launch.py robot_type:=aubo_i5 controllers_file:=aubo_controllers.yaml
```

参数说明：
- `robot_type`：机器人型号，默认 `aubo_i5`。
- `controllers_file`：控制器配置文件（默认 `aubo_controllers.yaml`，位于 `aubo_gazebo/config`）。

检查点：
- 在另一个 shell 中执行 `ros2 topic echo /joint_states`，应能看到 joint_states（若使用仿真需等 spawn 完成）。
- 使用 `ros2 service list` 查看 `/controller_manager` 相关服务。

## 4. 启动并加载控制器

仓库自带 `aubo_gazebo/config/aubo_controllers.yaml`，内含 `joint_trajectory_controller` 与 `forward_command_controller_position`。

默认 launch 会通过 `spawner` 启动 `joint_state_broadcaster`，但不会自动启动 `joint_trajectory_controller`。你可以手动启动：

```bash
# 在工作区环境中运行
ros2 run controller_manager spawner joint_trajectory_controller --controller-manager /controller_manager
```

检查控制器状态：

```bash
ros2 service call /controller_manager/list_controllers controller_manager_msgs/srv/ListControllers
# 或 ros2 param get /controller_manager update_rate
```

如果 controller manager 名称不同（例如 `/aubo/controller_manager`），请根据 `ros2 node list` 和 launch 输出调整。

## 5. 启动 MoveIt

仓库提供 `aubo_moveit_config/launch/aubo_moveit.launch.py`，它会：
- 基于同一 xacro 生成 `robot_description`
- 启动 `move_group` 并加载 `moveit_controllers.yaml`
- 启动 RViz（加载 `view_robot.rviz`）

启动 MoveIt：

```bash
ros2 launch aubo_moveit_config aubo_moveit.launch.py
```

要点：MoveIt 的 `moveit_controllers.yaml` 指定了 controller 名称 `joint_trajectory_controller`，但 MoveIt 默认不会切换控制器——需要预先在 controller_manager 中加载并启动该 controller。

## 6. MoveIt 下的简单运动示例（通过 ros2 service / action）

- 验证 `move_group` 正常运行：
  - 检查 `/move_group/goal` 等 action topics；
  - RViz 中加载 MoveIt 插件，看是否能看到机器人模型与关节状态。

示例：使用 `ros2 action send_goal` 调用 `FollowJointTrajectory`（需要 joints 名称与 trajectory）

简易脚本（示例，仅供参考）：

```python
# 需安装 rclpy 与 action client 示例
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from control_msgs.action import FollowJointTrajectory

# 略：构造客户端并发送一个小幅度的 joint trajectory
```

如果你更愿意用 MoveIt 的 Python 接口（moveit_commander 风格），可使用相应的 ROS2 MoveIt 提供的方法，或使用 RViz 的交互式规划。

## 7. 常见问题与排查要点

- 无 joint_states：检查 `robot_state_publisher` 是否启动、`spawn_entity.py` 是否成功。
- MoveIt 看不到机器人模型：确认 `robot_description` 在 `ros2 param get /move_group robot_description` 中存在，或查看 `robot_state_publisher` 输出。
- Controller 无法启动：查看 `ros2 run controller_manager spawner joint_trajectory_controller` 的输出，检查 `controller_manager` 名称、YAML 里 joints 名称和 robot_description 中 joint 名是否一致。
- 仿真里机器人不动：确认 `joint_trajectory_controller` 已 `state: active`，并且接受 trajectory goals。查看 `/controller_manager/list_controllers`。

## 8. 进一步改进（建议）

- 把 controller 在 launch 中添加自动 spawner（`spawner joint_trajectory_controller`）以便 MoveIt 启动时能直接使用。
- 添加更完整的 `ros2_control` fake hardware 模式用于无真实驱动开发（在 xacro 的 `aubo.ros2_control.xacro` 中设置 `use_fake_hardware:=true`）。
- 提供一个示例 ROS2 Python 节点或 launch，发送示例轨迹并验证执行。

---

如果你愿意，我可以：
- 修改/补充 launch 文件以自动 spawner 所需的 controllers（并运行构建/测试）；
- 添加一个示例 Python 脚本，执行一个简单的关节轨迹并验证仿真执行；
- 或者在你的环境里逐步执行命令并帮你排查遇到的错误。请告诉我下一步偏好。