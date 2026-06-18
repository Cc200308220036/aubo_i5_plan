# Step2: 视觉+随机物料块码垛系统 技术路线

## 一、系统架构总览

```
┌─────────────────────────────────────────────────────────────┐
│                      Gazebo 仿真环境                         │
│  ┌──────────┐  ┌──────────┐  ┌──────────┐  ┌──────────┐   │
│  │  aubo i5 │  │  box_0   │  │  box_1   │  │  box_2/3 │   │
│  │  机械臂   │  │ (随机位)  │  │ (随机位)  │  │ (随机位)  │   │
│  └──────────┘  └──────────┘  └──────────┘  └──────────┘   │
│  ┌──────────────────────────────────────────────────────┐   │
│  │           overhead_camera (RGB-D, z=1.5m)            │   │
│  └──────────────────────────────────────────────────────┘   │
│  IFRA_LinkAttacher 插件: ATTACHLINK / DETACHLINK 服务      │
└─────────────────────────────────────────────────────────────┘
          │                    │                    │
          │ /joint_states      │ /model_states      │ /camera/*
          │                    │                    │
          ▼                    ▼                    ▼
┌──────────────────┐ ┌──────────────────┐ ┌──────────────────┐
│ palletizing_     │ │ suction_         │ │ vision_node      │
│ task_node        │ │ controller_node  │ │ (ArUco检测)       │
│                  │ │                  │ │                  │
│ 状态机主控        │ │ attach/detach    │ │ 检测→3D定位      │
│ MoveIt2规划      │ │ IFRA LinkAttacher│ │ 发布detected_    │
│ Cartesian/OMPL   │ │ fixed joint      │ │ blocks           │
└──────────────────┘ └──────────────────┘ └──────────────────┘
          ▲                                         │
          │  /palletizing/detected_blocks           │
          │                                         │
┌──────────────────┐                                │
│ spawn_boxes_node │────────────────────────────────┘
│                  │  (也发布到同一话题)
│ 随机生成位置      │
│ SpawnEntity      │
│ 发布TF+位姿      │
└──────────────────┘
```

## 二、ROS2 话题与服务通信

### 2.1 话题列表

| 话题名 | 类型 | 发布者 | 订阅者 | 说明 |
|--------|------|--------|--------|------|
| `/palletizing/detected_blocks` | `geometry_msgs/PoseArray` | spawn_boxes_node, vision_node | palletizing_task_node | 物料块位姿，header.frame_id 存 box 名称（逗号分隔） |
| `/palletizing/spawn_result` | `std_msgs/String` | spawn_boxes_node | - | spawn 结果调试信息 |
| `/palletizing/state` | `std_msgs/String` | palletizing_task_node | - | 状态机当前状态 |
| `/joint_states` | `sensor_msgs/JointState` | Gazebo | palletizing_task_node, MoveIt2 | 关节状态 |
| `/model_states` | `gazebo_msgs/ModelStates` | Gazebo | suction_controller_node | 所有模型位姿（用于距离判断） |
| `/camera/rgb/image_raw` | `sensor_msgs/Image` | Gazebo camera | vision_node | RGB 图像 |
| `/camera/depth/image_raw` | `sensor_msgs/Image` | Gazebo camera | vision_node | 深度图 |
| `/camera/rgb/camera_info` | `sensor_msgs/CameraInfo` | Gazebo camera | vision_node | 相机内参 |
| `/camera/depth/camera_info` | `sensor_msgs/CameraInfo` | Gazebo camera | vision_node | 深度相机内参 |

### 2.2 服务列表

| 服务名 | 类型 | 服务端 | 客户端 | 说明 |
|--------|------|--------|--------|------|
| `/suction/attach` | `std_srvs/Trigger` | suction_controller_node | palletizing_task_node | 绑定最近 box 到吸盘 |
| `/suction/detach` | `std_srvs/Trigger` | suction_controller_node | palletizing_task_node | 解绑 box |
| `ATTACHLINK` | `linkattacher_msgs/AttachLink` | IFRA_LinkAttacher 插件 | suction_controller_node | 创建 fixed joint |
| `DETACHLINK` | `linkattacher_msgs/DetachLink` | IFRA_LinkAttacher 插件 | suction_controller_node | 删除 fixed joint |
| `/spawn_entity` | `gazebo_msgs/SpawnEntity` | Gazebo | spawn_boxes_node | 动态生成模型 |
| `/set_entity_state` | `gazebo_msgs/SetEntityState` | Gazebo | palletizing_task_node | 精确设置模型位姿 |
| `/get_entity_state` | `gazebo_msgs/GetEntityState` | Gazebo | palletizing_task_node | 获取模型位姿 |
| `/apply_planning_scene` | `moveit_msgs/ApplyPlanningScene` | MoveIt2 | palletizing_task_node | 更新碰撞场景 |
| `/compute_cartesian_path` | `moveit_msgs/GetCartesianPath` | MoveIt2 | palletizing_task_node | 笛卡尔路径规划 |
| `/move_action` | `moveit_msgs/MoveGroup` | MoveIt2 | palletizing_task_node | OMPL 关节空间规划 |

### 2.3 TF 树

```
world
├── base_link → shoulder_joint → ... → wrist3_Link
│   └── suction_cup_link → suction_tip_link
└── camera_link (静态TF, 由 spawn_boxes_node 发布)
    位置: (0.40, -0.15, 1.5)
    朝向: pitch=π (朝下), 四元数=(0,1,0,0)
```

## 三、核心文件与逻辑关系

```
src/
├── aubo_palletizing/                    # 码垛功能包
│   ├── aubo_palletizing/
│   │   ├── pallet_positions.py          # ★ 参数配置（尺寸、高度、位姿）
│   │   ├── palletizing_task_node.py     # ★ 状态机主控（11步流程）
│   │   ├── suction_controller_node.py   # ★ 吸盘控制（IFRA LinkAttacher）
│   │   ├── spawn_boxes_node.py          # ★ 随机生成物料块
│   │   └── vision_node.py              # ★ ArUco 视觉检测
│   ├── launch/
│   │   └── vision_palletizing.launch.py # 一键启动文件
│   ├── config/
│   │   └── palletizing_params.yaml      # MoveIt 参数
│   ├── setup.py                         # 入口点定义
│   └── package.xml                      # 依赖声明
│
├── aubo_ros2_driver/
│   ├── aubo_gazebo/
│   │   ├── worlds/
│   │   │   └── palletizing.world        # ★ Gazebo 世界（含相机，不含box）
│   │   ├── media/materials/             # ArUco 标记纹理
│   │   └── launch/palletizing.launch.py # Gazebo 启动
│   └── aubo_moveit_config/
│       └── config/
│           ├── aubo_robot.srdf.xacro    # 末端执行器定义
│           └── ompl_planning.yaml       # OMPL 规划器配置
│
└── IFRA_LinkAttacher/                   # Gazebo 动态关节插件
```

### 文件依赖关系

```
pallet_positions.py ←── palletizing_task_node.py
                        ←── spawn_boxes_node.py (BOX_SIZE, BOX_HALF)
                        ←── vision_node.py (BOX_HALF)

palletizing.world ←── aubo_gazebo/launch/palletizing.launch.py
                   (定义相机模型, publish_tf:=false)

spawn_boxes_node ──发布──→ /palletizing/detected_blocks ──订阅──→ palletizing_task_node
vision_node ──发布──→ /palletizing/detected_blocks ──订阅──→ palletizing_task_node
                    (两者共用同一话题，spawn_boxes_node 作为可靠位姿源)
```

## 四、核心函数输入输出

### 4.1 spawn_boxes_node.py

| 函数 | 输入 | 输出 | 说明 |
|------|------|------|------|
| `generate_random_positions(n, x_range, y_range, min_dist)` | n=4, x_range=(0.25,0.55), y_range=(-0.30,-0.05), min_dist=0.10 | `List[(x,y)]` | 在可达区域随机生成不重叠位置 |
| `make_box_sdf(name, x, y, aruco_id, color)` | 名称, 位置, ArUco ID, RGB颜色 | SDF XML 字符串 | 生成带 ArUco 标记的 box SDF |
| `_do_spawn()` | - | - | 调用 SpawnEntity 服务生成所有 box |
| `_on_all_spawned()` | - | 发布 PoseArray + TF | spawn 完成后持续发布位姿和相机 TF |
| `_publish_spawn_poses()` | - | `/palletizing/detected_blocks` | 每 0.5s 发布一次实际 spawn 位置 |

**ROS 参数**:
- `num_boxes` (int, default=4): 生成 box 数量
- `seed` (int, default=-1): 随机种子，-1 为真随机

### 4.2 vision_node.py

| 函数 | 输入 | 输出 | 说明 |
|------|------|------|------|
| `_rgb_callback(msg)` | `sensor_msgs/Image` | `self._latest_rgb` (np.ndarray) | RGB 图像缓存 |
| `_depth_callback(msg)` | `sensor_msgs/Image` | `self._latest_depth` (np.ndarray) | 深度图缓存 |
| `_info_callback(msg)` | `sensor_msgs/CameraInfo` | `self._camera_matrix`, `self._dist_coeffs` | 相机内参缓存 |
| `_detect_callback()` | - | 发布 PoseArray | 5Hz 定时 ArUco 检测 |
| `_transform_to_world(tvec, rvec)` | 相机坐标系下 (tvec, rvec) | `(x,y,z,qx,qy,qz,qw)` 或 None | TF2 变换到世界坐标 |
| `_publish_detected(results)` | `{box_name: (x,y,z,qx,qy,qz,qw)}` | `/palletizing/detected_blocks` | 发布检测结果 |

**ArUco 参数**:
- 字典: `DICT_4X4_50`
- 标记物理尺寸: 0.04m
- ID 映射: `{0: box_0, 1: box_1, 2: box_2, 3: box_3}`

### 4.3 palletizing_task_node.py

| 函数 | 输入 | 输出 | 说明 |
|------|------|------|------|
| `_get_block_pose(block_name)` | box 名称 | `[x,y,z,qx,qy,qz,qw]` | 优先视觉，fallback 预定义 |
| `_vision_callback(msg)` | `PoseArray` | `self._detected_poses` | 解析视觉/spawn 位姿 |
| `_auto_start()` | - | - | 3s 延迟后自动启动码垛 |
| `_start_palletizing()` | - | 进入 GO_HOME 状态 | 初始化碰撞场景并启动 |
| `execute_state()` | - | - | 根据当前状态执行对应动作 |
| `_go_to_pre_grasp(block_pose)` | `[x,y,z,...]` | MoveIt 轨迹 | 安全高度水平移动到 pick 上方 |
| `_plan_and_execute_cartesian(x, y, z)` | 目标位置 | MoveIt Cartesian 轨迹 | 笛卡尔直线运动 |
| `_do_attach(block_name, block_pose)` | box 名称, 位姿 | attached object | SetEntityState 对齐 + attach + MoveIt 更新 |
| `_do_detach(block_name, place_pose)` | box 名称, 目标位姿 | detached object | SetEntityState 放置 + detach + 验证 |
| `_add_block_as_collision(block_name, pose_list)` | box 名称, 位姿 | Planning Scene 碰撞体 | 添加 box 碰撞物体 |
| `_temp_remove_placed_blocks()` | - | - | 临时移除已放置 box 碰撞体（避障误判） |
| `_restore_placed_blocks()` | - | - | 恢复已放置 box 碰撞体 |
| `_on_failure()` | - | 重试或跳过 | 失败处理（最多3次重试） |
| `_emergency_detach()` | - | detach | 紧急释放吸盘 |

**状态机流程** (每个 block):
```
GO_HOME → PRE_GRASP → GRASP → ATTACH → LIFT → PRE_PLACE → PLACE → DETACH → RETREAT → (下一个block)
```

**ROS 参数**:
- `use_vision` (bool, default=False): 是否使用视觉位姿
- `num_boxes` (int, default=4): 码垛数量

### 4.4 suction_controller_node.py

| 函数 | 输入 | 输出 | 说明 |
|------|------|------|------|
| `attach_callback(request, response)` | `Trigger.Request` | `Trigger.Response` (success, message) | 查找最近 box → ATTACHLINK |
| `detach_callback(request, response)` | `Trigger.Request` | `Trigger.Response` | DETACHLINK → box 恢复重力 |
| `get_tip_position()` | - | `(x,y,z)` 或 None | TF2 获取吸盘世界坐标 |
| `_model_states_callback(msg)` | `ModelStates` | `self._box_positions` | 缓存所有 box 位置 |

**吸附判断条件**:
- XY 距离 < 0.06m (ATTACH_XY_THRESHOLD)
- Z 误差 < 0.02m (ATTACH_Z_THRESHOLD)
- 选择满足条件的最近 box

**ROS 参数**:
- `robot_model_name` (str, default="aubo")
- `robot_link_name` (str, default="wrist3_Link")
- `box_link_name` (str, default="link")

### 4.5 pallet_positions.py

| 常量 | 值 | 说明 |
|------|-----|------|
| `BOX_SIZE` | 0.06 | 物料块边长 (m) |
| `BOX_HALF` | 0.03 | 物料块半边长 |
| `BOX_TOP_Z` | 0.06 | 物料块顶部 z 坐标 |
| `PRE_GRASP_Z` | 0.14 | 预抓取高度 |
| `GRASP_Z` | 0.065 | 抓取高度 (顶部+5mm) |
| `LIFT_Z` | 0.18 | 抬升高度 |
| `PRE_PLACE_Z` | 0.14 | 预放置高度 |
| `PLACE_Z` | 0.065 | 放置高度 (顶部+5mm) |
| `HOME_JOINTS` | [0,0,0,0,0,0] | Home 关节角度 |
| `EE_ORIENTATION_DOWN` | (1,0,0,0) | 末端朝下四元数 |
| `IK_TARGET_LINK` | "suction_tip_link" | IK 目标 link |
| `BLOCK_NAMES` | ['box_0','box_1','box_2','box_3'] | 物料块名称列表 |

**码放目标位姿** (2x2 紧密排列, 间距 0.06m):
```
box_0: (0.35, 0.15)    box_2: (0.41, 0.15)
box_1: (0.35, 0.21)    box_3: (0.41, 0.21)
```

## 五、关键设计决策

### 5.1 双位姿源策略

`/palletizing/detected_blocks` 话题有两个发布者：
- **spawn_boxes_node**: 发布实际 spawn 位置（精确、可靠），每 0.5s 持续发布
- **vision_node**: 发布 ArUco 检测位置（依赖相机和标记可见性），5Hz

palletizing_task_node 订阅该话题，后到的消息覆盖先到的。由于 spawn_boxes_node 持续发布，其位姿始终可用作可靠源。当 ArUco 检测成功时，vision_node 的消息会提供更精确的位姿（考虑 box 在物理仿真中的微小位移）。

### 5.2 PoseArray 中的 box 名称编码

`PoseArray` 消息没有字段存储每个 pose 的名称，因此使用 `header.frame_id` 字段存储逗号分隔的 box 名称列表，与 `poses` 数组一一对应：
```
header.frame_id = "box_0,box_1,box_2,box_3"
poses = [pose_0, pose_1, pose_2, pose_3]  # 按名称排序
```

### 5.3 相机 TF 发布

- Gazebo 相机插件设置 `publish_tf:=false`，避免与 spawn_boxes_node 发布的静态 TF 冲突
- spawn_boxes_node 发布 `world → camera_link` 静态 TF
- 相机位置: (0.40, -0.15, 1.5)，pitch=π (朝下)

### 5.4 ATTACH 失败处理

1. **"already attached"**: 先调用 detach 解绑，再重试 attach
2. **绑错 box**: 检测 `result.message` 中是否包含期望的 box 名称，若不匹配则 detach 后重试
3. **最多重试 3 次**: 超过则跳过当前 block

### 5.5 碰撞体临时移除策略

| 阶段 | 移除 | 原因 |
|------|------|------|
| GRASP | 当前 box | 允许吸盘接触 |
| LIFT | 未拾取 box | 水平方向可能经过 |
| PRE_PLACE | 未拾取 + 已放置 box | 安全高度水平移动 |
| PLACE | 已放置 box | attached box 与相邻 box 碰撞 padding 误判 |
| RETREAT | 已放置 box | 垂直上升时碰撞检测冲突 |

## 六、启动指令

### 方式一：一键启动（推荐）

```bash
cd ~/aubo_ros2_ws && source /opt/ros/humble/setup.bash && source install/setup.bash && \
ros2 launch aubo_palletizing vision_palletizing.launch.py
```

可选参数：
```bash
ros2 launch aubo_palletizing vision_palletizing.launch.py seed:=42 num_boxes:=4
```

### 方式二：分步启动（便于调试）

**终端1：Gazebo（含相机，不含 box）**
```bash
cd ~/aubo_ros2_ws && source /opt/ros/humble/setup.bash && source install/setup.bash && \
ros2 launch aubo_gazebo palletizing.launch.py
```

**终端2：MoveIt2（等 Gazebo 加载完）**
```bash
cd ~/aubo_ros2_ws && source /opt/ros/humble/setup.bash && source install/setup.bash && \
ros2 launch aubo_moveit_config aubo_moveit.launch.py use_sim_time:=true
```

**终端3：spawn_boxes_node（随机位置）**
```bash
cd ~/aubo_ros2_ws && source /opt/ros/humble/setup.bash && source install/setup.bash && \
ros2 run aubo_palletizing spawn_boxes_node
```
固定种子（可复现）: `--ros-args -p seed:=42`

**终端4：suction_controller**
```bash
cd ~/aubo_ros2_ws && source /opt/ros/humble/setup.bash && source install/setup.bash && \
ros2 run aubo_palletizing suction_controller_node
```

**终端5：palletizing_task_node（视觉模式）**
```bash
cd ~/aubo_ros2_ws && source /opt/ros/humble/setup.bash && source install/setup.bash && \
ros2 run aubo_palletizing palletizing_task_node --ros-args -p use_vision:=true
```

非视觉模式（使用预定义位姿）: 去掉 `-p use_vision:=true`

### 调试命令

```bash
# 检查 spawn 结果
ros2 topic echo /palletizing/spawn_result --once

# 检查视觉检测结果
ros2 topic echo /palletizing/detected_blocks --once

# 检查状态机
ros2 topic echo /palletizing/state

# 检查相机话题
ros2 topic list | grep camera

# 检查 TF
ros2 run tf2_ros tf2_echo world camera_link

# 查看相机画面
rqt_image_view  # 选择 /camera/rgb/image_raw
```

## 七、与 Step1 的主要差异

| 项目 | Step1 (固定位姿) | Step2 (视觉+随机) |
|------|------------------|-------------------|
| box 位置 | world 文件写死 | spawn_boxes_node 随机生成 |
| 位姿获取 | BLOCK_INITIAL_POSES 写死 | 订阅 /palletizing/detected_blocks |
| 相机 | 无 | overhead RGB-D 相机 |
| ArUco 标记 | 无 | box 顶面贴 ArUco 标记 |
| TF | 无 camera_link | world → camera_link 静态 TF |
| attach 失败处理 | 直接失败 | 先 detach 再重试 |
| 启动节点数 | 3 (Gazebo + MoveIt + task) | 5 (+ spawn + suction + vision) |
| Gazebo world | 含 4 个 box | 不含 box，运行时动态 spawn |
