# Aubo i5 视觉码垛系统 — 完整技术路线

---

## 一、项目概述

基于 ROS2 Humble + MoveIt2 + Gazebo 11 仿真环境，实现 Aubo i5 六轴机械臂配合吸盘末端执行器，完成 4 个物料块（6cm 立方体）从 Pick 区域到 Place 区域的 2×2 一层码垛任务。

系统分两个阶段实现：

| 阶段 | 名称 | 视觉方案 | 抓取坐标来源 | 状态 |
|------|------|---------|------------|------|
| **阶段一** | 2×2 伪视觉码垛 | spawn_boxes_node 发布预定义坐标 | `/palletizing/detected_blocks`（spawn 精确坐标） | ✅ 已完成 |
| **阶段二** | 2×2 纯视觉码垛 | pick_rgbd_camera + AuboRgbdVisionNode | `/palletizing/detected_blocks`（RGB-D 深度几何定位） | ✅ 已完成 |

**当前状态**：阶段二纯视觉码垛全流程已测试通过。RGB-D 视觉定位精度 avg_err ≈ 2~3mm，吸盘 attach/detach 服务调用正常，4 个物料块可完整完成 Pick→Place 码垛任务。详见 [RGB-D_技术路线.md](RGB-D_技术路线.md)。

---

## 二、阶段任务对比

### 2.1 阶段一：2×2 伪视觉码垛

**核心思路**：spawn_boxes_node 生成物料块时已知精确坐标，直接发布到 `/palletizing/detected_blocks`，palletizing_task_node 读取后执行码垛。无需任何相机或视觉算法。

**数据流**：
```
spawn_boxes_node
  ├─ Gazebo SpawnEntity 服务 → 生成 box_0~box_3
  ├─ 发布 /palletizing/detected_blocks (PoseArray)
  │   header.frame_id = "box_0,box_1,box_2,box_3"
  │   poses[i] = (x_spawn, y_spawn, 0.03, qx=0, qy=0, qz=0, qw=1)
  └─ 发布 /palletizing/spawn_result (String)
       │
       ▼
palletizing_task_node (use_vision:=false)
  └─ 读取 detected_blocks → 11步状态机 → MoveIt2 规划执行
```

**特点**：
- 抓取坐标 100% 精确（直接来自 spawn 位置）
- 无需相机、无需视觉算法、无需 TF 变换
- 仅验证机械臂运动规划和吸盘操作的正确性
- 不适用于真实场景（真实场景中物料位置未知）

### 2.2 阶段二：2×2 纯视觉码垛

**核心思路**：使用 RGB-D 相机获取深度图，通过深度几何视觉定位算法检测物料块位置，替代 spawn_boxes_node 的预定义坐标。

**数据流**：
```
Gazebo pick_rgbd_camera
  ├─ /pick_camera/depth/image_raw (32FC1, BEST_EFFORT)
  ├─ /pick_camera/rgb/camera_info (RELIABLE)
  └─ /pick_camera/rgb/image_raw (bgr8, BEST_EFFORT)
       │
       ▼
aubo_rgbd_vision (vision_node.py)
  ├─ 深度图反投影 → 相机坐标点云
  ├─ TF 变换 → world 坐标系
  ├─ ROI 裁剪 + 高度分割 + heightmap + 连通域
  ├─ 贪心最近邻匹配 → box 名称关联
  └─ 发布 /palletizing/detected_blocks (PoseArray)
       │
       ▼
palletizing_task_node (use_vision:=true)
  ├─ 首次收到有效数据时做快照（运动中不再更新，避免遮挡）
  ├─ 快照 x/y + 预定义 z → 抓取位姿
  └─ 11步状态机 → MoveIt2 规划执行
```

**与阶段一的关键区别**：

| 维度 | 阶段一（伪视觉） | 阶段二（纯视觉） |
|------|----------------|----------------|
| 坐标来源 | spawn 精确坐标 | RGB-D 深度几何定位 |
| 定位精度 | 0mm（精确） | ~2-3mm（测试验证） |
| 需要相机 | 否 | 是（pick_rgbd_camera） |
| 需要视觉算法 | 否 | 是（深度反投影+高度分割） |
| 需要 TF 变换 | 否 | 是（optical_frame→world） |
| 受遮挡影响 | 否 | 是（运动中相机被遮挡） |
| 适用真实场景 | 否 | 是（方案可迁移） |
| spawn_boxes 话题 | `/palletizing/detected_blocks` | `/palletizing/spawn_positions`（仅对比用） |
| palletizing_task 参数 | `use_vision:=false` | `use_vision:=true` |

**阶段二新增/修改的文件**：

| 文件 | 变更 | 说明 |
|------|------|------|
| `palletizing.world` | 修改 pick_rgbd_camera 位置 | pitch=π→π/2, z=1.10→1.14, 移除 overhead_camera |
| `vision_node.py` | 新建 | RGB-D 深度几何视觉定位节点 |
| `test_vision.py` | 新建 | 独立视觉测试脚本 |
| `spawn_boxes_node.py` | 修改 | 话题改为 `/palletizing/spawn_positions`，移除 ArUco/TF |
| `palletizing_task_node.py` | 修改 | 添加视觉快照模式，fallback 逻辑 |
| `vision_palletizing.launch.py` | 修改 | 添加 vision_node、静态 TF、use_vision:=true |

---

## 三、系统架构

```
┌─────────────────────────────────────────────────────────────────┐
│                        Gazebo 11 仿真环境                        │
│  ┌──────────┐  ┌──────┐  ┌──────┐  ┌──────┐  ┌──────┐        │
│  │ Aubo i5  │  │box_0 │  │box_1 │  │box_2 │  │box_3 │        │
│  │ 机械臂    │  │(随机)│  │(随机)│  │(随机)│  │(随机)│        │
│  └──────────┘  └──────┘  └──────┘  └──────┘  └──────┘        │
│  ┌──────────────────┐                                           │
│  │ pick_rgbd_camera │  ← 唯一相机（阶段二）                      │
│  │ (1.14m,pitch=π/2)│                                           │
│  └──────────────────┘                                           │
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
│  │ spawn_boxes_node  │  │ aubo_rgbd_vision     │                │
│  │ (随机spawn+位置发布)│  │ (RGB-D几何视觉定位)    │                │
│  └───────────────────┘  └──────────────────────┘                │
│       │                        │                          │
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

## 四、快速启动

### 方式一：一键启动（纯视觉模式，推荐）

```bash
cd ~/aubo_ros2_ws && source /opt/ros/humble/setup.bash && source install/setup.bash && \
ros2 launch aubo_palletizing vision_palletizing.launch.py

cd ~/aubo_ros2_ws && source /opt/ros/humble/setup.bash && source install/setup.bash && \
ros2 launch aubo_palletizing vision_palletizing.launch.py     multi_sku:=true num_boxes:=6 vlm_use:=true vlm_model:=glm-4.6v     2>&1 | tee /tmp/palletizing.log
```

该 launch 文件自动按顺序启动：Gazebo → MoveIt2 → spawn_boxes → suction_controller → 静态TF → aubo_rgbd_vision → palletizing_task(use_vision:=true)

### 方式二：分步启动（便于调试）

```bash
# 终端1：Gazebo 仿真环境（含 pick_rgbd_camera）
cd ~/aubo_ros2_ws && source /opt/ros/humble/setup.bash && source install/setup.bash && \
ros2 launch aubo_gazebo palletizing.launch.py

# 终端2：MoveIt2（等 Gazebo 加载完成后）
cd ~/aubo_ros2_ws && source /opt/ros/humble/setup.bash && source install/setup.bash && \
ros2 launch aubo_moveit_config aubo_moveit.launch.py use_sim_time:=true

# 终端3：spawn 物料块 + 吸盘控制器
cd ~/aubo_ros2_ws && source /opt/ros/humble/setup.bash && source install/setup.bash && \
ros2 run aubo_palletizing spawn_boxes_node && \
ros2 run aubo_palletizing suction_controller_node

# 终端4：RGB-D 视觉节点
cd ~/aubo_ros2_ws && source /opt/ros/humble/setup.bash && source install/setup.bash && \
ros2 run aubo_palletizing vision_node

# 终端5：码垛任务（视觉模式）
cd ~/aubo_ros2_ws && source /opt/ros/humble/setup.bash && source install/setup.bash && \
ros2 run aubo_palletizing palletizing_task_node --ros-args \
  -p use_vision:=True -p vision_timeout:=10.0
```

### 快速清除终端任务

```bash
pkill -9 -f gzserver; pkill -9 -f gzclient; pkill -9 -f ros2; sleep 2
```

### 视觉独立测试

```bash
# 终端1-3：同上（Gazebo + MoveIt2 + spawn）
# 终端4：运行视觉测试（30帧采集 + 精度对比）
cd ~/aubo_ros2_ws && source /opt/ros/humble/setup.bash && source install/setup.bash && \
python3 src/aubo_palletizing/aubo_palletizing/test_vision.py
```

### 启动顺序

1. **Gazebo** → 加载仿真世界、机械臂、pick_rgbd_camera、IFRA LinkAttacher 插件
2. **MoveIt2** → 依赖 `/joint_states`，等 Gazebo 完全加载后启动
3. **spawn_boxes_node** → 随机生成 4 个 box，发布位置到 `/palletizing/spawn_positions`
4. **suction_controller_node** → 提供 attach/detach 服务
5. **静态 TF** → world→pick_rgbd_camera_link→pick_rgbd_camera_optical_frame
6. **aubo_rgbd_vision** → 订阅 RGB-D 相机，深度几何定位，发布 box x/y 到 `/palletizing/detected_blocks`
7. **palletizing_task_node** → 订阅 detected_blocks，首次快照视觉 x/y，fallback 到预定义坐标

### 调试命令

```bash
# 检查相机话题
ros2 topic list | grep pick_camera
# /pick_camera/rgb/image_raw
# /pick_camera/depth/image_raw
# /pick_camera/rgb/camera_info
# /pick_camera/depth/points

# 检查视觉检测结果
ros2 topic echo /palletizing/detected_blocks --once

# 检查调试图像
ros2 topic echo /palletizing/debug/heightmap --once
ros2 topic echo /palletizing/debug/block_mask --once
ros2 topic echo /palletizing/debug/marked_image --once

# 检查状态机
ros2 topic echo /palletizing/state

# 检查 TF
ros2 run tf2_ros tf2_echo world pick_rgbd_camera_optical_frame

# 查看相机画面
rqt_image_view
```

---

## 五、ROS2 话题与服务

### 5.1 话题

| 话题 | 类型 | 发布者 | 订阅者 | 说明 |
|------|------|--------|--------|------|
| `/palletizing/detected_blocks` | `PoseArray` | aubo_rgbd_vision | palletizing_task_node | 视觉检测物料块位姿 |
| `/palletizing/spawn_positions` | `PoseArray` | spawn_boxes_node | aubo_rgbd_vision | spawn 精确坐标（精度对比用） |
| `/palletizing/spawn_result` | `String` | spawn_boxes_node | - | spawn 结果通知 |
| `/palletizing/state` | `String` | palletizing_task_node | - | 状态机当前状态 |
| `/pick_camera/rgb/image_raw` | `Image` | Gazebo (libgazebo_ros_camera.so) | aubo_rgbd_vision | Pick 区域 RGB 图像 (bgr8) |
| `/pick_camera/depth/image_raw` | `Image` | Gazebo (libgazebo_ros_camera.so) | aubo_rgbd_vision | Pick 区域深度图 (32FC1) |
| `/pick_camera/rgb/camera_info` | `CameraInfo` | Gazebo (libgazebo_ros_camera.so) | aubo_rgbd_vision | Pick 相机内参 (RELIABLE QoS) |
| `/pick_camera/depth/points` | `PointCloud2` | Gazebo (libgazebo_ros_camera.so) | - | Pick 区域点云 |
| `/palletizing/debug/heightmap` | `Image` | aubo_rgbd_vision | - | 高程图可视化 |
| `/palletizing/debug/block_mask` | `Image` | aubo_rgbd_vision | - | 物料块掩码 |
| `/palletizing/debug/marked_image` | `Image` | aubo_rgbd_vision | - | 标注图像 |
| `/joint_states` | `JointState` | ros2_control | palletizing_task_node | 关节状态 |
| `/model_states` | `ModelStates` | Gazebo | suction_controller_node | 模型位置 |

### 5.2 服务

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

### 5.3 TF 树

```
world
├── base_link → shoulder_Link → upperArm_Link → foreArm_Link → wrist1_Link → wrist2_Link → wrist3_Link → ee_link
│                                                                                                        → suction_cup_link → suction_tip_link
└── pick_rgbd_camera_link (静态 TF，由 vision_node / launch 发布)
    位置: (0.58, -0.15, 1.14)
    朝向: pitch=π/2 (垂直朝下)，四元数=(0, 0.7071, 0, 0.7071)
    └── pick_rgbd_camera_optical_frame (静态 TF)
        旋转: link→optical 标准旋转
        四元数=(-0.5, 0.5, -0.5, 0.5)
```

---

## 六、硬件模型

### 6.1 机械臂：Aubo i5

- **类型**：6 轴协作机械臂
- **关节链**：`base_link → shoulder_Link → upperArm_Link → foreArm_Link → wrist1_Link → wrist2_Link → wrist3_Link → ee_link`
- **关节名称**：`shoulder_joint, upperArm_joint, foreArm_joint, wrist1_joint, wrist2_joint, wrist3_joint`
- **Home 位置**：所有关节角度为 0°，机械臂竖直向上
- **URDF**：`aubo_description/urdf/aubo_i5.urdf.xacro`，通过 xacro 宏系统生成

### 6.2 吸盘末端执行器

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

### 6.3 物料块

- **尺寸**：0.06m × 0.06m × 0.06m（6cm 立方体）
- **命名**：box_0 ~ box_3（与 ArUco marker ID 对应）
- **颜色**：蓝色(box_0)、绿色(box_1)、橙色(box_2)、粉色(box_3)
- **质量**：0.5kg（model.sdf 中定义）
- **属性**：`static=false`，启用物理引擎重力控制
- **位置**：随机生成（spawn_boxes_node），区域 x∈[0.25,0.55], y∈[-0.30,-0.05]，最小间距 0.10m
- **SDF 模型**：`aubo_gazebo/models/box/model.sdf`，碰撞尺寸 0.1m（含 padding）

### 6.4 Pick 区域 RGB-D 相机（pick_rgbd_camera）

- **位置**：(0.58, -0.15, 1.14)，Pick 区域上方 1.14m
- **朝向**：pitch=π/2（垂直朝下），z 轴指向世界 -z 方向
- **参数**：640×480, FOV 60°, 10Hz, 深度范围 0.1~2.0m
- **Gazebo 插件**：`libgazebo_ros_camera.so`（`<sensor type="depth">`，ROS2 Humble 不含 openni_kinect）
- **SDF 配置要点**：
  - `<sensor type="depth">` + `<depth_camera/>` 标签
  - 图像格式 `B8G8R8`（非 R8G8B8）
  - 话题重映射：`pick_camera/image_raw→rgb/image_raw`，`pick_camera/depth/image_raw→depth/image_raw` 等
  - `frame_name` 设为 `pick_rgbd_camera_optical_frame`
- **话题**：`/pick_camera/rgb/image_raw`, `/pick_camera/depth/image_raw`, `/pick_camera/rgb/camera_info`, `/pick_camera/depth/points`
- **QoS**：camera_info 使用 RELIABLE，image 使用 BEST_EFFORT
- **TF frame**：`pick_rgbd_camera_optical_frame`（通过静态 TF 发布）
- **TF 变换链**：
  - world → pick_rgbd_camera_link：平移(0.58, -0.15, 1.14)，旋转 q=(0, 0.7071, 0, 0.7071)（pitch=π/2）
  - pick_rgbd_camera_link → pick_rgbd_camera_optical_frame：平移(0,0,0)，旋转 q=(-0.5, 0.5, -0.5, 0.5)（link→optical 标准旋转）
- **定义位置**：`palletizing.world` 中直接定义
- **用途**：RGB-D 深度几何视觉定位，aubo_rgbd_vision 订阅
- **实测精度**：avg_err ≈ 2~3mm（与 spawn 精确坐标对比）

---

## 七、场景布局

### 7.1 坐标系

- **world 原点**：机械臂 base_link 位置，地面 z=0
- **物料块中心 z**：`BOX_HALF = 0.03m`（放在地面上）
- **物料块顶部 z**：`BOX_TOP_Z = 0.06m`

### 7.2 Pick 区域

物料块由 spawn_boxes_node 随机生成，区域范围：
- x: [0.25, 0.55]
- y: [-0.30, -0.05]
- 最小间距：0.10m（中心距）

### 7.3 Place 区域（2×2 码放）

| 物料块 | x (m) | y (m) | z (m) |
|--------|-------|-------|-------|
| box_0  | 0.35  | 0.15  | 0.03  |
| box_1  | 0.35  | 0.21  | 0.03  |
| box_2  | 0.41  | 0.15  | 0.03  |
| box_3  | 0.41  | 0.21  | 0.03  |

间距 = 0.06m（紧密排列，空间利用率优先）

### 7.4 各阶段高度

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

## 八、末端执行器朝向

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

## 九、状态机流程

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

## 十、运动规划技术细节

### 10.1 OMPL 规划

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

### 10.2 笛卡尔直线规划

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

### 10.3 关节空间规划

**适用步骤**：GO_HOME

如果当前关节位置已经接近目标（最大误差 < 0.05rad），直接跳过执行。

---

## 十一、吸盘绑定机制

### 11.1 IFRA LinkAttacher

通过 Gazebo fixed joint 物理绑定，不模拟真空吸附：
- **绑定**：创建 fixed joint，物理引擎自动跟随，无震荡
- **解绑**：删除 fixed joint，box 恢复自由体，受重力落地面

**IFRA LinkAttacher 使用全局变量 `IsAttached`**，一次只能绑定一个 joint，符合码垛场景。

### 11.2 Attach 流程

1. **安全 detach**：先调用 `/suction/detach` 确保吸盘空闲（防止残留绑定导致 "already attached"）
2. **临时移除碰撞体**：移除当前 box 和已放置 box 的碰撞体，避免 MoveIt 误判
3. **SetEntityState 对齐**：将 box 精确移动到吸盘正下方（box 顶部与吸盘齐平）
4. **调用 `/suction/attach`**：IFRA LinkAttacher 创建 fixed joint
5. **MoveIt2 更新**：添加 attached collision object
6. **恢复碰撞体**：恢复之前临时移除的已放置 box 碰撞体
7. **延迟 1.0s**：确保 Gazebo attach 稳定后进入 LIFT

### 11.3 Detach 流程

1. **SetEntityState 精确放置**：box 仍被固定，先定位到目标位置
2. **调用 `/suction/detach`**：删除 fixed joint，box 恢复重力
3. **SetEntityState 重新定位**：防止物理碰撞导致 box 弹开
4. **GetEntityState 验证**：检查放置位置误差
5. **MoveIt2 更新**：解绑 + 添加到目标位置作为 world collision object

### 11.4 Suction Controller 关键参数

```python
robot_model_name = 'aubo'        # Gazebo 中机器人模型名
robot_link_name = 'wrist3_Link'  # 物理引擎中实际存在的 link
box_link_name = 'link'           # box 的 link 名
ATTACH_XY_THRESHOLD = 0.06       # xy 距离阈值 60mm
ATTACH_Z_THRESHOLD = 0.02        # z 误差阈值 20mm
```

> `robot_link_name` 必须使用 `wrist3_Link`，因为 `suction_cup_link` 和 `suction_tip_link` 通过 fixed joint 连接到 `wrist3_Link`，Gazebo 物理引擎会将它们合并到父 link。

---

## 十二、碰撞体管理策略

### 12.1 临时移除规则

| 阶段 | 移除对象 | 原因 |
|------|---------|------|
| GRASP | 当前 box | 允许吸盘接触 |
| LIFT | 未拾取 box | 避免 MoveIt 误判碰撞 |
| PRE_PLACE | 未拾取 box + 已放置 box | 安全高度确保物理不碰撞 |
| PLACE | 已放置 box | attached box 与相邻 box 间距小，MoveIt padding 误判 |
| RETREAT | 已放置 box | 垂直上升时可能碰撞检测冲突 |

### 12.2 恢复时机

- **已放置 box**：在 ATTACH 成功后恢复（`_restore_placed_blocks`）
- **所有临时移除**：在 DETACH 完成后恢复（`_restore_all_temp_blocks`）

---

## 十三、RGB-D 相机视觉方案

### 13.1 方案概述

采用 **RGB-D 深度几何视觉定位**方案，仅基于深度图和几何特征（不使用颜色分割、不使用 ArUco 标记），通过深度图反投影→坐标变换→高度分割→连通域分析，实现物料块中心 x/y 坐标的检测。

**核心设计原则**：
- 视觉只负责定位 Pick 区域物料块的 x/y 坐标
- z 固定为 0.03m（BOX_HALF），抓取高度由 palletizing_task_node 中 GRASP_Z 控制
- 放置位置由代码直接指定，不依赖视觉
- 不改变 MoveIt2 规划、CartesianPath、suction attach/detach 逻辑

### 13.2 RGB-D 相机配置

**Gazebo 模型**：`pick_rgbd_camera`（palletizing.world 中定义）

**SDF 关键参数**：
```xml
<model name="pick_rgbd_camera">
  <static>true</static>
  <!-- 位置：Pick区域上方1.14m，pitch=π/2垂直朝下看 -->
  <pose>0.58 -0.15 1.14 0.00000 1.57080 0.00000</pose>
  <link name="pick_rgbd_camera_link">
    <sensor name="pick_camera_sensor" type="depth">
      <always_on>true</always_on>
      <update_rate>10</update_rate>
      <camera>
        <horizontal_fov>1.047</horizontal_fov>
        <image>
          <width>640</width>
          <height>480</height>
          <format>B8G8R8</format>
        </image>
        <depth_camera/>
        <clip>
          <near>0.1</near>
          <far>2.0</far>
        </clip>
      </camera>
      <plugin name="pick_camera_plugin" filename="libgazebo_ros_camera.so">
        <ros>
          <namespace>/pick_camera</namespace>
          <remapping>pick_camera/image_raw:=rgb/image_raw</remapping>
          <remapping>pick_camera/depth/image_raw:=depth/image_raw</remapping>
          <remapping>pick_camera/camera_info:=rgb/camera_info</remapping>
          <remapping>pick_camera/depth/camera_info:=depth/camera_info</remapping>
          <remapping>pick_camera/points:=depth/points</remapping>
        </ros>
        <camera_name>pick_camera</camera_name>
        <frame_name>pick_rgbd_camera_optical_frame</frame_name>
        <min_depth>0.1</min_depth>
        <max_depth>2.0</max_depth>
      </plugin>
    </sensor>
  </link>
</model>
```

**Gazebo 插件说明**：`libgazebo_ros_camera.so`（`<sensor type="depth">`）
- ROS2 Humble 不包含 `libgazebo_ros_openni_kinect.so`，必须使用此插件
- 基于 GPU 深度缓冲区渲染深度图（非射线碰撞检测）
- `ground_plane` 不被深度渲染检测（无限平面无 visual mesh），但物料块有 visual mesh 可被检测

**发布话题**：
| 话题 | 类型 | QoS | 说明 |
|------|------|-----|------|
| `/pick_camera/rgb/image_raw` | `Image(bgr8)` | BEST_EFFORT | RGB 图像 |
| `/pick_camera/depth/image_raw` | `Image(32FC1)` | BEST_EFFORT | 深度图（单位 m） |
| `/pick_camera/rgb/camera_info` | `CameraInfo` | RELIABLE | 相机内参 |
| `/pick_camera/depth/points` | `PointCloud2` | BEST_EFFORT | 点云 |

### 13.3 坐标系与 TF 变换

**TF 变换链**：

```
world
└── pick_rgbd_camera_link          ← 静态 TF（vision_node 或 launch 发布）
    位置: (0.58, -0.15, 1.14)
    旋转: q=(0, 0.7071, 0, 0.7071)  ← pitch=π/2（垂直朝下）
    │
    └── pick_rgbd_camera_optical_frame  ← 静态 TF
        位置: (0, 0, 0)
        旋转: q=(-0.5, 0.5, -0.5, 0.5)  ← link→optical 标准旋转
```

**坐标系说明**：
- `pick_rgbd_camera_link`：相机物理安装坐标系，pitch=π/2 表示绕 Y 轴旋转 90°（从水平变为垂直朝下）
- `pick_rgbd_camera_optical_frame`：光学坐标系（x右, y下, z前=朝下），深度图数据在此坐标系下
- 深度图反投影得到的点云在 optical_frame 下，需通过 TF 变换到 world 坐标系

**静态 TF 发布方式**（二选一）：
1. vision_node 启动时自动发布（`StaticTransformBroadcaster`）
2. launch 文件中通过 `Node(package='tf2_ros', executable='static_transform_publisher', ...)` 发布

### 13.4 视觉节点处理流程

**节点**：`aubo_rgbd_vision`（`vision_node.py` → `AuboRgbdVisionNode`）

**订阅策略**：单独订阅深度图、相机信息和 RGB 图像（非 message_filters 同步）
- 原因：Gazebo 相机插件发布图像话题 QoS 为 BEST_EFFORT，与 `ApproximateTimeSynchronizer` 存在兼容性问题，导致数据无法同步
- 方案：在深度图回调中处理，使用最新缓存的 CameraInfo 和 RGB 图像

**处理流程**：

```
深度图回调 (_depth_cb)
  │
  ├─ 1. 深度图转 float32（16UC1÷1000 或 32FC1 直接使用）
  │
  ├─ 2. CameraInfo 内参反投影 → 相机坐标点云
  │     对每个有效深度像素 (u,v)：
  │       z_cam = depth[v,u]
  │       x_cam = (u - cx) * z_cam / fx
  │       y_cam = (v - cy) * z_cam / fy
  │
  ├─ 3. TF 变换：pick_rgbd_camera_optical_frame → world
  │     将点云从相机坐标系转换到世界坐标系
  │
  ├─ 4. ROI 裁剪（world 坐标系）
  │     x: [0.20, 0.60]  （覆盖 spawn 范围 [0.25,0.55]，留余量）
  │     y: [-0.35, 0.00] （覆盖 spawn 范围 [-0.30,-0.05]，留余量）
  │     z: [-0.01, 0.12]
  │
  ├─ 5. 高度阈值分割
  │     保留 0.015 < z < 0.080 的点（去除地面 z≈0 和过高点）
  │
  ├─ 6. 投影为俯视 heightmap
  │     分辨率 2mm，每个像素记录该 (x,y) 位置的最高 z 值
  │
  ├─ 7. 形态学 open/close 去噪 → 连通域分析
  │     connectedComponentsWithStats
  │     面积过滤：150 < area < 1800（理论 ~900 像素）
  │
  ├─ 8. 计算每个连通域的中心 (cx, cy) → world 坐标
  │
  ├─ 9. 贪心最近邻匹配
  │     将检测到的位置与 BLOCK_NAMES 关联
  │     使用 spawn_positions 话题的精确坐标作为参考
  │
  └─ 10. 发布 PoseArray 到 /palletizing/detected_blocks
        header.frame_id = "box_0,box_1,box_2,box_3"
        poses[i] = (x, y, 0.03, qx=0, qy=0, qz=0, qw=1)
```

**关键参数**：
```python
# Pick ROI（world 坐标系，单位 m）
ROI_X_MIN, ROI_X_MAX = 0.20, 0.60
ROI_Y_MIN, ROI_Y_MAX = -0.35, 0.00
ROI_Z_MIN, ROI_Z_MAX = -0.01, 0.12

# 物料块高度阈值（world z）
HEIGHT_MIN = 0.015   # 地面 z≈0，物料块 z≈0.03~0.06
HEIGHT_MAX = 0.080

# Heightmap 分辨率
HEIGHTMAP_RES = 0.002  # 2mm

# 连通域面积范围
AREA_MIN = 150         # box 0.06×0.06m → 理论 ~900 像素
AREA_MAX = 1800

# 预期检测 box 数量
EXPECTED_BOXES = 4
```

**调试话题**：
| 话题 | 类型 | 说明 |
|------|------|------|
| `/palletizing/debug/heightmap` | `Image` | 高程图可视化 |
| `/palletizing/debug/block_mask` | `Image` | 物料块掩码 |
| `/palletizing/debug/marked_image` | `Image` | 标注图像（RGB + 检测框） |

### 13.5 视觉数据快照策略

**问题**：机械臂运动时会遮挡相机视野，持续更新视觉数据会导致检测位置错误。

**解决方案**：palletizing_task_node 采用**快照策略**——只在首次收到有效视觉数据时做快照，运动过程中不再更新。

```python
def _vision_callback(self, msg):
    """接收视觉检测结果
    策略：只在首次收到有效数据时做快照，后续不再更新。
    """
    if self._vision_snapshot is not None:
        return  # 快照已采集，忽略后续更新

    # 解析并验证数据有效性
    # 所有 block 的 x/y 都不能接近 0（未匹配的 block 会被设为 0,0）
    ...

    # 快照：保存首次有效数据
    self._vision_snapshot = dict(detected)
    self._vision_received = True
```

**数据有效性检查**：
- 所有 block 的 x/y 不能接近 0（未匹配的 block 位置会被设为 (0,0)）
- 检测数量必须与预期一致

**fallback 逻辑**：
- 若视觉快照中某 block 位置无效（x/y≈0），回退到 `BLOCK_INITIAL_POSES` 预定义坐标
- 若视觉数据超时（10s），回退到预定义坐标

### 13.6 独立视觉测试

**脚本**：`test_vision.py`（`VisionTester` 节点）

**功能**：
1. 采集 30 帧视觉数据，每帧输出检测数量和位置
2. 与 spawn 位置对比，计算误差
3. 30 帧后输出汇总报告：检测成功率、位置标准差、平均/最大误差

**运行方式**：
```bash
# 终端1-3：Gazebo + MoveIt2 + spawn_boxes
# 终端4：视觉测试
cd ~/aubo_ros2_ws && source /opt/ros/humble/setup.bash && source install/setup.bash && \
python3 src/aubo_palletizing/aubo_palletizing/test_vision.py
```

**实测结果**：avg_err ≈ 2~3mm，满足抓取需求。

### 13.7 深度传感器技术说明

**ground_plane 不被检测的原因**：
- `libgazebo_ros_camera.so` 基于 GPU 深度缓冲区渲染，需要模型有 visual mesh
- Gazebo `ground_plane` 只有无限平面碰撞体（物理引擎用），无有限 visual mesh
- 深度射线穿过 ground_plane，返回 inf 或远处环境距离

**为什么当前方案可行**：
- 物料块（box model）有 visual mesh，可被深度渲染检测
- 相机 pitch=π/2 垂直朝下，深度图可获取物料块表面深度
- 通过高度阈值分割（z > 0.015m）去除地面噪声，保留物料块点云
- 不依赖地面深度数据，仅依赖物料块本身的深度信息

### 13.8 PoseArray 编码规则

```python
# header.frame_id 存放 box 名称（逗号分隔）
msg.header.frame_id = 'box_0,box_1,box_2,box_3'
# poses 列表按名称排序，一一对应
msg.poses = [pose_box_0, pose_box_1, pose_box_2, pose_box_3]
```

### 13.9 视觉模式集成（palletizing_task_node）

**新增参数**：
```python
use_vision: bool = True          # 是否启用视觉模式
vision_timeout: float = 10.0     # 视觉数据超时（秒），从1.0s增加到10.0s
vision_topic: str = '/palletizing/detected_blocks'
```

**`_get_block_pose(block_name)` 逻辑**：
- 视觉模式 + 快照可用 → 使用视觉 x/y，保留预定义 z 和 orientation
- 快照位置无效（x/y≈0）→ fallback 到 `BLOCK_INITIAL_POSES`
- 非视觉模式 → 直接使用 `BLOCK_INITIAL_POSES`

**日志输出**：
```
Vision snapshot captured: box_0:(0.350,-0.200,0.030), box_1:...
box_0 pick source=vision, x/y=(0.350,-0.200), z=0.030
# 或
box_0 not in detected_poses, using fallback
```

### 13.10 spawn_boxes_node 角色变化

| 阶段 | 发布话题 | 说明 |
|------|---------|------|
| 阶段一（伪视觉） | `/palletizing/detected_blocks` | 直接提供抓取坐标 |
| 阶段二（纯视觉） | `/palletizing/spawn_positions` | 仅用于精度对比，不参与抓取 |

阶段二的 spawn_boxes_node：
- 移除了 ArUco 标记和相机 TF 相关代码
- 话题从 `/palletizing/detected_blocks` 改为 `/palletizing/spawn_positions`
- aubo_rgbd_vision 订阅此话题，用于贪心最近邻匹配和精度对比

---

## 十四、关节限制配置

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

## 十五、MoveIt2 配置

### 15.1 运动学求解器

文件：`aubo_moveit_config/config/kinematics.yaml`

```yaml
manipulator:
    kinematics_solver: kdl_kinematics_plugin/KDLKinematicsPlugin
    kinematics_solver_search_resolution: 0.005
    kinematics_solver_timeout: 0.5
    kinematics_solver_attempts: 5
```

### 15.2 SRDF 语义机器人描述

文件：`aubo_moveit_config/config/aubo_i5.srdf`

- **manipulator 组**：chain `base_link → ee_link`
- **endeffector 组**：`ee_link`
- **虚拟关节**：`fixed_base`（world → base_link）
- **末端执行器**：`moveit_ee`（parent_link=ee_link）

> 注意：SRDF 中 manipulator chain 的 tip_link 是 `ee_link`，但代码中 IK 目标统一使用 `suction_tip_link`。

### 15.3 OMPL 规划器配置

文件：`aubo_moveit_config/config/ompl_planning.yaml`

- 默认规划器：`RRTConnectkConfigDefault`
- 可用规划器：SBL, EST, LBKPIECE, BKPIECE, KPIECE, RRT, RRTConnect, RRTstar, TRRT, PRM, PRMstar
- `longest_valid_segment_fraction: 0.01`

### 15.4 控制器配置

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

### 15.5 Pilz 笛卡尔限制

文件：`aubo_moveit_config/config/pilz_cartesian_limits.yaml`

```yaml
cartesian_limits:
  max_trans_vel: 1.0
  max_trans_acc: 2.25
  max_trans_dec: -5.0
  max_rot_vel: 1.57
```

---

## 十六、Gazebo 仿真配置

### 16.1 World 文件

文件：`aubo_gazebo/worlds/palletizing.world`

- 物理引擎：ODE，步长 0.001s
- 插件：`gazebo_ros_state`（SetEntityState/GetEntityState）、`gazebo_link_attacher`（IFRA LinkAttacher）
- 场景：地面 + pick_rgbd_camera
- box 不在 world 中写死，由 spawn_boxes_node 动态生成

### 16.2 ros2_control 配置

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

### 16.3 Launch 启动链

`palletizing.launch.py` 启动顺序：
1. 设置 `GAZEBO_MODEL_PATH` 和 `GAZEBO_PLUGIN_PATH`
2. xacro 生成 robot_description（`use_gazebo:=true`, `use_suction_cup:=true`）
3. 启动 `robot_state_publisher`
4. 启动 Gazebo + 加载 palletizing.world
5. spawn 机械臂到 (0, 0, 0)
6. 依次加载 `joint_state_broadcaster` → `joint_trajectory_controller`

---

## 十七、关键设计决策

| 决策 | 原因 |
|------|------|
| RRTConnect 替代 RRTstar | 速度快，路径更直接，码垛场景不需要最优路径 |
| Cartesian 安全过渡 | PRE_GRASP 第 2 块起用多 waypoint 过渡，避免 OMPL 绕路 |
| 5mm 间隙 attach | 避免吸盘与 box 贴合太近导致 fixed joint 拉扯抽搐 |
| attach 前 detach | 防止残留绑定导致 "already attached" 死循环 |
| 碰撞体临时移除 | MoveIt 碰撞 padding 过于保守，紧密排列时误判碰撞 |
| 双次 SetEntityState 放置 | detach 后重新定位，防止物理碰撞导致 box 弹开 |
| 伪视觉方案 | ArUco 在 Gazebo 中不可见，spawn 位置直传更可靠 |
| RGB-D 插件选择 | ROS2 Humble 无 openni_kinect，使用 libgazebo_ros_camera.so + depth sensor |
| optical_frame 单位四元数 | pitch=π 时深度数据已在光学坐标系，与 link_frame 方向一致 |
| camera_info RELIABLE QoS | Gazebo 插件默认 RELIABLE 发布，必须匹配 |
| vision_node 自动发布 TF | 避免依赖外部 static_transform_publisher 延迟 |
| BLOCK_NAMES 从 box_0 开始 | 与 ArUco marker ID 对应（0~3） |
| wrist3_Link 作为 attach link | Gazebo 物理引擎合并 fixed joint 子 link，suction_cup/tip 不独立存在 |
| KDL 运动学求解器 | MoveIt2 默认数值 IK，适用于 6 轴机械臂 |

---

## 十八、项目目录与文件说明

> 以下仅列出与码垛系统直接相关的核心文件，不含 plan 文件夹。

### aubo_palletizing/ — 码垛任务包

| 文件 | 作用 |
|------|------|
| `aubo_palletizing/palletizing_task_node.py` | 状态机主节点，控制 11 步码垛流程（规划、抓取、放置、状态转换） |
| `aubo_palletizing/suction_controller_node.py` | 吸盘控制器节点，通过 IFRA LinkAttacher 实现 box 的物理绑定/解绑 |
| `aubo_palletizing/spawn_boxes_node.py` | 随机生成物料块并 spawn 到 Gazebo，同时发布位置作为伪视觉输入 |
| `aubo_palletizing/vision_node.py` | RGB-D 深度几何视觉定位节点（AuboRgbdVisionNode），订阅 Pick 区域相机，基于 heightmap 分割 box 并输出 x/y |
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

## 十九、下一阶段规划

### 已完成阶段

- ✅ **阶段一**：2×2 伪视觉码垛（spawn 精确坐标）
- ✅ **阶段二**：2×2 纯视觉码垛（RGB-D 深度几何定位，avg_err ≈ 2~3mm，全流程通过）

### 未来阶段规划

详见 `src/plan/VLM+RL_plan.md`：

1. **VLM 策略规划**：Qwen2.5-VL 场景理解 + 码垛策略
2. **遮挡处理**：深度图遮挡检测 + 拓扑排序抓取顺序
3. **RL 精密放置**：SAC 算法微调末端，实现紧密贴合
4. **系统集成**：VLM 规划 → MoveIt2 粗定位 → RL 精放置

---

## 二十、VLM 码垛策略优化进展（多物料块单层码垛）

### 20.1 背景

将 6 个不同尺寸的物料块（含 8cm、10cm、12cm 长条料及 4cm 小块）码放到 28cm×30cm 的码放区域。测试中发现初版策略存在三个核心问题：

1. **物料块之间缝隙过大**：下边界行只放两块就跳到中间，free interval 未填满。
2. **小物料块孤岛放置**：8cm 小块被修正到区域中央 (0.472, 0.162)，周围大片空隙。
3. **修正死循环**：几何监督修正逻辑在两个位置间来回跳 20 次仍未收敛。

### 20.2 边界填充优先策略（已实现）

在 `vlm_client.py` 中实现 `_compute_fill_state` 方法，为 VLM 提供明确的阶段状态和 free interval：

**三阶段决策**：
- **阶段A（下边界行）**：沿 +x 方向紧贴排列，铺满 `[x_min, x_max]` 下边一整行
- **阶段B（左边界列）**：沿 +y 方向紧贴排列，铺满左边一整列
- **阶段C（中间剩余）**：紧贴已放物料向内填充

**Free interval 计算**：
- 下边界行：`[x_min, x_max]` 减去所有贴 `y_min` 物料的 x 占据区间
- 左边界列：`[bottom_row_top, y_max]` 减去所有贴 `x_min` 物料的 y 占据区间

### 20.3 本次优化（针对实测问题）

#### 20.3.1 修正死循环修复（周期性振荡检测）

**问题**：`vlm_planner_node.py` 的 `_corrective_supervise` 原仅检测"x,y 同时不变"，但实测中 x 在 0.408 和 0.462 之间来回跳（避开 box_1 推到一边，避开 box_2 又推回另一边），检测不到死循环，迭代满 20 次才放弃。

**修复**：改为记录历史位置序列，检测 A,B,A,B 周期性振荡模式：

```python
history = []
for iteration in range(max_iterations):
    # ... 修正逻辑 ...
    cur_pos = (round(x, 4), round(y, 4))
    history.append(cur_pos)
    if len(history) >= 4:
        # 检查最近 4 个位置是否形成周期（A,B,A,B 模式）
        if (history[-1] == history[-3] and
                history[-2] == history[-4]):
            return None  # 立即放弃，走 fallback
```

#### 20.3.2 Free interval 可行性过滤

**问题**：box_2(0.12×0.06) + box_1(0.12×0.06) 放下后，下边界行 free = `[0.430,0.440]`(1cm) + `[0.540,0.590]`(5cm)，但剩余物料最小是 0.06×0.06 放不下，系统仍判阶段A，导致 VLM 困惑反复输出 x=0.435。

**修复**：`_compute_fill_state` 增加 `remaining_boxes` 参数，过滤掉长度 < 剩余物料最小边长的窄 interval：

```python
def filter_feasible(intervals):
    if not intervals or not remaining_boxes:
        return intervals
    min_dim = min(min(r['length'], r['width']) for r in remaining_boxes)
    return [[a, b] for a, b in intervals if (b - a) >= min_dim - 1e-6]
```

过滤后若 bottom_free 为空则自动进入阶段B，避免 VLM 在无法填充的阶段反复尝试。

#### 20.3.3 禁止孤岛放置约束

**问题**：8cm 小块被修正到区域中央 (0.472, 0.162)，四周都是空隙，导致中心不实心，多层码垛时上层无支撑。

**修复**：prompt 增加第 4 条规则：

```
4. 【禁止孤岛放置】重要：物料不得在空旷区域孤立放置（周围无已放物料或边界相邻）。
   - 放置位置必须至少有一边紧贴已放物料或区域边界，否则会形成中心空隙，
     影响多层码垛稳定性。
   - 特别禁止：小物料块放在区域中间、四周都是空隙的情况。
   - 正确做法：沿已放物料的边缘紧贴排列，让物料互相靠拢，保证中心区域是实心填充。
```

### 20.4 关键文件变更

| 文件 | 变更内容 |
|------|---------|
| `vlm_planner_node.py` | `_corrective_supervise`：振荡检测改为历史位置序列周期判定 |
| `vlm_client.py` | `_compute_fill_state`：新增 `remaining_boxes` 参数 + `filter_feasible` 过滤窄 interval |
| `vlm_client.py` | `_build_single_step_prompt`：新增"禁止孤岛放置"规则，强化中心实心约束 |

### 20.5 后续展望

当前优化解决了单层码垛的缝隙和孤岛问题。下一阶段将进入**多层码垛**，需要额外考虑：

1. **层间支撑**：上层物料必须跨接在下层两块物料之上，不得悬空
2. **层间高度对齐**：同层物料顶面高度需一致（z 方向对齐）
3. **重心稳定**：上层物料重心投影需在下层支撑面内
4. **层间旋转交错**：上下层物料方向交错排列以提高稳定性（类似砌砖墙）

---

## 二十一、贴边优先策略与全局紧凑性优化（第二轮优化）

### 21.1 实测问题复盘

在 20 节优化后再次测试，结果仍出现大间隙：

| 步骤 | pick_id | VLM输出 | 修正后 | 问题 |
|------|---------|---------|--------|------|
| 1 | box_2 | (0.37,0.09) | (0.37,0.09) | 正常 |
| 2 | box_1 | (0.43,0.09) | (0.482,0.09) | 修正推 52mm |
| 3 | box_3 | (0.35,0.2) | (0.35,0.2) | 正常 |
| 4 | box_5 | (0.35,0.28) | (0.432,0.28) | **修正推 82mm，远离左边界** |
| 5 | box_4 | (0.35,0.3) | (0.524,0.3) | **修正推 174mm，飞到右侧** |
| 6 | box_0 | (0.34,0.3) | (0.34,0.3) | 正常 |

最终垛堆中心出现大片空隙（box_4 和 box_5 之间空 52mm），中心不实心。

### 21.2 根本原因

1. **free interval 过滤过严**：box_2+box_1 后 free=[0.43,0.432](2mm)+[0.532,0.59](58mm)，剩余最小物料 60mm，58mm < 60mm 被过滤，系统误判进入阶段B，下边界行右侧空 58mm。
2. **修正逻辑只"推开"不"贴边"**：box_5 想贴左边界 (0.35,0.28) 与 box_3 重叠，修正推到 0.432（推 82mm），但实际只需推到 0.39（贴 box_3 右边，推 40mm）即可。
3. **VLM 坐标计算有误差**：box_5 想贴 box_3 上边（y=0.24）放，正确 y=0.30，但 VLM 给 0.28，差 20mm 导致重叠。
4. **fallback 网格扫描无贴边意识**：从左下角顺序扫描，可能扫到任意空位而非贴边位置。
5. **缺少全局紧凑性反馈**：VLM 不知道当前布局是否稀疏。

### 21.3 五项优化措施

#### 21.3.1 free interval 过滤增加 2mm 紧贴容差

**文件**：`vlm_client.py` `_compute_fill_state.filter_feasible`

```python
TOLERANCE = 0.002  # 2mm 紧贴容差
return [[a, b] for a, b in intervals
        if (b - a) >= min_dim - TOLERANCE]
```

58mm interval 能保留 60mm 物料候选，系统会继续填下边界行而非跳到阶段B。

#### 21.3.2 修正逻辑增加贴边吸附（核心修复）

**文件**：`vlm_planner_node.py` 新增 `_snap_to_nearest_edge` 方法

在迭代推开循环后、最终校验前，调用贴边吸附：

```python
# ===== 2.5 贴边吸附：推开后寻找最近的可贴边位置 =====
snap_pos = self._snap_to_nearest_edge(
    x, y, eff_L, eff_W, placed,
    x_min, x_max, y_min, y_max, safe_gap)
if snap_pos is not None:
    sx, sy, snap_desc = snap_pos
    if abs(sx - x) > 1e-6 or abs(sy - y) > 1e-6:
        x, y = sx, sy
```

**候选位置生成**：
- 贴每个已放物料的四条边（左/右/上/下）
- 贴区域四条边界

**选择原则**：
1. 候选位置必须合法（不越界 + 不重叠）
2. 距离当前 (x,y) 最近（最小位移）
3. 距离相同时优先贴已放物料（优于贴区域边界）

**效果**：box_5 修正后从 (0.432,0.28) 吸附到 (0.39,0.28) 贴 box_3 右边，间隙从 42mm 降到 0。

#### 21.3.3 fallback 改为贴边优先扫描

**文件**：`vlm_planner_node.py` `_single_step_fallback` 重写

三级候选策略：
1. **候选1**：贴每个已放物料四条边（按贴边数降序排序）
2. **候选2**：贴区域四条边界（左/右/下/上边界的关键点）
3. **候选3**：网格扫描兜底（贴边候选全部失败时）

新增 `count_adjacent` 函数统计候选位置贴住几个已放物料或边界，贴边数越多越优先。

#### 21.3.4 VLM prompt 增加精确坐标计算公式

**文件**：`vlm_client.py` `_build_single_step_prompt`

在规则3"接触意图"后增加精确公式：

```
【精确坐标计算公式】（务必按公式计算，不要凭感觉估坐标）：
- 贴区域下边界: y = y_min + eff_W/2
- 贴区域左边界: x = x_min + eff_L/2
- 贴前块右边（本块左边贴前块右边 x_right）: x = x_right + eff_L/2
- 贴前块上边（本块下边贴前块上边 y_top）: y = y_top + eff_W/2
...
```

避免 VLM 估坐标导致 20mm 误差。

#### 21.3.5 增加全局紧凑性指标

**文件**：`vlm_client.py` `_compute_fill_state`

新增紧凑度计算：

```python
compactness = 已放物料总面积 / 已放物料最小包围盒面积
# 1.0 = 完全实心，<0.7 = 稀疏
```

当紧凑度 < 0.7 且已放 ≥2 块时，在 prompt 中插入警告：

```
⚠ 当前布局稀疏（紧凑度=0.45），已放物料包围盒内有大量空隙，
本步必须贴已放物料填充空隙，禁止在空旷处孤立放置。
```

### 21.4 关键文件变更

| 文件 | 变更内容 |
|------|---------|
| `vlm_client.py` | `filter_feasible` 增加 2mm 紧贴容差 |
| `vlm_planner_node.py` | 新增 `_snap_to_nearest_edge` 方法，修正后贴边吸附 |
| `vlm_planner_node.py` | `_single_step_fallback` 重写为贴边优先扫描 + 网格兜底 |
| `vlm_client.py` | prompt 增加精确坐标计算公式 |
| `vlm_client.py` | `_compute_fill_state` 增加紧凑度计算 + 稀疏警告 |

### 21.5 预期效果

- box_5 修正后吸附到贴 box_3 右边，而非飞到 0.432
- box_4 修正后吸附到贴 box_5 右边，而非飞到 0.524
- 下边界行 58mm 空隙能被继续填充（容差过滤）
- VLM 按公式计算坐标，减少 20mm 误差
- 紧凑度 < 0.7 时 VLM 收到稀疏警告，主动贴边填充
