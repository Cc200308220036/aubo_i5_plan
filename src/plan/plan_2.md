# 视觉码垛系统 — 实现计划

> 目标：在现有 2×2 单层码垛系统基础上，添加 RGB-D 相机 + ArUco 视觉检测，
> 实现物料块随机放置 → 视觉定位 → MoveIt2 规划 → Pick & Place 的完整流程。

---

## 系统架构总览

```
┌──────────────────────────────────────────────────────────────────────┐
│                         Gazebo 仿真世界                               │
│                                                                      │
│   ┌──────────┐                          ┌──────────────┐            │
│   │ Aubo i5  │                          │ overhead_cam │            │
│   │ +吸盘    │                          │ (z=1.5m俯视) │            │
│   └──────────┘                          └──────┬───────┘            │
│                                               │                      │
│   ┌───┐ ┌───┐ ┌───┐ ┌───┐                    │                      │
│   │B_0│ │B_1│ │B_2│ │B_3│ ← 随机位置spawn     │                      │
│   │ArU│ │ArU│ │ArU│ │ArU│ ← 顶面ArUco标记     │                      │
│   └───┘ └───┘ └───┘ └───┘                    │                      │
└──────────────────────────────────────────────────────────────────────┘
        │                                        │
        │ /joint_states                          │ /camera/rgb/image_raw
        │                                        │ /camera/depth/image_raw
        │                                        │ /camera/rgb/camera_info
        ▼                                        ▼
┌──────────────┐  ┌────────────────────────────────────────────┐
│   MoveIt2    │  │         vision_node.py                      │
│ move_group   │  │  1. 订阅 RGB + Depth + CameraInfo           │
│              │  │  2. ArUco 检测 → 像素中心 + ID              │
│              │  │  3. 深度图 → 3D坐标（相机系）                │
│              │  │  4. camera_link→world TF → 世界坐标          │
│              │  │  5. 发布 /palletizing/detected_blocks       │
│              │  └──────────────┬─────────────────────────────┘
│              │                  │
│              │                  │ /palletizing/detected_blocks
│              │                  ▼
│              │  ┌────────────────────────────────────────────┐
│              │  │  spawn_boxes_node.py (启动时运行一次)        │
│              │  │  1. 在可达区域随机生成4个位置                 │
│              │  │  2. 调用 SpawnEntity 生成 box               │
│              │  │  3. 发布静态 TF: world → camera_link        │
│              │  └────────────────────────────────────────────┘
│              │
└──────┬───────┘
       │  /move_action
       │  /compute_cartesian_path
       ▼
┌──────────────────────────────────────────────────────────────────┐
│  palletizing_task_node.py (改造)                                  │
│  - 启动时等待 /palletizing/detected_blocks 话题                   │
│  - 从视觉获取 BLOCK_INITIAL_POSES（不再写死）                      │
│  - 添加 Planning Scene 碰撞体时使用视觉位姿                        │
│  - 其余状态机逻辑（GRASP/ATTACH/LIFT/PLACE/DETACH）不变            │
└──────────────────────────────────────────────────────────────────┘
```

### 话题/服务通信图

| 话题/服务 | 发布方 | 订阅方 | 消息类型 |
|-----------|--------|--------|----------|
| `/camera/rgb/image_raw` | Gazebo 相机插件 | vision_node | `sensor_msgs/Image` |
| `/camera/depth/image_raw` | Gazebo 相机插件 | vision_node | `sensor_msgs/Image` |
| `/camera/rgb/camera_info` | Gazebo 相机插件 | vision_node | `sensor_msgs/CameraInfo` |
| `/palletizing/detected_blocks` | vision_node | palletizing_task_node | `geometry_msgs/PoseArray` |
| `/palletizing/spawn_result` | spawn_boxes_node | (日志) | `std_msgs/String` |
| `ATTACHLINK` | suction_controller | IFRA 插件 | `AttachLink` |
| `DETACHLINK` | suction_controller | IFRA 插件 | `DetachLink` |
| `/set_entity_state` | palletizing_task_node | Gazebo | `SetEntityState` |
| `/get_entity_state` | palletizing_task_node | Gazebo | `GetEntityState` |
| `/move_action` | palletizing_task_node | MoveIt2 | `MoveGroup` |
| `/compute_cartesian_path` | palletizing_task_node | MoveIt2 | `GetCartesianPath` |

---

## 第1步：在 Gazebo 世界中添加 RGB-D 相机

### 修改文件

- `aubo_gazebo/worlds/palletizing.world`

### 改动内容

1. 在 world 文件中添加俯视 RGB-D 相机模型（静态模型）
2. 使用 `libgazebo_ros_camera.so` 插件（Gazebo 自带，无需额外安装）
3. 相机固定安装在 Pick 区域正上方，朝下拍摄

### 相机安装参数

| 参数 | 值 | 说明 |
|------|-----|------|
| 位置 | x=0.40, y=-0.15, z=1.5 | Pick 区域中心正上方 1.5m |
| 朝向 | pitch=90°（朝下） | 俯视 Pick 区域 |
| 水平视场角 | 60° (1.047 rad) | 1.5m 高度下视野宽度约 1.73m |
| 分辨率 | 640×480 | ArUco 检测足够 |
| 帧率 | 10 Hz | 码垛场景无需高帧率 |
| TF frame | `camera_link` | 与静态 TF 一致 |

### 发布话题

- `/camera/rgb/image_raw` — RGB 图像
- `/camera/depth/image_raw` — 深度图
- `/camera/rgb/camera_info` — 相机内参

### 验证方法

- `ros2 topic list | grep camera` 确认图像话题存在
- `rqt_image_view` 查看相机画面，确认视野覆盖 Pick 区域

---

## 第2步：随机 Spawn 物料块

### 新增文件

- `aubo_palletizing/aubo_palletizing/spawn_boxes_node.py`

### 修改文件

- `aubo_gazebo/worlds/palletizing.world` — 移除写死的 4 个 box model
- `aubo_palletizing/setup.py` — 添加 entry_point
- `aubo_palletizing/package.xml` — 添加依赖

### 核心逻辑

1. 在机械臂可达区域随机生成 4 个 box 位置
2. 通过 Gazebo `SpawnEntity` 服务动态生成 box（SDF 格式）
3. 每个 box 顶面贴 ArUco 标记（通过 Gazebo 材质脚本渲染纹理）
4. 发布 `world → camera_link` 静态 TF
5. 发布 `/palletizing/spawn_result` 通知码垛节点

### 随机位置约束

| 约束 | 值 | 说明 |
|------|-----|------|
| x 范围 | [0.25, 0.55] | Aubo i5 安全工作半径内 |
| y 范围 | [-0.30, -0.05] | Pick 区域（与 Place 区域 y>0 不冲突） |
| 最小间距 | 0.10m | box 中心间距，避免重叠 |
| box 命名 | box_0, box_1, box_2, box_3 | 与 ArUco ID 对应 |

### ArUco 标记在 Gazebo 中的实现

**方案**：生成 ArUco 标记图片 → 转为 Gazebo 材质脚本 → 应用到 box 顶面

**步骤**：

1. 用 OpenCV `cv2.aruco.generateImageMarker()` 生成 4 个 ArUco 标记 PNG 图片
2. 将图片放到 `aubo_gazebo/media/materials/textures/` 目录
3. 编写 Gazebo 材质脚本 `aubo_gazebo/media/materials/scripts/aruco.material`
4. 在 SDF 中通过 `<material><script>` 引用对应材质

**ArUco 参数**：

| 参数 | 值 |
|------|-----|
| 字典 | `DICT_4X4_50`（4×4 位，50 个标记） |
| 标记 ID | 0, 1, 2, 3（对应 box_0 ~ box_3） |
| 标记尺寸 | 0.04m × 0.04m（box 顶面 0.06m 内） |
| 标记位置 | box 顶面上方 0.5mm |

### 新增资源文件

| 文件 | 说明 |
|------|------|
| `aubo_gazebo/media/materials/textures/aruco_marker_0.png` | ArUco 标记 ID=0 |
| `aubo_gazebo/media/materials/textures/aruco_marker_1.png` | ArUco 标记 ID=1 |
| `aubo_gazebo/media/materials/textures/aruco_marker_2.png` | ArUco 标记 ID=2 |
| `aubo_gazebo/media/materials/textures/aruco_marker_3.png` | ArUco 标记 ID=3 |
| `aubo_gazebo/media/materials/scripts/aruco.material` | Gazebo 材质脚本 |

### 验证方法

- Gazebo 中应看到随机位置的 4 个 box，顶面有 ArUco 标记
- `ros2 topic echo /palletizing/spawn_result --once` 确认 spawn 结果

---

## 第3步：视觉检测节点

### 新增文件

- `aubo_palletizing/aubo_palletizing/vision_node.py`

### 修改文件

- `aubo_palletizing/setup.py` — 添加 entry_point
- `aubo_palletizing/package.xml` — 添加 `cv_bridge`、`python3-opencv`、`transforms3d` 依赖

### 核心逻辑

1. 订阅 `/camera/rgb/image_raw` + `/camera/depth/image_raw` + `/camera/rgb/camera_info`
2. ArUco 检测：`cv2.aruco.ArucoDetector.detectMarkers()` → 获取 marker ID 和像素角点
3. 3D 位姿估计：`cv2.aruco.estimatePoseSingleMarkers()` → 获取相机坐标系下的 rvec/tvec
4. 坐标变换：相机坐标系 → world 坐标系（通过 TF2 矩阵运算）
5. 发布检测结果到 `/palletizing/detected_blocks`（`PoseArray`）

### 消息格式

使用 `geometry_msgs/PoseArray`，通过 `header.frame_id` 编码 box 名称（逗号分隔）：

- `header.frame_id = "box_0,box_1,box_2,box_3"`
- `poses[0]` 对应 box_0，`poses[1]` 对应 box_1，以此类推
- `header.frame_id` 中的顺序与 `poses` 数组顺序一致

### 检测参数

| 参数 | 值 | 说明 |
|------|-----|------|
| ArUco 字典 | `DICT_4X4_50` | 与标记生成一致 |
| 标记物理尺寸 | 0.04m | `estimatePoseSingleMarkers` 需要 |
| 检测频率 | 5 Hz (0.2s) | 码垛场景无需高频 |
| box 中心 z | BOX_HALF = 0.03 | box 在地面上，中心 z 固定 |

### 坐标变换流程

```
ArUco 检测 → 像素角点 → estimatePoseSingleMarkers → 相机系 (x,y,z)
                                                            │
                                                            ▼
                                              TF2: camera_link → world
                                                            │
                                                            ▼
                                                   世界坐标系 (x,y,z)
```

**关键**：使用 TF2 矩阵运算（4×4 齐次变换矩阵），不要手动计算坐标映射，避免俯视相机旋转矩阵的符号错误。

### 验证方法

- `ros2 topic echo /palletizing/detected_blocks --once` 查看检测结果
- 对比 Gazebo 中 box 实际位置（通过 `/get_entity_state` 服务）

---

## 第4步：改造 palletizing_task_node.py

### 修改文件

- `aubo_palletizing/aubo_palletizing/palletizing_task_node.py`
- `aubo_palletizing/aubo_palletizing/pallet_positions.py`

### 改动点清单

| # | 改动位置 | 改动内容 |
|---|---------|---------|
| 1 | `__init__()` | 添加 `use_vision` 参数，创建视觉话题订阅 |
| 2 | `_auto_start()` | 视觉模式下等待检测结果，非视觉模式直接启动 |
| 3 | 新增 `_vision_callback()` | 接收 `/palletizing/detected_blocks`，更新 `self._detected_poses` |
| 4 | 新增 `_check_vision()` | 30 秒超时等待视觉结果，超时 fallback 到预定义位姿 |
| 5 | 新增 `_start_palletizing()` | 从 `_auto_start` 中提取，统一启动入口 |
| 6 | 新增 `_get_block_pose()` | 获取 block 位姿（优先视觉，fallback 预定义） |
| 7 | `execute_state()` | `block_pose` 从 `self._get_block_pose()` 获取 |
| 8 | `_restore_all_temp_blocks()` | 未拾取 box 恢复时使用 `self._get_block_pose()` |
| 9 | `_fallback_to_ompl()` | LIFT/PRE_GRASP fallback 使用 `self._get_block_pose()` |

### 向后兼容设计

- 新增 `use_vision` 参数（默认 `False`）
- `use_vision:=False` 时行为与现有系统完全一致
- `use_vision:=True` 时从视觉获取位姿，超时 30 秒后自动 fallback 到预定义位姿
- `BLOCK_INITIAL_POSES` 保留作为 fallback，不删除

### pallet_positions.py 改动

- `BLOCK_NAMES` 从 `['box_1', 'box_2', 'box_3', 'box_4']` 改为 `['box_0', 'box_1', 'box_2', 'box_3']`
  - 与 ArUco marker ID 对应（ID=0→box_0）
- `PLACE_POSITIONS` 的 key 同步更新

### 验证方法

- 非视觉模式（回归测试）：`ros2 launch aubo_palletizing palletizing.launch.py`
- 视觉模式：`ros2 launch aubo_palletizing vision_palletizing.launch.py`

---

## 第5步：相机标定与坐标变换（静态 TF）

### 实现位置

- 在 `spawn_boxes_node.py` 中发布 `world → camera_link` 静态 TF

### TF 参数

| 参数 | 值 | 说明 |
|------|-----|------|
| parent frame | `world` | 世界坐标系 |
| child frame | `camera_link` | 相机坐标系 |
| translation | (0.40, -0.15, 1.5) | 相机在世界坐标系中的位置 |
| rotation | (x=1, y=0, z=0, w=0) | 绕 x 轴旋转 180°（z 轴从朝上变为朝下） |

### 坐标系关系

```
世界坐标系:  x(前)  y(左)  z(上)
相机坐标系:  x(右)  y(下)  z(前)  ← 朝下看时

相机朝下安装 (pitch=180°)：
  相机 z 轴 → 世界 -z 方向（朝下）
  相机 x 轴 → 世界 x 方向（前方）
  相机 y 轴 → 世界 -y 方向
```

### 为什么需要手动发布 TF

- Gazebo 的 `libgazebo_ros_camera.so` 会发布 `camera_link` 的 TF
- 但该 TF 的 parent frame 可能是 model 内部 link，与 `world` 不直接连接
- 显式发布 `world → camera_link` 确保 TF 树完整
- 如果 Gazebo 也发布了同名 TF，会产生冲突，需要在 world 中禁用 Gazebo 的 TF 发布

### 验证方法

- `ros2 run tf2_ros tf2_echo world camera_link` 检查 TF
- `ros2 run tf2_tools view_frames` 检查 TF 树完整性

---

## 第6步：新增 Launch 文件整合

### 新增文件

- `aubo_palletizing/launch/vision_palletizing.launch.py`

### 启动顺序与延迟

| 顺序 | 节点 | 延迟 | 说明 |
|------|------|------|------|
| 1 | Gazebo（含相机，不含 box） | 0s | 加载仿真世界 |
| 2 | MoveIt2 | 15s | 等待 Gazebo 加载完成 |
| 3 | spawn_boxes_node | 25s | 等待 Gazebo 完全就绪后 spawn box |
| 4 | suction_controller_node | 25s | 与 spawn 同时启动 |
| 5 | vision_node | 30s | 等待 box spawn 完成 + 相机图像稳定 |
| 6 | palletizing_task_node | 35s | 等待视觉检测就绪 |

### 启动参数

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `robot_type` | `aubo_i5` | 机械臂型号 |
| `num_boxes` | `4` | 物料块数量 |

### 启动指令

```bash
# 一条命令启动全部
cd ~/aubo_ros2_ws && source /opt/ros/humble/setup.bash && source install/setup.bash && \
ros2 launch aubo_palletizing vision_palletizing.launch.py
```

### 原有启动方式保留

```bash
# 原有4步启动（非视觉模式）仍然可用
# 终端2: Gazebo
ros2 launch aubo_gazebo palletizing.launch.py
# 终端3: MoveIt2
ros2 launch aubo_moveit_config aubo_moveit.launch.py use_sim_time:=true
# 终端4: 码垛任务
ros2 launch aubo_palletizing palletizing.launch.py
```

---

## 文件改动总览

| 文件 | 操作 | 说明 |
|------|------|------|
| `aubo_gazebo/worlds/palletizing.world` | 修改 | 添加相机模型，移除写死的 box |
| `aubo_gazebo/media/materials/textures/aruco_marker_*.png` | 新增 | ArUco 标记图片（4 张） |
| `aubo_gazebo/media/materials/scripts/aruco.material` | 新增 | Gazebo 材质脚本 |
| `aubo_palletizing/aubo_palletizing/spawn_boxes_node.py` | 新增 | 随机 spawn box + 发布 TF |
| `aubo_palletizing/aubo_palletizing/vision_node.py` | 新增 | ArUco 检测 + 3D 定位 |
| `aubo_palletizing/aubo_palletizing/palletizing_task_node.py` | 修改 | 支持视觉位姿输入 |
| `aubo_palletizing/aubo_palletizing/pallet_positions.py` | 修改 | BLOCK_NAMES 改为 box_0~3 |
| `aubo_palletizing/launch/vision_palletizing.launch.py` | 新增 | 视觉码垛启动文件 |
| `aubo_palletizing/setup.py` | 修改 | 添加 entry_points + data_files |
| `aubo_palletizing/package.xml` | 修改 | 添加 cv_bridge 等依赖 |

---

## 实施顺序与验证节点

| 阶段 | 任务 | 验证方法 |
|------|------|---------|
| 1a | 添加相机到 world | `ros2 topic list \| grep camera` 看到图像话题 |
| 1b | rqt_image_view 查看相机画面 | 画面中有桌面和 box |
| 2a | 移除 world 中写死的 box | Gazebo 中无 box |
| 2b | 实现 spawn_boxes_node | Gazebo 中随机出现 4 个 box |
| 2c | 生成 ArUco 标记图片 | 图片可被 OpenCV 检测 |
| 2d | ArUco 纹理应用到 box | Gazebo 中 box 顶面显示 ArUco 标记 |
| 3a | 实现 vision_node 基本框架 | 节点启动无报错 |
| 3b | ArUco 检测验证 | 日志输出检测到的 marker ID |
| 3c | 3D 位姿估计验证 | 日志输出世界坐标，与 Gazebo 中 box 位置对比 |
| 4a | 改造 palletizing_task_node | `use_vision:=False` 时行为不变 |
| 4b | 视觉模式验证 | `use_vision:=True` 时从视觉获取位姿 |
| 5 | TF 验证 | `ros2 run tf2_ros tf2_echo world camera_link` |
| 6 | 整合 launch | 一条命令启动全部，完成码垛 |

---

## 风险与应对

| 风险 | 影响 | 应对措施 |
|------|------|---------|
| Gazebo 相机插件不发布深度图 | 无法获取 z 坐标 | 改用 ArUco `estimatePoseSingleMarkers` 的 tvec 获取 z |
| ArUco 纹理在 Gazebo 中渲染模糊 | 检测失败 | 增大标记尺寸到 0.05m，或降低相机高度到 1.0m |
| Gazebo 与手动 TF 冲突 | TF 树异常 | 在 world 中禁用 Gazebo 的 TF 发布，或使用 `frame_name` 匹配 |
| 随机位置导致 box 重叠 | Spawn 失败 | 增大最小间距约束，或使用网格化随机 |
| 视觉检测延迟 > 30s | 码垛任务 fallback 到预定义位姿 | 增大超时时间，或优化检测频率 |
| box 命名从 box_1~4 改为 box_0~3 | 现有代码兼容性 | 保留 `BLOCK_INITIAL_POSES` 的旧 key 作为 fallback |
