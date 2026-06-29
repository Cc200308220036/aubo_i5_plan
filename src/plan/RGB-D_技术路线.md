# RGB-D 纯视觉码垛 — 技术路线

---

## 一、概述

本文档详细记录 Aubo i5 纯视觉码垛系统的 RGB-D 视觉方案技术实现。系统基于 ROS2 Humble + Gazebo 11 仿真环境，使用单个 RGB-D 相机（pick_rgbd_camera）实现物料块的自动定位，配合 MoveIt2 运动规划和 IFRA LinkAttacher 吸盘绑定，完成 4 个 6cm 立方体物料块的 2×2 码垛任务。

**核心思路**：仅基于深度图的几何特征（不使用颜色分割、不使用 ArUco 标记），通过深度图反投影→坐标变换→高度分割→连通域分析，实现物料块中心 x/y 坐标的检测。视觉只负责定位 Pick 区域物料块，放置位置由代码直接指定。

**实测精度**：视觉定位 avg_err ≈ 2~3mm（与 spawn 精确坐标对比），满足吸盘抓取需求。

**全流程状态**：✅ 已通过完整码垛测试，4 个物料块可从 Pick 区域正确抓取并码放到 Place 区域。

---

## 二、系统数据流

```
┌──────────────────────────────────────────────────────────────┐
│                    Gazebo 仿真环境                             │
│  ┌──────────────────┐                                         │
│  │ pick_rgbd_camera │  位置: (0.58, -0.15, 1.14), pitch=π/2  │
│  │ (RGB-D 深度相机)  │  垂直朝下看 Pick 区域                    │
│  └────────┬─────────┘                                         │
│           │ 发布话题:                                          │
│           │ /pick_camera/depth/image_raw (32FC1, BEST_EFFORT) │
│           │ /pick_camera/rgb/camera_info (RELIABLE)           │
│           │ /pick_camera/rgb/image_raw (bgr8, BEST_EFFORT)   │
└───────────┼──────────────────────────────────────────────────┘
            │
            ▼
┌──────────────────────────────────────────────────────────────┐
│              aubo_rgbd_vision (vision_node.py)                │
│                                                               │
│  1. 深度图反投影 → 相机坐标点云                                 │
│  2. TF 变换 → world 坐标系                                    │
│  3. 机械臂过滤 + ROI 裁剪                                     │
│  4. 高度阈值分割 → 去除地面                                    │
│  5. 投影为俯视 heightmap                                      │
│  6. 形态学去噪 + 连通域分析                                    │
│  7. 贪心最近邻匹配 → box 名称关联                              │
│  8. 发布 /palletizing/detected_blocks (PoseArray)             │
└───────────┬──────────────────────────────────────────────────┘
            │
            ▼
┌──────────────────────────────────────────────────────────────┐
│         palletizing_task_node (palletizing_task_node.py)      │
│                                                               │
│  1. 首次收到有效视觉数据时做快照（运动中不再更新）                │
│  2. 快照 x/y + 预定义 z → 抓取位姿                            │
│  3. 11 步状态机 → MoveIt2 规划执行                             │
│  4. 吸盘 attach/detach → 码垛完成                              │
└──────────────────────────────────────────────────────────────┘
```

---

## 三、RGB-D 相机配置

### 3.1 Gazebo SDF 模型

相机在 `palletizing.world` 中定义，关键参数：

```xml
<model name="pick_rgbd_camera">
  <static>true</static>
  <!-- 位置：Pick区域上方1.14m，pitch=π/2(1.57080)垂直朝下看 -->
  <pose>0.58 -0.15 1.14 0.00000 1.57080 0.00000</pose>
  <link name="pick_rgbd_camera_link">
    <sensor name="pick_camera_sensor" type="depth">
      <always_on>true</always_on>
      <update_rate>10</update_rate>
      <camera>
        <horizontal_fov>1.047</horizontal_fov>  <!-- 60° FOV -->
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

### 3.2 相机安装参数

| 参数 | 值 | 说明 |
|------|-----|------|
| 位置 (x, y, z) | (0.58, -0.15, 1.14) | Pick 区域上方 1.14m |
| 朝向 (roll, pitch, yaw) | (0, π/2, 0) | 垂直朝下 |
| 分辨率 | 640×480 | |
| FOV | 60° (1.047 rad) | |
| 帧率 | 10 Hz | |
| 深度范围 | 0.1~2.0m | |
| Gazebo 插件 | `libgazebo_ros_camera.so` | ROS2 Humble 不含 openni_kinect |

### 3.3 Gazebo 插件说明

**为什么使用 `libgazebo_ros_camera.so`**：ROS2 Humble 不包含 `libgazebo_ros_openni_kinect.so`，必须使用 `libgazebo_ros_camera.so` + `<sensor type="depth">` + `<depth_camera/>` 标签。

**两种插件的本质区别**：

| 特性 | `libgazebo_ros_camera.so` | `libgazebo_ros_openni_kinect.so` |
|------|--------------------------|--------------------------------|
| 深度渲染方式 | GPU 深度缓冲区（OpenGL depth buffer） | 射线碰撞检测（ray-based collision） |
| 检测 ground_plane | ❌ 不检测（无 visual mesh） | ✅ 检测（有 collision body） |
| 深度数据格式 | 32FC1（单位 m） | 16UC1（单位 mm）或 32FC1 |
| ROS2 支持 | ✅ | ❌（仅 ROS1） |

**ground_plane 不被检测的原因**：`libgazebo_ros_camera.so` 基于 GPU 深度缓冲区渲染，需要模型有 visual mesh。Gazebo 的 `ground_plane` 只有无限平面碰撞体（物理引擎用），无有限 visual mesh，深度射线直接穿过。

**为什么当前方案可行**：物料块（box model）有 visual mesh，可被深度渲染检测。通过高度阈值分割（z > 0.015m）去除地面噪声，仅依赖物料块本身的深度信息。

### 3.4 发布话题与 QoS

| 话题 | 类型 | QoS | 说明 |
|------|------|-----|------|
| `/pick_camera/rgb/image_raw` | `Image(bgr8)` | BEST_EFFORT | RGB 图像 |
| `/pick_camera/depth/image_raw` | `Image(32FC1)` | BEST_EFFORT | 深度图（单位 m） |
| `/pick_camera/rgb/camera_info` | `CameraInfo` | RELIABLE | 相机内参 |
| `/pick_camera/depth/points` | `PointCloud2` | BEST_EFFORT | 点云（未使用） |

**QoS 兼容性问题**：Gazebo 相机插件发布图像话题使用 BEST_EFFORT，camera_info 使用 RELIABLE。vision_node 必须使用匹配的 QoS 订阅，否则收不到数据。

---

## 四、坐标系与 TF 变换

### 4.1 TF 变换链

```
world
└── pick_rgbd_camera_link          ← 静态 TF
    位置: (0.58, -0.15, 1.14)
    旋转: q=(0, 0.7071, 0, 0.7071)  ← RPY(0, π/2, 0)，pitch=90°垂直朝下
    │
    └── pick_rgbd_camera_optical_frame  ← 静态 TF
        位置: (0, 0, 0)
        旋转: q=(-0.5, 0.5, -0.5, 0.5)  ← link→optical 标准旋转
```

### 4.2 坐标系说明

**pick_rgbd_camera_link**：相机物理安装坐标系。
- SDF 中 `<pose>0.58 -0.15 1.14 0 1.57080 0</pose>` 定义
- pitch=π/2 表示绕 Y 轴旋转 90°，从水平朝前变为垂直朝下
- 四元数 (0, 0.7071, 0, 0.7071) 对应 RPY(0, π/2, 0)

**pick_rgbd_camera_optical_frame**：光学坐标系（ROS 相机标准）。
- x 轴朝右，y 轴朝下，z 轴朝前（朝下看时 z 指向地面）
- 深度图数据在此坐标系下
- 从 link 到 optical 的旋转：q=(-0.5, 0.5, -0.5, 0.5)
  - link 坐标系：x=前(朝下), y=左, z=上
  - optical 坐标系：x=右, y=下, z=前(朝下)
  - 旋转矩阵将 link 坐标系旋转到 optical 坐标系

### 4.3 静态 TF 发布

vision_node 启动时通过 `StaticTransformBroadcaster` 自动发布两个 TF：

```python
# world → pick_rgbd_camera_link
t1 = TransformStamped()
t1.header.frame_id = 'world'
t1.child_frame_id = 'pick_rgbd_camera_link'
t1.transform.translation.x = 0.58
t1.transform.translation.y = -0.15
t1.transform.translation.z = 1.14
t1.transform.rotation.x = 0.0000
t1.transform.rotation.y = 0.7071
t1.transform.rotation.z = 0.0000
t1.transform.rotation.w = 0.7071

# pick_rgbd_camera_link → pick_rgbd_camera_optical_frame
t2 = TransformStamped()
t2.header.frame_id = 'pick_rgbd_camera_link'
t2.child_frame_id = 'pick_rgbd_camera_optical_frame'
t2.transform.rotation.x = -0.5
t2.transform.rotation.y = 0.5
t2.transform.rotation.z = -0.5
t2.transform.rotation.w = 0.5
```

也可通过 launch 文件发布（`vision_palletizing.launch.py` 中配置），两者二选一。

---

## 五、深度图处理流程

### 5.1 订阅策略

**不使用 message_filters 同步**，改为单独订阅深度图、相机信息和 RGB 图像。

原因：Gazebo 相机插件发布图像话题 QoS 为 BEST_EFFORT，与 `ApproximateTimeSynchronizer` 存在兼容性问题，导致数据无法同步。

方案：在深度图回调中处理，使用最新缓存的 CameraInfo 和 RGB 图像。

```python
# 单独订阅
self._depth_sub = self.create_subscription(
    Image, '/pick_camera/depth/image_raw',
    self._depth_callback, qos_profile=qos_best_effort)
self._info_sub = self.create_subscription(
    CameraInfo, '/pick_camera/rgb/camera_info',
    self._info_callback, qos_profile=qos_reliable)
# 同时用 BEST_EFFORT 订阅 camera_info，确保能收到
self._info_be_sub = self.create_subscription(
    CameraInfo, '/pick_camera/rgb/camera_info',
    self._info_callback, qos_profile=qos_best_effort)
self._rgb_sub = self.create_subscription(
    Image, '/pick_camera/rgb/image_raw',
    self._rgb_callback, qos_profile=qos_best_effort)
```

### 5.2 处理流程详解

```
深度图回调 (_depth_callback)
  │
  ├─ Step 1: 深度图格式转换
  │     16UC1 → float32 / 1000.0（单位 mm → m）
  │     32FC1 → float32（直接使用，单位已是 m）
  │     检查有效深度像素数（> 0.01m），< 10 则跳过
  │
  ├─ Step 2: 获取 TF 变换
  │     lookup_transform('world', 'pick_rgbd_camera_optical_frame')
  │     提取旋转矩阵 R 和平移向量 t → 4×4 齐次变换矩阵 T_cam_to_world
  │
  ├─ Step 3: 深度图反投影 → 相机坐标点云
  │     对每个有效深度像素 (u, v)：
  │       z_cam = depth[v, u]
  │       x_cam = (u - cx) * z_cam / fx
  │       y_cam = (v - cy) * z_cam / fy
  │     其中 fx, fy, cx, cy 来自 CameraInfo 内参矩阵 K
  │
  ├─ Step 4: TF 变换 → world 坐标系
  │     pts_world = T_cam_to_world @ [x_cam, y_cam, z_cam, 1]^T
  │     得到每个点的 (wx, wy, wz) 世界坐标
  │
  ├─ Step 5: 机械臂过滤
  │     只保留 wz < 0.15m 的点
  │     机械臂和支架在 z > 0.15m，物料块在 z < 0.08m
  │
  ├─ Step 6: ROI 裁剪（world 坐标系）
  │     x: [0.20, 0.60]  覆盖 spawn 范围 [0.25, 0.55]，留余量
  │     y: [-0.35, 0.00]  覆盖 spawn 范围 [-0.30, -0.05]，留余量
  │     z: [-0.01, 0.12]
  │
  ├─ Step 7: 高度阈值分割
  │     保留 0.015 < wz < 0.080 的点
  │     地面 z ≈ 0，物料块 z ≈ 0.03~0.06
  │     去除地面点，只保留物料块点云
  │
  ├─ Step 8: 投影为俯视 heightmap
  │     分辨率 2mm，尺寸 = (ROI_Y_MAX-ROI_Y_MIN)/RES × (ROI_X_MAX-ROI_X_MIN)/RES
  │     每个像素记录该 (x,y) 位置的最高 z 值
  │     使用 np.maximum.at 原子操作确保多像素映射正确
  │
  ├─ Step 9: 二值化 + 形态学去噪
  │     binary = (heightmap > HEIGHT_MIN)
  │     形态学 OPEN（去除孤立噪点）
  │     形态学 CLOSE（填充物料块内部空洞）
  │     核大小 3×3
  │
  ├─ Step 10: 连通域分析
  │     cv2.connectedComponentsWithStats(binary, connectivity=8)
  │     面积过滤：150 < area < 1800
  │     理论面积：0.06m / 0.002m = 30 像素/边 → ~900 像素
  │
  ├─ Step 11: 计算中心坐标
  │     centroids[i] → (cx_pix, cy_pix)
  │     x_world = ROI_X_MIN + cx_pix * HEIGHTMAP_RES
  │     y_world = ROI_Y_MIN + cy_pix * HEIGHTMAP_RES
  │
  ├─ Step 12: 贪心最近邻匹配
  │     将视觉检测位置与 BLOCK_NAMES 关联
  │     使用 /palletizing/spawn_positions 的精确坐标作为参考
  │     按 (距离, box_idx, spawn_name) 排序，贪心分配
  │
  └─ Step 13: 发布检测结果
        PoseArray → /palletizing/detected_blocks
        header.frame_id = "box_0,box_1,box_2,box_3"
        poses[i] = (x, y, 0.03, qx=0, qy=0, qz=0, qw=1)
```

### 5.3 关键参数

```python
# Pick ROI（world 坐标系，单位 m）
# 覆盖 spawn_boxes_node 的随机生成范围 X=[0.25,0.55] Y=[0.30,0.05]，留余量
ROI_X_MIN, ROI_X_MAX = 0.20, 0.60
ROI_Y_MIN, ROI_Y_MAX = -0.35, 0.00
ROI_Z_MIN, ROI_Z_MAX = -0.01, 0.12

# 物料块高度阈值（world z）
# box 中心 z=0.03m，顶面 z=0.06m
# 地面 z≈0，物料块 z≈0.03~0.06
HEIGHT_MIN = 0.015   # 略高于地面，避免地面噪声
HEIGHT_MAX = 0.080   # 略高于物料块顶面

# Heightmap 分辨率
HEIGHTMAP_RES = 0.002  # 2mm，平衡精度与计算量

# 连通域面积范围
# box 0.06×0.06m，分辨率 0.002m → 理论 ~30×30=900 像素
AREA_MIN = 150   # 下限，过滤小噪点
AREA_MAX = 1800  # 上限，过滤合并区域

# 预期检测 box 数量
EXPECTED_BOXES = 4

# box 中心 z 固定值
BOX_HALF = 0.03  # 物料块半高，放在地面上中心 z=0.03m
```

### 5.4 参数调优记录

| 参数 | 初始值 | 最终值 | 调优原因 |
|------|--------|--------|---------|
| ROI_X_MIN/MAX | 0.28/0.55 | 0.20/0.60 | 扩大 ROI 覆盖 spawn 区域，留余量 |
| ROI_Y_MIN/MAX | -0.28/-0.02 | -0.35/0.00 | 扩大 ROI 覆盖 spawn 区域，留余量 |
| HEIGHT_MIN | 0.035 | 0.015 | 降低阈值以检测到更多物料块点云 |
| AREA_MIN | 300 | 150 | 降低面积下限，避免漏检边缘物料块 |
| vision_timeout | 1.0s | 10.0s | 增加超时，避免视觉数据稍有延迟就 fallback |

---

## 六、贪心最近邻匹配算法

### 6.1 问题

视觉检测到的连通域按空间位置排序（先 y 从小到大，再 x 从小到大），但 BLOCK_NAMES（box_0~box_3）按 spawn 顺序编号，两者不一致。需要将视觉检测位置与正确的 box 名称关联。

### 6.2 算法

利用 `/palletizing/spawn_positions` 话题的精确坐标作为参考，使用贪心最近邻匹配：

```python
def _match_boxes_to_names(self, boxes):
    """用贪心最近邻匹配将视觉检测位置与 BLOCK_NAMES 关联"""
    if not boxes:
        return {}

    # 使用 spawn 位置做匹配（如果有）
    if self._spawn_poses:
        spawn_list = [(name, sx, sy)
                      for name, (sx, sy) in self._spawn_poses.items()]
    else:
        # 无 spawn 位置时，按空间排序后依次分配
        sorted_boxes = sorted(boxes, key=lambda b: (round(b['y'], 2), round(b['x'], 2)))
        return {name: sorted_boxes[i]
                for i, name in enumerate(BLOCK_NAMES)
                if i < len(sorted_boxes)}

    # 贪心最近邻匹配
    matched = {}
    used_spawn = set()
    used_box = set()

    # 构建所有 (距离, box_idx, spawn_name) 对
    pairs = []
    for bi, b in enumerate(boxes):
        for name, sx, sy in spawn_list:
            dist = math.hypot(b['x'] - sx, b['y'] - sy)
            pairs.append((dist, bi, name))

    # 按距离排序，贪心分配
    pairs.sort()
    for dist, bi, name in pairs:
        if bi in used_box or name in used_spawn:
            continue
        matched[name] = boxes[bi]
        used_box.add(bi)
        used_spawn.add(name)

    return matched
```

### 6.3 匹配策略

1. **有 spawn 位置时**：计算每个视觉检测位置与每个 spawn 位置的欧氏距离，按距离从小到大贪心分配，确保全局最优匹配
2. **无 spawn 位置时**：按空间位置排序后依次分配（box_0 对应最靠前靠左的块）

---

## 七、视觉数据快照策略

### 7.1 问题

机械臂运动时会遮挡相机视野，持续更新视觉数据会导致：
- 检测到的物料块位置偏移（部分被遮挡）
- 已抓取的物料块消失（离开视野）
- 新增误检测（机械臂末端被识别为物料块）

### 7.2 解决方案

palletizing_task_node 采用**快照策略**——只在首次收到有效视觉数据时做快照，运动过程中不再更新。

```python
def _vision_callback(self, msg):
    """接收视觉检测结果
    策略：只在首次收到有效数据时做快照，后续不再更新。
    """
    # 快照已采集，忽略后续更新
    if self._vision_snapshot is not None:
        return

    # 解析视觉数据
    detected = {}
    for name, pose in zip(box_names, msg.poses):
        detected[name] = [pose.position.x, pose.position.y, ...]

    # 检查数据有效性
    for name in BLOCK_NAMES[:self.num_boxes]:
        x, y = detected[name][0], detected[name][1]
        if abs(x) < 0.01 and abs(y) < 0.01:
            return  # 数据无效，等待下一帧

    # 快照：保存首次有效数据
    self._vision_snapshot = dict(detected)
    self._vision_received = True
```

### 7.3 数据有效性检查

- 所有 block 的 x/y 不能接近 0（未匹配的 block 位置会被设为 (0,0)）
- 检测数量必须与预期一致
- 快照中某 block 位置无效时，回退到 `BLOCK_INITIAL_POSES` 预定义坐标

### 7.4 抓取位姿生成

```python
def _get_block_pose(self, block_name):
    """获取 block 位姿（使用视觉快照 x/y，fallback 预定义）"""
    base_pose = list(BLOCK_INITIAL_POSES[block_name])

    if not self._use_vision or self._vision_snapshot is None:
        return base_pose

    detected = self._vision_snapshot[block_name]
    x, y = detected[0], detected[1]

    # 安全检查
    if abs(x) < 0.01 and abs(y) < 0.01:
        return base_pose

    # 使用视觉 x/y，保留预定义的 z 和 orientation
    vision_pose = list(base_pose)
    vision_pose[0] = x  # 视觉检测的 x
    vision_pose[1] = y  # 视觉检测的 y
    # z 和 orientation 保持预定义值
    return vision_pose
```

**关键设计**：视觉只替换 x/y，z 固定为 0.03m（BOX_HALF），orientation 固定为单位四元数。这确保了抓取高度和姿态的稳定性。

---

## 八、独立视觉测试

### 8.1 测试脚本

`test_vision.py`（`VisionTester` 节点）用于独立验证 RGB-D 相机的视觉定位精度。

### 8.2 测试流程

1. 订阅 `/palletizing/detected_blocks`（视觉检测结果）
2. 订阅 `/palletizing/spawn_positions`（spawn 精确坐标）
3. 采集 30 帧视觉数据，每帧输出检测数量和位置
4. 与 spawn 位置对比，计算误差
5. 30 帧后输出汇总报告

### 8.3 测试通过标准

- 稳定检测到 4 个物料块
- 每个块的位置误差 < 10mm

### 8.4 运行方式

```bash
# 终端1：Gazebo
ros2 launch aubo_gazebo palletizing.launch.py

# 终端2：MoveIt2
ros2 launch aubo_moveit_config aubo_moveit.launch.py use_sim_time:=true

# 终端3：spawn 物料块
ros2 run aubo_palletizing spawn_boxes_node

# 终端4：视觉测试
cd ~/aubo_ros2_ws && source /opt/ros/humble/setup.bash && source install/setup.bash && \
python3 src/aubo_palletizing/aubo_palletizing/test_vision.py
```

### 8.5 实测结果

avg_err ≈ 2~3mm，满足吸盘抓取需求。

---

## 九、调试话题

vision_node 发布以下调试话题，可用于实时监控视觉处理效果：

| 话题 | 类型 | 说明 |
|------|------|------|
| `/palletizing/debug/heightmap` | `Image` | 高程图彩色可视化（JET colormap） |
| `/palletizing/debug/block_mask` | `Image` | 二值化物料块掩码 |
| `/palletizing/debug/marked_image` | `Image` | RGB 图像 + 检测框 + 名称标注 |

**查看方式**：
```bash
# 查看调试图像
rqt_image_view
# 选择 /palletizing/debug/heightmap 等话题

# 查看视觉检测结果
ros2 topic echo /palletizing/detected_blocks --once

# 检查 TF
ros2 run tf2_ros tf2_echo world pick_rgbd_camera_optical_frame
```

---

## 十、完整启动流程

### 10.1 一键启动

```bash
cd ~/aubo_ros2_ws && source /opt/ros/humble/setup.bash && source install/setup.bash && \
ros2 launch aubo_palletizing vision_palletizing.launch.py
```

### 10.2 分步启动

```bash
# 终端1：Gazebo 仿真环境（含 pick_rgbd_camera）
cd ~/aubo_ros2_ws && source /opt/ros/humble/setup.bash && source install/setup.bash && \
ros2 launch aubo_gazebo palletizing.launch.py

# 终端2：MoveIt2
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

### 10.3 重点关注输出

| 终端 | 关键日志 | 说明 |
|------|---------|------|
| 终端4 | `Camera info: fx=... fy=...` | 相机内参已收到 |
| 终端4 | `Detected 4 blocks: box_0:(...)...` | 视觉检测成功 |
| 终端4 | `Vision vs Spawn: box_0: err=2.1mm ...` | 精度对比 |
| 终端5 | `Vision snapshot captured: ...` | 快照采集成功 |
| 终端5 | `box_0 pick source=vision, x/y=(...)...` | 使用视觉坐标抓取 |
| 终端5 | `All 4 boxes palletized!` | 码垛完成 |

---

## 十一、文件清单

| 文件 | 作用 |
|------|------|
| `aubo_palletizing/vision_node.py` | RGB-D 深度几何视觉定位节点 |
| `aubo_palletizing/test_vision.py` | 独立视觉测试脚本 |
| `aubo_palletizing/palletizing_task_node.py` | 码垛任务状态机（含视觉快照） |
| `aubo_palletizing/spawn_boxes_node.py` | 随机 spawn 物料块 + 发布精确坐标 |
| `aubo_palletizing/suction_controller_node.py` | 吸盘控制器（IFRA LinkAttacher） |
| `launch/vision_palletizing.launch.py` | 一键启动文件 |
| `aubo_gazebo/worlds/palletizing.world` | Gazebo 世界（含 pick_rgbd_camera 定义） |

---

## 十二、技术难点与解决方案

### 12.1 Gazebo 深度传感器不检测 ground_plane

**问题**：`libgazebo_ros_camera.so` 基于 GPU 深度缓冲区，`ground_plane` 无 visual mesh，深度射线穿过地面。

**解决方案**：不依赖地面深度数据。物料块有 visual mesh 可被检测，通过高度阈值分割（z > 0.015m）去除地面噪声，仅保留物料块点云。

### 12.2 message_filters 在 Gazebo QoS 下无法同步

**问题**：Gazebo 相机插件发布图像话题 QoS 为 BEST_EFFORT，与 `ApproximateTimeSynchronizer` 不兼容。

**解决方案**：改为单独订阅深度图、相机信息和 RGB 图像，在深度图回调中使用最新缓存的数据处理。

### 12.3 机械臂遮挡导致视觉数据错误

**问题**：机械臂运动时遮挡相机，持续更新视觉数据会导致检测位置偏移或误检测。

**解决方案**：视觉数据快照策略，只在首次收到有效数据时做快照，运动过程中不再更新。

### 12.4 视觉检测位置与 box 名称不匹配

**问题**：连通域按空间位置排序，与 BLOCK_NAMES 编号不一致。

**解决方案**：贪心最近邻匹配算法，利用 spawn 精确坐标作为参考，按距离贪心分配。

### 12.5 吸盘 attach 服务调用超时

**问题**：suction/attach 服务调用偶尔超时。

**解决方案**：
- 增加服务调用超时时间（5s → 15s）
- 调用前检查服务是否可用，不可用则等待 10s
- suction_controller_node 增强服务可用性检查和诊断日志

### 12.6 Gazebo SetEntityState 服务名不匹配

**问题**：不同 Gazebo 版本服务名不同（`/set_entity_state` vs `/gazebo/set_entity_state`）。

**解决方案**：在 palletizing_task_node 中尝试两种服务名，先尝试 `/set_entity_state`，不可用则切换到 `/gazebo/set_entity_state`。

---

## 十三、方案局限性

1. **依赖 spawn 位置做匹配**：贪心最近邻匹配需要 spawn 精确坐标作为参考，真实场景中无此信息，需改用纯几何匹配（如按空间位置排序）
2. **单层码垛**：当前仅支持一层 2×2 码垛，多层码垛需增加高度检测和层间避障
3. **固定 z 坐标**：抓取高度 z 固定为 0.03m，无法适应不同高度物料块
4. **无遮挡处理**：快照策略假设初始帧无遮挡，若物料块互相遮挡则无法检测
5. **Gazebo 专用**：深度图格式和 QoS 与 Gazebo 插件绑定，迁移到真实相机需调整
