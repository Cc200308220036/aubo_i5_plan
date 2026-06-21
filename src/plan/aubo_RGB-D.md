# Aubo i5 RGB-D 相机配置与使用指南

---

## 一、概述

本系统使用 Gazebo 仿真环境中的 RGB-D 深度相机（pick_rgbd_camera），配合 `libgazebo_ros_camera.so` 插件，实现 Pick 区域物料块的深度几何视觉定位。相机安装在 Pick 区域正上方，朝下拍摄，通过深度图反投影获取物料块的三维坐标。

---

## 二、Gazebo SDF 配置

### 2.1 相机模型定义

文件位置：`aubo_gazebo/worlds/palletizing.world`

```xml
<model name="pick_rgbd_camera">
  <static>true</static>
  <!-- 位置：Pick区域中心正上方1.10m，pitch=π朝下看 -->
  <pose>0.40 -0.15 1.10 0 3.14159 0</pose>
  <link name="pick_rgbd_camera_link">
    <inertial>
      <mass>0.1</mass>
      <inertia>
        <ixx>0.0001</ixx><ixy>0</ixy><ixz>0</ixz>
        <iyy>0.0001</iyy><iyz>0</iyz>
        <izz>0.0001</izz>
      </inertia>
    </inertial>
    <visual name="visual">
      <geometry><box><size>0.04 0.08 0.02</size></box></geometry>
      <material>
        <ambient>0.3 0.3 0.3 1</ambient>
        <diffuse>0.3 0.3 0.3 1</diffuse>
      </material>
    </visual>
    <collision name="collision">
      <geometry><box><size>0.04 0.08 0.02</size></box></geometry>
    </collision>
    <sensor name="pick_camera_sensor" type="depth">
      ...
    </sensor>
  </link>
</model>
```

### 2.2 关键配置参数说明

| 参数 | 值 | 说明 |
|------|-----|------|
| `<pose>` | `0.40 -0.15 1.10 0 3.14159 0` | x=0.40m, y=-0.15m, z=1.10m, roll=0, pitch=π, yaw=0 |
| `<static>` | `true` | 相机固定不动，不参与物理仿真 |
| `<sensor type>` | `depth` | 深度传感器，同时输出 RGB 和深度图 |
| `<update_rate>` | `10` | 10Hz 发布频率 |
| `<horizontal_fov>` | `1.047` | 水平视场角 60°（≈1.047 rad） |
| `<image><format>` | `B8G8R8` | RGB 图像格式（注意不是 R8G8B8） |
| `<clip><near>` | `0.1` | 近裁剪面 0.1m |
| `<clip><far>` | `2.0` | 远裁剪面 2.0m |
| `<min_depth>` | `0.1` | 最小有效深度 0.1m |
| `<max_depth>` | `2.0` | 最大有效深度 2.0m |

### 2.3 传感器插件配置

```xml
<sensor name="pick_camera_sensor" type="depth">
  <always_on>true</always_on>
  <update_rate>10</update_rate>
  <visualize>false</visualize>
  <camera>
    <horizontal_fov>1.047</horizontal_fov>
    <image>
      <width>640</width>
      <height>480</height>
      <format>B8G8R8</format>
    </image>
    <depth_camera>
    </depth_camera>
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
```

### 2.4 配置要点

1. **插件选择**：必须使用 `libgazebo_ros_camera.so`，ROS2 Humble 不包含 `libgazebo_ros_openni_kinect.so`
2. **`<depth_camera/>` 标签**：必须添加此空标签，否则不会生成深度图
3. **图像格式**：`B8G8R8`（OpenCV 的 bgr8），不是 `R8G8B8`
4. **话题重映射**：默认话题名为 `{camera_name}/{topic}`，通过 `<remapping>` 重映射为标准 RGB-D 话题结构
5. **`frame_name`**：设为 `pick_rgbd_camera_optical_frame`，深度图消息的 header.frame_id 将使用此值
6. **`<static>true`**：相机模型设为静态，不参与物理仿真

---

## 三、URDF 中的相机配置

### 3.1 当前方案：SDF 直接定义

当前系统中，pick_rgbd_camera **不在 URDF 中定义**，而是在 Gazebo world 文件（SDF 格式）中直接定义。原因：

- 相机是场景中的独立静态物体，不属于机器人本体
- SDF 的 `<sensor type="depth">` 配置比 URDF 更灵活
- 避免修改机器人 URDF 增加复杂度

### 3.2 如果需要在 URDF 中配置

如果需要将相机集成到机器人 URDF 中（例如安装在末端执行器上），配置方式如下：

```xml
<!-- URDF 中定义相机 link 和 joint -->
<link name="pick_rgbd_camera_link">
  <visual>
    <geometry><box size="0.04 0.08 0.02"/></geometry>
    <material name="gray"><color rgba="0.3 0.3 0.3 1"/></material>
  </visual>
  <collision>
    <geometry><box size="0.04 0.08 0.02"/></geometry>
  </collision>
  <inertial>
    <mass value="0.1"/>
    <inertia ixx="0.0001" ixy="0" ixz="0" iyy="0.0001" iyz="0" izz="0.0001"/>
  </inertial>
</link>

<joint name="pick_rgbd_camera_joint" type="fixed">
  <parent link="world"/>
  <child link="pick_rgbd_camera_link"/>
  <origin xyz="0.40 -0.15 1.10" rpy="0 3.14159 0"/>
</joint>

<!-- Gazebo 传感器插件（在 URDF 的 <gazebo> 标签中） -->
<gazebo reference="pick_rgbd_camera_link">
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
</gazebo>
```

### 3.3 SDF vs URDF 对比

| 特性 | SDF（当前方案） | URDF |
|------|----------------|------|
| 传感器配置 | 原生支持，功能完整 | 通过 `<gazebo>` 扩展标签 |
| 独立静态物体 | 直接定义 | 需要固定 joint 到 world |
| TF 发布 | 需要手动发布静态 TF | robot_state_publisher 自动发布 |
| 维护性 | world 文件集中管理 | 分散在 URDF + launch 中 |
| 适用场景 | 场景中的独立相机 | 机器人本体上的相机 |

---

## 四、坐标系与 TF 变换

### 4.1 坐标系定义

```
world (z 朝上)
  └── pick_rgbd_camera_link (相机物理坐标系)
        └── pick_rgbd_camera_optical_frame (光学坐标系，深度数据参考系)
```

### 4.2 world → pick_rgbd_camera_link

| 参数 | 值 | 说明 |
|------|-----|------|
| 平移 | (0.40, -0.15, 1.10) | 相机在世界坐标系中的位置 |
| 旋转 | 四元数 (0, 1, 0, 0) | 对应 Ry(π)，即 pitch=180°（朝下看） |

**pitch=π 的含义**：相机绕 Y 轴旋转 180°，使相机 Z 轴从默认朝前变为朝后（即朝下），实现俯视拍摄。

### 4.3 pick_rgbd_camera_link → pick_rgbd_camera_optical_frame

| 参数 | 值 | 说明 |
|------|-----|------|
| 平移 | (0, 0, 0) | 无偏移 |
| 旋转 | 四元数 (0, 0, 0, 1) | **单位四元数**（无额外旋转） |

**为什么使用单位四元数**：

标准光学坐标系定义为 x 右、y 下、z 前。对于 pitch=π 的相机：
- camera_link 经过 Ry(π) 后，Z 轴指向世界 -Z 方向（朝下）
- `libgazebo_ros_camera.so` 发布的深度数据已在光学坐标系中，其中 z 前 = 朝下
- 两者方向一致，无需额外旋转

> **注意**：这与标准 REP-103 的光学坐标系转换不同。标准转换 RPY=(-π/2, 0, -π/2) 对应四元数 (0.5, -0.5, 0.5, -0.5)，但 pitch=π 时 gazebo_ros_camera 的深度数据已经包含了旋转，因此使用单位四元数。

### 4.4 TF 发布方式

TF 通过两种方式发布（任选其一即可）：

**方式一：vision_node 自动发布**（推荐）
```python
# vision_node.py 的 _publish_camera_tf() 方法
# 启动时自动发布，无需额外操作
```

**方式二：launch 文件中的 static_transform_publisher**
```python
# vision_palletizing.launch.py
pick_camera_tf = Node(
    package='tf2_ros',
    executable='static_transform_publisher',
    arguments=['0.40', '-0.15', '1.10', '0.0', '1.0', '0.0', '0.0',
               'world', 'pick_rgbd_camera_link'],
)
pick_camera_optical_tf = Node(
    package='tf2_ros',
    executable='static_transform_publisher',
    arguments=['0', '0', '0', '0', '0', '0', '1',
               'pick_rgbd_camera_link', 'pick_rgbd_camera_optical_frame'],
)
```

**方式三：手动命令行**
```bash
ros2 run tf2_ros static_transform_publisher \
  0.40 -0.15 1.10 0 1 0 0 world pick_rgbd_camera_link

ros2 run tf2_ros static_transform_publisher \
  0 0 0 0 0 0 1 pick_rgbd_camera_link pick_rgbd_camera_optical_frame
```

### 4.5 验证 TF

```bash
# 检查 TF 是否存在
ros2 run tf2_ros tf2_echo world pick_rgbd_camera_optical_frame

# 期望输出：
# Translation: [0.400, -0.150, 1.100]
# Rotation: in Quaternion [0.000, 1.000, 0.000, 0.000]  (world→link)
#          或 [0.000, 0.000, 0.000, 1.000]  (link→optical)
```

---

## 五、话题与 QoS 配置

### 5.1 发布的话题

| 话题 | 类型 | 编码 | QoS | 频率 |
|------|------|------|-----|------|
| `/pick_camera/rgb/image_raw` | `sensor_msgs/Image` | bgr8 | BEST_EFFORT | ~10Hz |
| `/pick_camera/depth/image_raw` | `sensor_msgs/Image` | 32FC1 | BEST_EFFORT | ~10Hz |
| `/pick_camera/rgb/camera_info` | `sensor_msgs/CameraInfo` | - | RELIABLE | ~10Hz |
| `/pick_camera/depth/camera_info` | `sensor_msgs/CameraInfo` | - | RELIABLE | ~10Hz |
| `/pick_camera/depth/points` | `sensor_msgs/PointCloud2` | - | BEST_EFFORT | ~10Hz |

### 5.2 QoS 匹配规则

ROS2 中发布者和订阅者的 QoS 忹须兼容才能通信：

| 发布者 QoS | 订阅者 QoS | 兼容性 |
|-----------|-----------|--------|
| RELIABLE | RELIABLE | 兼容 |
| RELIABLE | BEST_EFFORT | 兼容 |
| BEST_EFFORT | BEST_EFFORT | 兼容 |
| **BEST_EFFORT** | **RELIABLE** | **不兼容** |

**关键**：Gazebo 相机插件用 BEST_EFFORT 发布图像，如果订阅者用 RELIABLE 则收不到数据。camera_info 用 RELIABLE 发布，订阅者也必须用 RELIABLE。

### 5.3 vision_node 的 QoS 配置

```python
# 图像订阅：BEST_EFFORT
qos_image = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
    depth=1)

# camera_info 订阅：RELIABLE
qos_info = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    history=HistoryPolicy.KEEP_LAST,
    depth=1)
```

### 5.4 图像中继（解决 rqt/rviz2 看不到画面）

rqt_image_view 和 rviz2 默认用 RELIABLE QoS 订阅图像，与 Gazebo 的 BEST_EFFORT 不兼容。vision_node 提供了中继话题：

| 原始话题 | 中继话题 | QoS |
|---------|---------|-----|
| `/pick_camera/rgb/image_raw` | `/pick_camera/rgb/image_relay` | RELIABLE |
| `/pick_camera/depth/image_raw` | `/pick_camera/depth/image_relay` | RELIABLE |

在 rqt_image_view 中选择 `*_relay` 话题即可查看画面。

---

## 六、深度渲染原理

### 6.1 libgazebo_ros_camera.so 的深度渲染机制

`libgazebo_ros_camera.so` 使用 **GPU 深度缓冲区**（OpenGL Depth Buffer）渲染深度图：

1. Gazebo 渲染引擎对场景进行一次 GPU 渲染
2. GPU 为每个像素计算最近物体的深度值（z-buffer）
3. 插件读取深度缓冲区，将深度值转换为米制单位
4. 发布为 `sensor_msgs/Image`（32FC1 编码）

**关键特性**：
- 只有具有 **visual 几何体** 的模型才会被渲染到深度缓冲区
- 纯碰撞体（collision-only）模型**不会**出现在深度图中
- 无限平面（如 ground_plane）没有有限的 visual mesh，**不会被检测**

### 6.2 与 openni_kinect 的区别

| 特性 | libgazebo_ros_camera.so | libgazebo_ros_openni_kinect.so |
|------|------------------------|-------------------------------|
| ROS 版本 | ROS2 Humble | ROS1 (Noetic 及更早) |
| 深度渲染方式 | GPU 深度缓冲区 | 射线碰撞检测 (Ray Collision) |
| ground_plane 检测 | **不能**（无 visual mesh） | **能**（碰撞体可被射线检测） |
| 深度精度 | 基于像素，受 GPU 精度影响 | 基于射线，物理精确 |
| 性能 | 较好（GPU 加速） | 较差（逐射线计算） |
| ROS2 可用性 | 可用 | **不可用**（未移植到 ROS2） |

### 6.3 深度图编码

| 编码 | 数据类型 | 单位 | 说明 |
|------|---------|------|------|
| 32FC1 | float32 | 米 | 当前 Gazebo 插件输出，直接使用 |
| 16UC1 | uint16 | 毫米 | 部分设备输出，需除以 1000 |
| 64FC1 | float64 | 米 | 高精度，少见 |

vision_node 中的处理逻辑：
```python
if depth_msg.encoding in ('16UC1', 'mono16', '16UC3'):
    depth_m = depth_img.astype(np.float32) / 1000.0  # mm → m
elif depth_msg.encoding in ('32FC1', '64FC1', '32FC3'):
    depth_m = depth_img.astype(np.float32)  # 已经是米
```

### 6.4 深度值范围

- **有效值**：`min_depth` ~ `max_depth`（配置为 0.1 ~ 2.0m）
- **inf**：超出 `max_depth` 或射线未击中任何物体
- **0**：低于 `min_depth` 的值被置零
- **nan**：理论上不应出现

---

## 七、视觉节点处理流程

### 7.1 数据流

```
Gazebo pick_rgbd_camera
  ├─ /pick_camera/rgb/image_raw (bgr8)
  ├─ /pick_camera/depth/image_raw (32FC1)
  └─ /pick_camera/rgb/camera_info (fx, fy, cx, cy)
       │
       ▼
AuboRgbdVisionNode (vision_node.py)
  │
  ├─ 1. message_filters 同步 RGB + Depth + CameraInfo
  ├─ 2. 深度图转 float32（米制单位）
  ├─ 3. CameraInfo 内参反投影 → 相机坐标点云
  ├─ 4. TF 变换 → world 坐标系
  ├─ 5. 过滤机械臂点云（world z < 0.15m）
  ├─ 6. 裁剪 Pick ROI
  ├─ 7. 高度阈值分割（去除地面，保留物料块）
  ├─ 8. 投影为俯视 heightmap
  ├─ 9. 形态学去噪 + 连通域分割
  ├─ 10. 面积过滤 + 空间排序
  └─ 11. 发布 PoseArray → /palletizing/detected_blocks
```

### 7.2 深度图反投影原理

将深度图的每个像素 (u, v) 反投影为相机坐标系的 3D 点 (x_c, y_c, z_c)：

```
x_c = (u - cx) * depth / fx
y_c = (v - cy) * depth / fy
z_c = depth
```

其中：
- `(u, v)`：像素坐标
- `(cx, cy)`：光心（主点）坐标，来自 CameraInfo
- `(fx, fy)`：焦距（像素单位），来自 CameraInfo
- `depth`：该像素的深度值（米）

### 7.3 坐标变换

相机坐标系的点变换到世界坐标系：

```
P_world = T_cam_to_world @ P_cam
```

其中 `T_cam_to_world` 是 4×4 齐次变换矩阵，从 TF 系统获取（`pick_rgbd_camera_optical_frame → world`）。

### 7.4 点云过滤

| 步骤 | 条件 | 目的 |
|------|------|------|
| 有效深度 | 0.1 < depth < 2.0 | 去除 inf/0/异常值 |
| 机械臂过滤 | world z < 0.15m | 去除机械臂点云 |
| ROI 裁剪 | x∈[0.28,0.55], y∈[-0.28,-0.02], z∈[-0.01,0.12] | 限制到 Pick 区域 |
| 高度分割 | 0.035 < z < 0.080 | 去除地面，保留物料块 |

### 7.5 Heightmap 分割

1. 将过滤后的点云投影为俯视高度图（分辨率 2mm）
2. 阈值二值化（z > HEIGHT_MIN 的像素为前景）
3. 形态学开闭运算去噪
4. `cv2.connectedComponentsWithStats` 连通域分割
5. 面积过滤（300~1800 像素，理论 ~900）
6. 按空间位置排序 → box_0~box_3

---

## 八、已知问题与技术难点

### 8.1 ground_plane 不被深度传感器检测

**问题**：Gazebo 的 `ground_plane` 模型只有无限平面碰撞体，没有 visual mesh，GPU 深度缓冲区无法渲染，导致深度射线穿过地面返回 inf。

**影响**：深度图中 86% 像素为 inf，只有机械臂产生有效深度值，无法获取地面和物料块信息。

**实测数据**（相机 z=1.10m, pitch=π）：

| 指标 | 实测值 | 期望值 |
|------|--------|--------|
| 有效深度像素 | 42048/307200 (13.7%) | >200000 (65%+) |
| 深度值范围 | 0.36~0.41m（全是机械臂） | 0.36~1.10m（机械臂+地面+物料块） |
| inf 像素 | 265152 (86.3%) | <100000 |

**可能解决方案**：

| 方向 | 思路 | 可行性 |
|------|------|--------|
| A. 替换 ground_plane | 用自定义带 visual+collision 的地面模型替代 | 高 |
| B. GPU Ray 传感器 | 用 `<sensor type="gpu_ray">` 基于碰撞检测 | 中 |
| C. 使用 /depth/points | 点云话题可能基于不同渲染管线 | 中 |
| D. RGB + 平面投影 | 用 RGB 检测 + 已知地面高度反投影 | 高（但不通用） |

### 8.2 pitch≠π 时深度数据全 inf

当相机 pitch 不等于 π 时（如 pitch=-π/2 斜看），`libgazebo_ros_camera.so` 的深度渲染输出全为 inf。原因未完全确定，可能与插件的内部坐标系假设有关。

### 8.3 rqt/rviz2 无法直接查看 Gazebo 相机画面

Gazebo 相机插件用 BEST_EFFORT 发布图像，rqt/rviz2 默认用 RELIABLE 订阅，QoS 不兼容。需通过 vision_node 的 `*_relay` 中继话题查看。

---

## 九、使用方法

### 9.1 启动系统

```bash
# 方式一：一键启动
cd ~/aubo_ros2_ws && source /opt/ros/humble/setup.bash && source install/setup.bash && \
ros2 launch aubo_palletizing vision_palletizing.launch.py

# 方式二：分步启动
# 终端1: Gazebo
ros2 launch aubo_gazebo palletizing.launch.py

# 终端2: MoveIt2
ros2 launch aubo_moveit_config aubo_moveit.launch.py use_sim_time:=true

# 终端3: vision_node（自带 TF 发布）
ros2 run aubo_palletizing vision_node
```

### 9.2 查看相机画面

```bash
# 方法一：rqt_image_view（选择 *_relay 话题）
ros2 run rqt_image_view rqt_image_view
# 选择 /pick_camera/rgb/image_relay 或 /pick_camera/depth/image_relay

# 方法二：rviz2（添加 Image 显示，选择 relay 话题）
rviz2
```

### 9.3 调试命令

```bash
# 检查话题列表
ros2 topic list | grep pick_camera

# 检查话题频率
ros2 topic hz /pick_camera/rgb/image_raw

# 检查话题 QoS
ros2 topic info /pick_camera/rgb/image_raw -v

# 检查 TF
ros2 run tf2_ros tf2_echo world pick_rgbd_camera_optical_frame

# 检查视觉检测结果
ros2 topic echo /palletizing/detected_blocks --once

# 检查深度图数据
ros2 topic echo /pick_camera/depth/image_raw --once
```

### 9.4 vision_node 关键日志

| 日志 | 含义 |
|------|------|
| `Published camera static TFs` | TF 发布成功 |
| `Camera info received: fx=...` | 相机内参获取成功 |
| `DEPTH DIAG percentiles: p50=...` | 深度值分布（p50 应接近相机到地面距离） |
| `Too few valid depth pixels` | 深度数据不足 |
| `After arm filter too few points` | 过滤机械臂后无点云 |
| `ROI too few points` | ROI 区域无点云 |
| `Detected N blocks` | 成功检测到物料块 |

---

## 十、文件索引

| 文件 | 作用 |
|------|------|
| `aubo_gazebo/worlds/palletizing.world` | 相机 SDF 模型和传感器插件配置 |
| `aubo_palletizing/aubo_palletizing/vision_node.py` | RGB-D 视觉定位节点 |
| `aubo_palletizing/launch/vision_palletizing.launch.py` | 视觉码垛启动文件（含 TF 发布） |
| `aubo_palletizing/aubo_palletizing/palletizing_task_node.py` | 码垛任务节点（视觉/fallback 集成） |
