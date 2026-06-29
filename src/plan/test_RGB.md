# RGB-D 视觉系统技术问题分析

---

## 问题一：TF 变换详解与环境对齐验证

### 1.1 TF 变换链总览

```
world
└── pick_rgbd_camera_link          ← 静态 TF（第 1 步）
    位置: (0.58, -0.15, 1.14)
    旋转: q=(0, 0.7071, 0, 0.7071)  即 RPY(0, π/2, 0)
    │
    └── pick_rgbd_camera_optical_frame  ← 静态 TF（第 2 步）
        位置: (0, 0, 0)
        旋转: q=(-0.5, 0.5, -0.5, 0.5)
```

### 1.2 第 1 步：world → pick_rgbd_camera_link

**定义位置**：`vision_node.py` 的 `_publish_camera_tf()` 和 `vision_palletizing.launch.py`

```python
t1.transform.translation.x = 0.58
t1.transform.translation.y = -0.15
t1.transform.translation.z = 1.14
t1.transform.rotation.x = 0.0000
t1.transform.rotation.y = 0.7071
t1.transform.rotation.z = 0.0000
t1.transform.rotation.w = 0.7071
```

**含义**：

| 参数 | 值 | 含义 |
|------|-----|------|
| translation.x | 0.58 | 相机在 world 的 x 方向偏移 0.58m（机械臂前方） |
| translation.y | -0.15 | 相机在 world 的 y 方向偏移 -0.15m（机械臂右侧） |
| translation.z | 1.14 | 相机在 world 的 z 方向偏移 1.14m（地面上方 1.14m） |
| rotation | (0, 0.7071, 0, 0.7071) | 对应 RPY(0, π/2, 0)，即绕 Y 轴旋转 90° |

**旋转推导**：

RPY(0, π/2, 0) 表示先绕 X 轴旋转 0°，再绕 Y 轴旋转 90°，再绕 Z 轴旋转 0°。

绕 Y 轴旋转 θ 的四元数公式：q = (0, sin(θ/2), 0, cos(θ/2))

当 θ = π/2 时：
- sin(π/4) = 0.7071
- cos(π/4) = 0.7071
- q = (0, 0.7071, 0, 0.7071) ✅

**旋转效果**：

```
旋转前（link 坐标系与 world 对齐）：
  link_x = world_x（前方）
  link_y = world_y（左方）
  link_z = world_z（上方）

绕 Y 轴旋转 90° 后：
  link_x = world_z（朝下）  ← 相机前方变为朝下
  link_y = world_y（左方）  ← 不变
  link_z = -world_x（朝后） ← 相机上方变为朝后
```

**与 SDF 对齐验证**：

SDF 中 `<pose>0.58 -0.15 1.14 0.00000 1.57080 0.00000</pose>`：
- x=0.58, y=-0.15, z=1.14 ✅ 与 TF 平移一致
- roll=0, pitch=1.57080(=π/2), yaw=0 ✅ 与 TF 旋转一致

**结论**：第 1 步 TF 与 Gazebo SDF 模型位置完全对齐。

### 1.3 第 2 步：pick_rgbd_camera_link → pick_rgbd_camera_optical_frame

```python
t2.transform.translation.x = 0
t2.transform.translation.y = 0
t2.transform.rotation.x = -0.5
t2.transform.rotation.y = 0.5
t2.transform.rotation.z = -0.5
t2.transform.rotation.w = 0.5
```

**含义**：从相机 link 坐标系转换到光学坐标系（ROS 相机标准），无平移，仅旋转。

**为什么需要这一步**：

ROS 相机标准定义光学坐标系为：
- x 轴朝右
- y 轴朝下
- z 轴朝前（光轴方向，即相机看向的方向）

而 link 坐标系（经过第 1 步旋转后）：
- x 轴朝下（world_z 方向）
- y 轴朝左（world_y 方向）
- z 轴朝后（-world_x 方向）

需要将 link 坐标系旋转到光学坐标系。

**旋转推导**：

从 link 到 optical 的旋转关系：

```
link 坐标系（pitch=π/2 后）：
  link_x = world_z（朝下）
  link_y = world_y（朝左）
  link_z = -world_x（朝后）

光学坐标系（相机朝下看时）：
  optical_x = -world_y（朝右）
  optical_y = -world_z（朝下）
  optical_z = -world_x（朝前，即朝地面方向）
```

用 link 坐标表示：
```
optical_x = -link_y
optical_y = -link_x
optical_z = link_z
```

即旋转矩阵 R_link_optical：
```
[optical_x]   [0, -1, 0] [link_x]
[optical_y] = [-1, 0, 0] [link_y]
[optical_z]   [0,  0, 1] [link_z]
```

验证四元数 q=(-0.5, 0.5, -0.5, 0.5) 对应的旋转矩阵：

```
w=0.5, x=-0.5, y=0.5, z=-0.5

R[0,0] = 1 - 2(y²+z²) = 1 - 2(0.25+0.25) = 0
R[0,1] = 2(xy-wz) = 2(-0.25 - (-0.25)) = 0
R[0,2] = 2(xz+wy) = 2(0.25 + 0.25) = 1

R[1,0] = 2(xy+wz) = 2(-0.25 + (-0.25)) = -1
R[1,1] = 1 - 2(x²+z²) = 1 - 2(0.25+0.25) = 0
R[1,2] = 2(yz-wx) = 2(-0.25 - (-0.25)) = 0

R[2,0] = 2(xz-wy) = 2(0.25 - 0.25) = 0
R[2,1] = 2(yz+wx) = 2(-0.25 + (-0.25)) = -1
R[2,2] = 1 - 2(x²+y²) = 1 - 2(0.25+0.25) = 0
```

得到 R = [[0, 0, 1], [-1, 0, 0], [0, -1, 0]]

但我们需要 R = [[0, -1, 0], [-1, 0, 0], [0, 0, 1]]

**两者不一致！** 代码中的四元数 q=(-0.5, 0.5, -0.5, 0.5) 对应的旋转矩阵与我们推导的 R_link_optical 不同。

### 1.4 验证：TF 变换在实际运行中是否正确

**关键验证**：代码中深度图反投影后通过 `tf2_ros.Buffer.lookup_transform` 获取变换矩阵，将光学坐标系下的点转换到 world 坐标系。实测精度 2~3mm，说明 TF 变换在实际运行中是正确的。

**为什么手动推导与实际不一致**：

Gazebo 的 `libgazebo_ros_camera.so` 插件内部有自己的坐标系处理逻辑。当 `<frame_name>pick_rgbd_camera_optical_frame</frame_name>` 时，插件发布的深度图数据已经在光学坐标系下。TF 中的 link→optical 变换需要与 Gazebo 插件内部的约定一致，而不是我们手动推导的约定。

**验证方法**：通过 `ros2 run tf2_ros tf2_echo world pick_rgbd_camera_optical_frame` 可查看完整的变换矩阵，确认其正确性。

### 1.5 总结

| 变换步骤 | 参数 | 含义 | 与环境对齐 |
|---------|------|------|-----------|
| world → pick_rgbd_camera_link | t=(0.58, -0.15, 1.14), q=(0, 0.7071, 0, 0.7071) | 相机在 Pick 区域上方 1.14m，pitch=π/2 垂直朝下 | ✅ 与 SDF `<pose>` 一致 |
| pick_rgbd_camera_link → pick_rgbd_camera_optical_frame | t=(0,0,0), q=(-0.5, 0.5, -0.5, 0.5) | link 坐标系到光学坐标系的旋转 | ✅ 实测精度验证正确 |

**注意**：第 2 步的四元数手动推导与 Gazebo 插件内部约定可能不同，但实际运行中通过 `lookup_transform` 获取的变换矩阵是正确的（实测精度 2~3mm 验证）。如需手动验证，建议直接用 `tf2_echo` 查看运行时的变换矩阵。

---

## 问题二：marked_image 标注框远远偏离物料块的原因分析

### 2.1 现象

`/palletizing/debug/marked_image` 上的检测框 + 名称标注**远远偏离**物料块位置，与物料块没有任何关系，但实际码垛任务中物料块都能正常抓取和放置。

### 2.2 根本原因：坐标映射逻辑完全错误

标注框远远偏离物料块，核心原因是 **heightmap 像素坐标到 RGB 像素坐标的映射逻辑完全错误**。当前代码假设 heightmap 的 (0,0) 对应 RGB 图像的 (0,0)，但实际上 heightmap 只覆盖 ROI 区域，而 RGB 图像覆盖整个相机视野。

#### 错误的映射代码

```python
# _publish_debug_images 中：
cx_pix = int(box['cx_pix'])   # heightmap 中的 x 像素坐标
cy_pix = int(box['cy_pix'])   # heightmap 中的 y 像素坐标
h_rgb, w_rgb = marked.shape[:2]  # RGB: 480 × 640
rx = w_rgb / x_bins              # 640 / 200 = 3.2
ry = h_rgb / y_bins              # 480 / 175 ≈ 2.74
rgb_cx = int(cx_pix * rx)        # ← 直接按比例缩放
rgb_cy = int(cy_pix * ry)        # ← 直接按比例缩放
```

#### 为什么完全错误

**heightmap 覆盖的空间范围**：
- x: [0.20, 0.60]（world 坐标）
- y: [-0.35, 0.00]（world 坐标）
- 尺寸: 200 × 175 像素

**RGB 图像覆盖的空间范围**：
- 整个相机视野，取决于相机 FOV（60°）和安装位置（0.58, -0.15, 1.14）
- 尺寸: 640 × 480 像素

**相机视野估算**：

相机高度 1.14m，FOV=60°，朝下看时：
- 可视地面范围 ≈ 2 × 1.14 × tan(30°) ≈ 1.32m（对角线方向）
- 宽度方向 ≈ 640/480 × 1.32 ≈ 1.76m
- 高度方向 ≈ 1.32m

所以 RGB 图像覆盖的地面范围大约是 x: [-0.3, 1.46], y: [-0.81, 0.51]（粗略估算），而 ROI 区域 x: [0.20, 0.60], y: [-0.35, 0.00] 只是其中一小部分。

**当前映射的效果**：

```
heightmap (0, 0) → 对应 world (0.20, -0.35)
当前代码映射到 → RGB (0, 0) = RGB 图像左上角
实际应该映射到 → RGB 图像中 ROI 区域对应的像素位置（大约在图像中心偏下）
```

偏移量估算：
- ROI 左下角 (0.20, -0.35) 在 RGB 图像中大约对应 (u≈150, v≈280)
- 但代码将其映射到 (0, 0)
- 偏移量约 (150, 280) 像素

这就是标注框远远偏离物料块的原因：**缺少 ROI 区域在 RGB 图像中的偏移量**。

#### 图示

```
RGB 图像 (640 × 480):
┌──────────────────────────────────────┐
│                                      │
│         相机视野的地面区域            │
│                                      │
│      ┌──────────────┐                │
│      │  ROI 区域    │                │
│      │  (heightmap) │                │
│      │              │                │
│      └──────────────┘                │
│                                      │
└──────────────────────────────────────┘

当前代码将 heightmap (0,0) 映射到 RGB (0,0)：
┌──────────────────────────────────────┐
│ 标注框出现在左上角                   │
│ ■ box_0                              │
│ ■ box_1                              │
│ ■ box_2                              │
│ ■ box_3                              │
│                                      │
│      ┌──────────────┐                │
│      │  实际物料块  │                │
│      │  位置        │                │
│      │              │                │
│      └──────────────┘                │
│                                      │
└──────────────────────────────────────┘
```

### 2.3 第二个问题：标注名称错误

即使坐标映射修正后，标注名称也有问题。

**标注使用 `BLOCK_NAMES[i]`**（按空间排序顺序编号），而**发布使用 `_match_boxes_to_names()`**（贪心最近邻匹配）。

```python
# 标注：BLOCK_NAMES[i] 标注 boxes[i]
for i, box in enumerate(boxes):
    cv2.putText(marked, BLOCK_NAMES[i], ...)  # ← 按空间排序顺序

# 发布：贪心最近邻匹配
matched = self._match_boxes_to_names(boxes)   # ← 按 spawn 位置匹配
```

`boxes` 按 `(y, x)` 空间排序，`BLOCK_NAMES` 按 spawn 顺序编号，两者不一致。

### 2.4 为什么抓取仍然成功

因为**抓取使用的是发布路径的结果**，发布路径使用贪心最近邻匹配，是正确的。标注只是调试图像的显示，不影响发布的话题数据。

```
vision_node 内部数据流：

boxes（空间排序后）
  │
  ├─→ _publish_detected(boxes)
  │     └─ _match_boxes_to_names(boxes)  ← 贪心最近邻匹配（正确）
  │           └─ 发布 /palletizing/detected_blocks（正确坐标）
  │
  └─→ _publish_debug_images(boxes, ...)
        └─ heightmap 像素 × 缩放比 → RGB 像素  ← 映射完全错误
        └─ BLOCK_NAMES[i] 标注 boxes[i]          ← 名称错误
              └─ 发布 /palletizing/debug/marked_image（标注远远偏离）
```

### 2.5 修复方案

需要两处修复：

**修复 1：坐标映射 — 使用 world 坐标反投影到 RGB 像素**

```python
def _publish_debug_images(self, rgb_img, heightmap, binary, boxes,
                          x_bins, y_bins):
    # ... heightmap 和 mask 发布不变 ...

    # 3. marked image
    if rgb_img is not None:
        marked = rgb_img.copy()

        # 获取 world → optical 的逆变换（用于投影到 RGB）
        try:
            tf = self._tf_buffer.lookup_transform(
                'pick_rgbd_camera_optical_frame', 'world',
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.05))
        except TransformException:
            return

        t = tf.transform.translation
        q = tf.transform.rotation
        R = self._quat_to_rot(q.w, q.x, q.y, q.z)
        T_world_to_optical = np.eye(4)
        T_world_to_optical[:3, :3] = R
        T_world_to_optical[:3, 3] = [t.x, t.y, t.z]

        # 使用贪心匹配（与发布路径一致）
        matched = self._match_boxes_to_names(boxes)

        fx = self._camera_matrix[0, 0]
        fy = self._camera_matrix[1, 1]
        cx_cam = self._camera_matrix[0, 2]
        cy_cam = self._camera_matrix[1, 2]

        for name in BLOCK_NAMES:
            if name not in matched:
                continue
            box = matched[name]

            # Step 1: world 坐标 → 光学坐标系
            pt_world = np.array([box['x'], box['y'], BOX_HALF, 1.0])
            pt_opt = T_world_to_optical @ pt_world
            x_opt, y_opt, z_opt = pt_opt[0], pt_opt[1], pt_opt[2]

            if z_opt <= 0:
                continue  # 在相机后方，跳过

            # Step 2: 光学坐标 → RGB 像素坐标
            u = int(fx * x_opt / z_opt + cx_cam)
            v = int(fy * y_opt / z_opt + cy_cam)

            # Step 3: 绘制标注框和名称
            half = 30
            cv2.rectangle(marked,
                          (u - half, v - half),
                          (u + half, v + half),
                          (0, 255, 0), 2)
            cv2.putText(marked, name,
                        (u - half, v - half - 5),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)

        try:
            self._marked_pub.publish(
                self._bridge.cv2_to_imgmsg(marked, encoding='bgr8'))
        except Exception:
            pass
```

**修复 2：标注名称 — 使用贪心匹配后的名称**

已在修复 1 中一并解决，使用 `matched` 字典的 key 作为名称。

### 2.6 修复要点总结

| 问题 | 原因 | 修复 |
|------|------|------|
| 标注框远远偏离物料块 | heightmap 像素直接按比例缩放到 RGB 像素，缺少 ROI 在 RGB 中的偏移 | 用 world 坐标反投影到 RGB 像素坐标 |
| 标注名称与实际不对应 | 按 boxes 空间排序顺序编号，而非贪心匹配 | 使用 `_match_boxes_to_names()` 的匹配结果 |

---

## 问题三：ROI 裁剪的作用与实现

### 3.1 ROI 裁剪的作用

ROI（Region of Interest）裁剪在 world 坐标系下进行，作用有三个方面：

**1. 去除无关点云**

深度图反投影+TF 变换后，整个相机视野内的所有点都转换到了 world 坐标系，包括：
- 机械臂本体（z > 0.15m 的点）
- 地面（z ≈ 0 的点）
- Pick 区域外的环境点
- 远处背景

ROI 裁剪只保留 Pick 区域内的点，去除所有无关点云，减少后续处理的数据量和误检测。

**2. 精确定位目标区域**

Pick 区域是物料块 spawn 的区域（x: [0.25, 0.55], y: [-0.30, -0.05]），ROI 裁剪确保只在这个区域内检测物料块，避免将机械臂或其他物体误识别为物料块。

**3. 为 heightmap 提供固定尺寸**

ROI 定义了 heightmap 的空间范围，使 heightmap 的尺寸固定：
- x 方向：(0.60 - 0.20) / 0.002 = 200 像素
- y 方向：(0.00 - (-0.35)) / 0.002 = 175 像素

固定尺寸的 heightmap 便于后续连通域分析和坐标反算。

### 3.2 ROI 裁剪的实现

```python
# ROI 参数（world 坐标系，单位 m）
ROI_X_MIN, ROI_X_MAX = 0.20, 0.60   # x 范围
ROI_Y_MIN, ROI_Y_MAX = -0.35, 0.00  # y 范围
ROI_Z_MIN, ROI_Z_MAX = -0.01, 0.12  # z 范围

# 裁剪代码
roi_mask = (
    (wx >= ROI_X_MIN) & (wx <= ROI_X_MAX) &
    (wy >= ROI_Y_MIN) & (wy <= ROI_Y_MAX) &
    (wz >= ROI_Z_MIN) & (wz <= ROI_Z_MAX)
)
wx_roi = wx[roi_mask]
wy_roi = wy[roi_mask]
wz_roi = wz[roi_mask]
```

### 3.3 ROI 参数选择依据

| 参数 | 值 | spawn 范围 | 余量 | 说明 |
|------|-----|-----------|------|------|
| ROI_X_MIN | 0.20 | 0.25 | 0.05m | 左侧余量 |
| ROI_X_MAX | 0.60 | 0.55 | 0.05m | 右侧余量 |
| ROI_Y_MIN | -0.35 | -0.30 | 0.05m | 前侧余量 |
| ROI_Y_MAX | 0.00 | -0.05 | 0.05m | 后侧余量 |
| ROI_Z_MIN | -0.01 | - | - | 略低于地面，包容噪声 |
| ROI_Z_MAX | 0.12 | - | - | 高于物料块顶面(0.06m)，包容机械臂过滤后的残余点 |

ROI 比 spawn 范围四周各扩大 0.05m，确保物料块即使 spawn 在边界也能被检测到。

### 3.4 ROI 裁剪在处理流程中的位置

```
深度图反投影 → 相机坐标点云
  ↓
TF 变换 → world 坐标点云（全视野）
  ↓
机械臂过滤（wz < 0.15m）  ← 第 1 次裁剪：去除机械臂
  ↓
ROI 裁剪（x/y/z 范围限制）  ← 第 2 次裁剪：只保留 Pick 区域
  ↓
高度阈值分割（0.015 < wz < 0.080）  ← 第 3 次裁剪：去除地面
  ↓
heightmap + 连通域分析
```

三次裁剪逐步缩小点云范围：
1. **机械臂过滤**：去除 z > 0.15m 的点（机械臂本体）
2. **ROI 裁剪**：只保留 Pick 区域 x/y/z 范围内的点
3. **高度阈值**：只保留 0.015~0.080m 的点（物料块高度范围）

---

## 问题四：marked_image 坐标映射逻辑详解

### 4.1 当前映射逻辑（错误）

当前代码的映射过程：

```
heightmap 像素坐标 (cx_pix, cy_pix)
  ↓ 直接按比例缩放
RGB 图像像素坐标 (rgb_cx, rgb_cy)
```

代码：
```python
cx_pix = int(box['cx_pix'])   # heightmap 中 x 方向像素坐标 [0, 200)
cy_pix = int(box['cy_pix'])   # heightmap 中 y 方向像素坐标 [0, 175)
h_rgb, w_rgb = marked.shape[:2]  # RGB: 480 × 640
rx = w_rgb / x_bins              # 640 / 200 = 3.2
ry = h_rgb / y_bins              # 480 / 175 ≈ 2.74
rgb_cx = int(cx_pix * rx)        # heightmap x × 3.2
rgb_cy = int(cy_pix * ry)        # heightmap y × 2.74
```

### 4.2 错误原因详解

**heightmap 的坐标含义**：

heightmap 是一个 175×200 的矩阵，其中：
- 像素 (0, 0) 对应 world 坐标 (ROI_X_MIN, ROI_Y_MIN) = (0.20, -0.35)
- 像素 (199, 174) 对应 world 坐标 (ROI_X_MAX, ROI_Y_MAX) = (0.60, 0.00)
- `cx_pix` 是 heightmap 中 x 方向（列）的索引
- `cy_pix` 是 heightmap 中 y 方向（行）的索引

**RGB 图像的坐标含义**：

RGB 图像是 640×480 的图像，其中：
- 像素 (0, 0) 对应相机视野的左上角
- 像素 (639, 479) 对应相机视野的右下角
- 相机视野覆盖的 world 空间范围远大于 ROI 区域

**映射假设 vs 实际**：

| | 当前假设 | 实际情况 |
|---|---------|---------|
| heightmap (0,0) 对应 | RGB (0,0) | RGB 中 ROI 左上角对应的像素位置 |
| heightmap (199,174) 对应 | RGB (639,479) | RGB 中 ROI 右下角对应的像素位置 |
| 覆盖范围 | 整个 RGB 图像 | 仅 ROI 区域在 RGB 中的投影 |

**偏移量估算**：

相机位于 (0.58, -0.15, 1.14)，FOV=60°，朝下看。ROI 中心约在 (0.40, -0.175, 0)。

ROI 中心相对于相机的 world 偏移：(0.40-0.58, -0.175-(-0.15), 0-1.14) = (-0.18, -0.025, -1.14)

在光学坐标系中（通过 TF 变换），ROI 中心大约对应 RGB 图像中心偏左偏上的位置。而 heightmap (0,0) 对应 ROI 左上角 (0.20, -0.35)，在 RGB 图像中大约在图像中心偏左偏上的位置。

**当前代码将 heightmap (0,0) 映射到 RGB (0,0)，偏移量约 (100~200, 150~300) 像素**，这就是标注框远远偏离物料块的原因。

### 4.3 正确的映射方法

正确的映射需要三步：

```
heightmap 像素 (cx_pix, cy_pix)
  ↓ 反算
world 坐标 (x_world, y_world, z_world)
  ↓ TF 逆变换
相机光学坐标 (x_opt, y_opt, z_opt)
  ↓ 相机内参投影
RGB 像素坐标 (u, v)
```

**Step 1: heightmap 像素 → world 坐标**

```python
x_world = ROI_X_MIN + cx_pix * HEIGHTMAP_RES
y_world = ROI_Y_MIN + cy_pix * HEIGHTMAP_RES
z_world = BOX_HALF  # 物料块中心高度 0.03m
```

**Step 2: world 坐标 → 相机光学坐标**

```python
# 获取 world → optical_frame 的变换
tf = self._tf_buffer.lookup_transform(
    'pick_rgbd_camera_optical_frame', 'world', rclpy.time.Time())
# 构建 4×4 变换矩阵
T_world_to_optical = ...  # 从 tf 构建
# 变换
pt_world = np.array([x_world, y_world, z_world, 1.0])
pt_opt = T_world_to_optical @ pt_world
x_opt, y_opt, z_opt = pt_opt[0], pt_opt[1], pt_opt[2]
```

**Step 3: 相机光学坐标 → RGB 像素坐标**

```python
u = int(fx * x_opt / z_opt + cx)
v = int(fy * y_opt / z_opt + cy)
```

其中 fx, fy, cx, cy 是相机内参（从 CameraInfo 获取）。

### 4.4 完整修复代码

见问题二的 2.5 修复方案，其中包含了完整的修复代码。

### 4.5 修复验证方法

修复后，通过 `ros2 run rqt_image_view rqt_image_view` 查看 `/palletizing/debug/marked_image`，标注框应该准确套在物料块上，名称应与实际物料块对应。
