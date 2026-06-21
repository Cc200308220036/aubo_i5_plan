# adjust_camera 输出配置 → 代码文件映射指南

运行 `ros2 run aubo_palletizing adjust_camera` 调整好位置后，按 Enter 会输出如下格式的配置：

```
======================================================================
  RGB-D 相机位置配置（请复制到对应文件）
======================================================================

  1. palletizing.world (SDF <pose> 标签):
     <pose>0.40 -0.15 1.10 0.00000 3.14159 0.00000</pose>
     <!-- 即 RPY(度): roll=0.0 pitch=180.0 yaw=0.0 -->

  2. vision_node.py (_publish_camera_tf 方法):
     t1.transform.translation.x = 0.40
     t1.transform.translation.y = -0.15
     t1.transform.translation.z = 1.10
     # 四元数: qx=0.0000 qy=1.0000 qz=0.0000 qw=0.0000
     t1.transform.rotation.x = 0.0000
     t1.transform.rotation.y = 1.0000
     t1.transform.rotation.z = 0.0000
     t1.transform.rotation.w = 0.0000

  3. vision_palletizing.launch.py (static_transform_publisher):
     '0.40', '-0.15', '1.10',   # x, y, z
     '0.0000', '1.0000', '0.0000', '0.0000',  # quaternion
     'world', 'pick_rgbd_camera_link'

  当前完整位置: x=0.400, y=-0.150, z=1.100
  RPY: roll=0.0°, pitch=180.0°, yaw=0.0°
  四元数: x=0.0000 y=1.0000 z=0.0000 w=0.0000
======================================================================

  RGB-D 相机位置配置（请复制到对应文件）
======================================================================

  1. palletizing.world (SDF <pose> 标签):
     <pose>0.46 -0.09 1.10 0.00000 1.48353 -0.00000</pose>
     <!-- 即 RPY(度): roll=0.0 pitch=85.0 yaw=-0.0 -->

  2. vision_node.py (_publish_camera_tf 方法):
     t1.transform.translation.x = 0.46
     t1.transform.translation.y = -0.09
     t1.transform.translation.z = 1.10
     # 四元数: qx=0.0000 qy=0.6756 qz=-0.0000 qw=0.7373
     t1.transform.rotation.x = 0.0000
     t1.transform.rotation.y = 0.6756
     t1.transform.rotation.z = -0.0000
     t1.transform.rotation.w = 0.7373

  3. vision_palletizing.launch.py (static_transform_publisher):
     '0.46', '-0.09', '1.10',   # x, y, z
     '0.0000', '0.6756', '-0.0000', '0.7373',  # quaternion
     'world', 'pick_rgbd_camera_link'

  当前完整位置: x=0.460, y=-0.090, z=1.100
  RPY: roll=0.0°, pitch=85.0°, yaw=-0.0°
  四元数: x=0.0000 y=0.6756 z=-0.0000 w=0.7373
======================================================================
```

以下逐项说明每个数值复制到哪个文件的哪一行。

---

## 文件一：palletizing.world

**文件路径**：`src/aubo_ros2_driver/aubo_gazebo/worlds/palletizing.world`

**修改位置**：第 48 行

**修改前**：
```xml
<pose>0.40 -0.15 1.10 0 3.14159 0</pose>
```

**修改后**（复制 adjust_camera 输出的第 1 项）：
```xml
<pose>{x} {y} {z} {roll} {pitch} {yaw}</pose>
```

**数值对应关系**：

| adjust_camera 输出 | <pose> 中的位置 | 含义 |
|---|---|---|
| `0.40` | 第1个数值 | x 位置 (m) |
| `-0.15` | 第2个数值 | y 位置 (m) |
| `1.10` | 第3个数值 | z 位置 (m) |
| `0.00000` | 第4个数值 | roll (弧度) |
| `3.14159` | 第5个数值 | pitch (弧度) |
| `0.00000` | 第6个数值 | yaw (弧度) |

**操作**：将 adjust_camera 输出的 `<pose>...</pose>` 整行替换第 48 行。

---

## 文件二：vision_node.py

**文件路径**：`src/aubo_palletizing/aubo_palletizing/vision_node.py`

**修改位置**：`_publish_camera_tf` 方法，第 169~183 行

**修改前**：
```python
        # world → pick_rgbd_camera_link
        # 相机位置: (0.40, -0.15, 1.10), pitch=π (朝下看)
        # Ry(π) → q = (0, 1, 0, 0)
        t1 = TransformStamped()
        t1.header.frame_id = 'world'
        t1.header.stamp = self.get_clock().now().to_msg()
        t1.child_frame_id = 'pick_rgbd_camera_link'
        t1.transform.translation.x = 0.40
        t1.transform.translation.y = -0.15
        t1.transform.translation.z = 1.10
        t1.transform.rotation.w = 0.0
        t1.transform.rotation.x = 0.0
        t1.transform.rotation.y = 1.0
        t1.transform.rotation.z = 0.0
```

**修改后**（复制 adjust_camera 输出的第 2 项）：
```python
        # world → pick_rgbd_camera_link
        # 相机位置: ({x}, {y}, {z}), RPY=({roll}°, {pitch}°, {yaw}°)
        t1 = TransformStamped()
        t1.header.frame_id = 'world'
        t1.header.stamp = self.get_clock().now().to_msg()
        t1.child_frame_id = 'pick_rgbd_camera_link'
        t1.transform.translation.x = {x}
        t1.transform.translation.y = {y}
        t1.transform.translation.z = {z}
        t1.transform.rotation.x = {qx}
        t1.transform.rotation.y = {qy}
        t1.transform.rotation.z = {qz}
        t1.transform.rotation.w = {qw}
```

**数值对应关系**：

| adjust_camera 输出 | 代码变量 | 行号 | 含义 |
|---|---|---|---|
| `t1.transform.translation.x = 0.40` | `t1.transform.translation.x` | 第 175 行 | x 位置 |
| `t1.transform.translation.y = -0.15` | `t1.transform.translation.y` | 第 176 行 | y 位置 |
| `t1.transform.translation.z = 1.10` | `t1.transform.translation.z` | 第 177 行 | z 位置 |
| `t1.transform.rotation.x = 0.0000` | `t1.transform.rotation.x` | 第 179 行 | 四元数 x |
| `t1.transform.rotation.y = 1.0000` | `t1.transform.rotation.y` | 第 180 行 | 四元数 y |
| `t1.transform.rotation.z = 0.0000` | `t1.transform.rotation.z` | 第 181 行 | 四元数 z |
| `t1.transform.rotation.w = 0.0000` | `t1.transform.rotation.w` | 第 178 行 | 四元数 w |

**操作**：
1. 复制 adjust_camera 输出的 `translation.x/y/z` 三行，替换第 175~177 行
2. 复制 adjust_camera 输出的 `rotation.x/y/z/w` 四行，替换第 178~181 行
3. 更新注释中的位置信息

---

## 文件三：vision_palletizing.launch.py

**文件路径**：`src/aubo_palletizing/launch/vision_palletizing.launch.py`

**修改位置**：第 93~103 行

**修改前**：
```python
    # 4. world → pick_rgbd_camera_link 静态 TF
    # 相机位置: (0.40, -0.15, 1.10), pitch=π (朝下看)
    # Ry(π) → q = (0, 1, 0, 0)
    pick_camera_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='pick_camera_tf_publisher',
        arguments=[
            '0.40', '-0.15', '1.10',   # x, y, z
            '0.0', '1.0', '0.0', '0.0',  # quaternion (pitch=π)
            'world', 'pick_rgbd_camera_link'
        ],
        parameters=[{'use_sim_time': True}],
    )
```

**修改后**（复制 adjust_camera 输出的第 3 项）：
```python
    # 4. world → pick_rgbd_camera_link 静态 TF
    # 相机位置: ({x}, {y}, {z}), RPY=({roll}°, {pitch}°, {yaw}°)
    pick_camera_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='pick_camera_tf_publisher',
        arguments=[
            '{x}', '{y}', '{z}',   # x, y, z
            '{qx}', '{qy}', '{qz}', '{qw}',  # quaternion
            'world', 'pick_rgbd_camera_link'
        ],
        parameters=[{'use_sim_time': True}],
    )
```

**数值对应关系**：

| adjust_camera 输出 | arguments 中的位置 | 行号 | 含义 |
|---|---|---|---|
| `'0.40'` | 第1个参数 | 第 100 行 | x 位置 |
| `'-0.15'` | 第2个参数 | 第 100 行 | y 位置 |
| `'1.10'` | 第3个参数 | 第 100 行 | z 位置 |
| `'0.0000'` | 第4个参数 | 第 101 行 | 四元数 x |
| `'1.0000'` | 第5个参数 | 第 101 行 | 四元数 y |
| `'0.0000'` | 第6个参数 | 第 101 行 | 四元数 z |
| `'0.0000'` | 第7个参数 | 第 101 行 | 四元数 w |

**操作**：
1. 复制 adjust_camera 输出的 `'x', 'y', 'z'` 行，替换第 100 行
2. 复制 adjust_camera 输出的 `'qx', 'qy', 'qz', 'qw'` 行，替换第 101 行
3. 更新注释

---

## 修改后验证

三个文件修改完毕后，重新编译并启动：

```bash
cd ~/aubo_ros2_ws && source /opt/ros/humble/setup.bash && colcon build --packages-select aubo_palletizing aubo_gazebo
```

验证 TF 是否正确：

```bash
ros2 run tf2_ros tf2_echo world pick_rgbd_camera_optical_frame
```

确认输出的 Translation 和 Rotation 与 adjust_camera 中显示的一致。
