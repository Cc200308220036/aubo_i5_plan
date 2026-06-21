# 纯视觉码垛任务实现规划

## 一、当前状态

### 1.1 已完成

| 模块 | 状态 | 说明 |
|------|------|------|
| Gazebo 仿真环境 | ✅ | 含 aubo_i5 + pick_rgbd_camera + 物料块 |
| RGB-D 相机 | ✅ | pitch=π/2 垂直朝下，深度数据 100% 有效 |
| TF 坐标变换 | ✅ | world→camera_link→optical_frame，四元数正确 |
| 深度图反投影 | ✅ | 像素→相机坐标→world 坐标，TF 正确 |
| MoveIt2 运动规划 | ✅ | OMPL + 笛卡尔路径，11 步状态机 |
| 吸盘控制器 | ✅ | attach/detach 服务 |
| 物料块随机生成 | ✅ | spawn_boxes_node |
| QoS 中继 | ✅ | rqt 可查看相机画面 |

### 1.2 当前问题

| 问题 | 现象 | 原因 |
|------|------|------|
| **物料块点云不足** | `Block points too few: 0` | HEIGHT_MIN=0.035 过滤掉了所有点 |
| **ROI z range 偏低** | `ROI z range=[-0.007, 0.021]` | 地面点 z≈0，物料块点 z 应≈0.03~0.06，但当前被过滤 |
| **spawn_boxes 与 vision_node 话题冲突** | 两者都发布 `/palletizing/detected_blocks` | spawn_boxes 发布固定坐标，vision_node 发布视觉坐标，后者覆盖前者 |
| **optical_frame TF 注释过时** | 注释仍写 pitch=π | 实际已改为 pitch=π/2 |

### 1.3 深度数据分析（pitch=π/2 后）

```
相机位置: (0.58, -0.15, 1.14), pitch=90° 垂直朝下
深度范围: min=1.079m, max=1.140m
有效像素: 307200/307200 (100%)
深度分布: [1.0, 1.5) = 307200 pixels
中心像素: 1.140m（= 相机高度，即地面深度）
```

**解读**：
- 地面深度 ≈ 1.14m（相机高度）
- 物料块深度 ≈ 1.08m（相机高度 - 物料块高度 0.06m）
- 深度差 = 1.14 - 1.08 = 0.06m = 物料块高度 ✓

反投影到 world 坐标后：
- 地面点 z ≈ 0.0m ✓
- 物料块顶面点 z ≈ 0.06m ✓
- 但当前 ROI z range=[-0.007, 0.021]，说明**大部分点被判定为地面（z<0.035）**

**可能原因**：
1. 地面点云数量远多于物料块点云，z range 显示的是全部 ROI 点的范围
2. 物料块点确实存在但数量少，被 `Block points too few` 的阈值 30 过滤
3. 需要确认物料块是否在 ROI 范围内

---

## 二、纯视觉码垛任务流程

```
┌──────────────────────────────────────────────────────┐
│                    纯视觉码垛流程                       │
├──────────────────────────────────────────────────────┤
│                                                      │
│  1. Gazebo 启动 → 机械臂 + RGB-D 相机 + 空场景        │
│                    ↓                                  │
│  2. MoveIt2 启动 → 运动规划就绪                        │
│                    ↓                                  │
│  3. spawn_boxes → 随机生成物料块                       │
│                    ↓                                  │
│  4. vision_node → 深度图检测物料块位置                  │
│     ├─ 深度图反投影 → world 坐标点云                    │
│     ├─ ROI 裁剪 → 保留 Pick 区域点云                   │
│     ├─ 高度分割 → 分离地面与物料块                      │
│     ├─ Heightmap → 连通域分割 → box 中心坐标            │
│     └─ 发布 /palletizing/detected_blocks              │
│                    ↓                                  │
│  5. palletizing_task_node → 11步码垛状态机             │
│     ├─ 读取视觉坐标（use_vision=True）                  │
│     ├─ 逐个执行: pre_grasp → grasp → attach →         │
│     │  lift → pre_place → place → detach → retreat    │
│     └─ 完成所有物料块码放                               │
│                                                      │
└──────────────────────────────────────────────────────┘
```

---

## 三、需要修复的问题（按优先级）

### 3.1 【P0】修复 vision_node 物料块检测

**问题**：`Block points too few: 0`，ROI 内所有点被 HEIGHT_MIN=0.035 过滤

**分析**：

当前 ROI z range=[-0.007, 0.021]，说明 ROI 内大部分点的 z < 0.035。但理论上物料块顶面 z 应≈0.06。

可能原因：
1. **物料块不在 ROI 范围内**：spawn_boxes 生成的随机位置可能超出 ROI_X/Y 范围
2. **深度反投影精度**：pitch=π/2 时 TF 变换可能引入误差
3. **ROI 参数过窄**：ROI_X=[0.28, 0.55], ROI_Y=[-0.28, -0.02]，而 spawn 范围是 X=[0.25, 0.55], Y=[-0.30, -0.05]

**修复方案**：

1. **扩大 ROI 范围**，覆盖 spawn 区域：
   ```python
   ROI_X_MIN, ROI_X_MAX = 0.20, 0.60   # 原 0.28~0.55
   ROI_Y_MIN, ROI_Y_MAX = -0.35, 0.00   # 原 -0.28~-0.02
   ```

2. **降低 HEIGHT_MIN**，允许更多低高度点通过：
   ```python
   HEIGHT_MIN = 0.015   # 原 0.035，地面点 z≈0，物料块 z≈0.03~0.06
   HEIGHT_MAX = 0.080   # 保持不变
   ```

3. **添加详细诊断日志**，输出 ROI 内 z 值分布直方图

4. **spawn_boxes 使用固定位置**（调试阶段），确保物料块在 ROI 内

### 3.2 【P0】修复 spawn_boxes 与 vision_node 话题冲突

**问题**：spawn_boxes_node 和 vision_node 都发布 `/palletizing/detected_blocks`

**修复方案**：
- spawn_boxes_node 改为发布 `/palletizing/spawn_positions`（仅用于调试）
- vision_node 独占 `/palletizing/detected_blocks`
- palletizing_task_node 只订阅 vision_node 的话题

### 3.3 【P1】修复 optical_frame TF 注释

**问题**：vision_node.py 和 launch 文件中 optical_frame 的注释仍写 "pitch=π"

**修复**：更新注释为 "pitch=π/2"

### 3.4 【P1】优化 spawn_boxes_node

**问题**：spawn_boxes_node 发布的 TF 和话题与视觉系统冲突

**修复**：
- 移除 spawn_boxes_node 中的 camera_link TF 发布（由 vision_node 和 launch 统一管理）
- 移除 spawn_boxes_node 中的 `/palletizing/detected_blocks` 发布
- 改为发布 `/palletizing/spawn_positions`（调试用）

---

## 四、实现步骤

### Step 1：修复 vision_node 检测参数

修改文件：`vision_node.py`

| 参数 | 旧值 | 新值 | 原因 |
|------|------|------|------|
| ROI_X_MIN | 0.28 | 0.20 | 覆盖 spawn 区域 |
| ROI_X_MAX | 0.55 | 0.60 | 覆盖 spawn 区域 |
| ROI_Y_MIN | -0.28 | -0.35 | 覆盖 spawn 区域 |
| ROI_Y_MAX | -0.02 | 0.00 | 覆盖 spawn 区域 |
| HEIGHT_MIN | 0.035 | 0.015 | 允许低高度物料块点通过 |
| AREA_MIN | 300 | 150 | 降低最小面积阈值 |

添加诊断：在 ROI 裁剪后输出 z 值直方图（0~0.10m，每 0.01m 一个 bin）

### Step 2：修复 spawn_boxes 话题冲突

修改文件：`spawn_boxes_node.py`

- `/palletizing/detected_blocks` → `/palletizing/spawn_positions`
- 移除 camera_link TF 发布
- 移除 ArUco 相关代码（纯视觉方案不需要）

### Step 3：修复注释

修改文件：`vision_node.py`, `vision_palletizing.launch.py`

- optical_frame 注释从 "pitch=π" 改为 "pitch=π/2"

### Step 4：验证视觉检测

启动系统，确认 vision_node 输出：
- `Detected N blocks: box_0:(x,y) box_1:(x,y) ...`
- 无 `Block points too few` 警告
- 无 `ROI too few points` 警告

### Step 5：端到端测试

通过 launch 文件启动完整系统，验证码垛任务：
```bash
ros2 launch aubo_palletizing vision_palletizing.launch.py
```

---

## 五、数据流架构

```
Gazebo
  ├─ /pick_camera/rgb/image_raw (BEST_EFFORT)
  ├─ /pick_camera/depth/image_raw (BEST_EFFORT)
  ├─ /pick_camera/rgb/camera_info (RELIABLE)
  └─ /pick_camera/depth/camera_info (RELIABLE)
       │
       ▼
vision_node (aubo_rgbd_vision)
  ├─ 订阅: rgb + depth + camera_info
  ├─ 深度图反投影 → world 坐标点云
  ├─ ROI 裁剪 + 高度分割 + heightmap + 连通域
  ├─ 发布: /palletizing/detected_blocks (PoseArray)
  ├─ 发布: /pick_camera/rgb/image_relay (RELIABLE 中继)
  ├─ 发布: /pick_camera/depth/image_relay (RELIABLE 中继)
  └─ 发布: /palletizing/debug/* (调试图像)
       │
       ▼
palletizing_task_node
  ├─ 订阅: /palletizing/detected_blocks
  ├─ use_vision=True → 使用视觉坐标
  ├─ 11步状态机: GO_HOME → PRE_GRASP → GRASP → ATTACH →
  │              LIFT → PRE_PLACE → PLACE → DETACH → RETREAT
  └─ MoveIt2 规划 + 执行
```

---

## 六、关键参数调优指南

### 6.1 ROI 范围

ROI 必须覆盖所有物料块的 spawn 位置。当前 spawn 范围：
- X: [0.25, 0.55]
- Y: [-0.30, -0.05]

建议 ROI 留 5cm 余量：
- X: [0.20, 0.60]
- Y: [-0.35, 0.00]

### 6.2 高度阈值

| 参数 | 含义 | 建议值 | 说明 |
|------|------|--------|------|
| HEIGHT_MIN | 物料块最低高度 | 0.015m | 低于此值视为地面 |
| HEIGHT_MAX | 物料块最高高度 | 0.080m | 高于此值视为异常 |

物料块放在地面上：中心 z=0.03m，顶面 z=0.06m。地面 z≈0m。

### 6.3 连通域面积

物料块 0.06m × 0.06m，heightmap 分辨率 0.002m：
- 理论面积：30×30 = 900 像素
- 考虑边缘和噪声：300~1800 像素

### 6.4 深度过滤范围

相机高度 1.14m，pitch=π/2 垂直朝下：
- 地面深度 ≈ 1.14m
- 物料块深度 ≈ 1.08m
- 机械臂深度 ≈ 0.4~0.8m

```python
valid = (depth_m > 0.1) & (depth_m < 2.0)  # 当前，合理
```

---

## 七、测试验证清单

### 7.1 视觉检测验证

- [ ] vision_node 启动后 TF 正确：`t=(0.580,-0.150,1.140), q=(0.000,0.707,0.000,0.707)`
- [ ] 深度数据 100% 有效：`finite>0.01=307200, inf=0`
- [ ] ROI 内有足够点云：`ROI points > 1000`
- [ ] 物料块点云充足：`Block points > 100`
- [ ] 检测到物料块：`Detected N blocks`
- [ ] 坐标合理：`z ≈ 0.03m`，`x/y 在 spawn 范围内`

### 7.2 码垛任务验证

- [ ] palletizing_task_node 收到视觉数据：`Vision detected`
- [ ] 无 fallback：无 `vision data stale` 警告
- [ ] 机械臂移动到正确位置：pre_grasp 坐标与视觉一致
- [ ] 吸盘成功 attach
- [ ] 物料块成功搬运到 place 位置
- [ ] 4 个物料块全部完成

### 7.3 调试工具

```bash
# 查看相机画面
ros2 run aubo_palletizing adjust_camera

# 查看检测结果
ros2 topic echo /palletizing/detected_blocks

# 查看 TF
ros2 run tf2_ros tf2_echo world pick_rgbd_camera_optical_frame

# 查看深度图统计
ros2 topic hz /pick_camera/depth/image_raw

# 查看 spawn 位置
ros2 topic echo /palletizing/spawn_positions
```

---

## 八、风险与应对

| 风险 | 影响 | 应对 |
|------|------|------|
| 深度图噪声导致物料块边缘不清晰 | 检测位置偏移 | 形态学开闭运算 + 面积过滤 |
| 物料块紧邻导致连通域合并 | 两个 box 被识别为一个 | 调整 MIN_BOX_DISTANCE 或使用分水岭算法 |
| 机械臂遮挡物料块 | 部分物料块不可见 | 先检测再运动，或调整相机位置避开机械臂 |
| 深度值跳变 | z 坐标不稳定 | 多帧平均或中值滤波 |
| spawn 位置超出 ROI | 物料块不可见 | 扩大 ROI 或限制 spawn 范围 |
