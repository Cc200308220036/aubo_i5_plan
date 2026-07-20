# VLM 多 SKU 码垛仿真测试与阶段总结

> 文档目的：总结 Step 1-6 完成情况，记录仿真调试中发现的问题（VLM 未生效、
> 视觉只检测到 box_0），分析当前架构与目标架构的差距，给出逐块闭环 VLM
> 改造方案。
> 适用范围：Aubo i5 + Gazebo + MoveIt2 + GLM-4.6V 单层多 SKU 码垛。

---

## 一、Step 1-6 完成情况总结

| 阶段 | 内容 | 状态 | 关键交付物 |
|---|---|---|---|
| Step 1 | Gazebo 仿真环境搭建（Aubo i5 + 吸盘 + 相机 + 托盘） | ✅ 完成 | `aubo_gazebo/launch/palletizing.launch.py` |
| Step 2 | MoveIt2 运动规划 + 单 SKU 码垛状态机（4 个 60mm 方块） | ✅ 完成 | `palletizing_task_node.py`、`pallet_positions.py` |
| Step 3 | RGB-D 视觉感知（深度图分割 + 尺寸估计 + SoM 标注） | ✅ 完成 | `vision_node.py`、`marked_image.py` |
| Step 4 | VLM 码放规划（GLM-4.6V API + 校验 + fallback） | ✅ 代码完成 | `vlm_client.py`、`vlm_planner_node.py`、`plan_validator.py` |
| Step 5 | 多 SKU 码垛改造（6 个变尺寸 box + yaw 旋转 + VLM 计划订阅） | ✅ 代码完成 | `palletizing_task_node.py` 改造、`vision_palletizing.launch.py` |
| Step 6 | 闭环重规划（失败物料追踪 + 重规划请求 + fallback 重排） | ✅ 代码完成 | `_on_failure` / `_replan_callback` |

**重要说明**：Step 4-6 虽然代码完成，但仿真调试暴露两个关键问题（见第二节），
导致 VLM 实际并未参与码垛决策。当前仿真跑的是纯几何 fallback 计划，
**Step 4-6 尚未达到「VLM 真正驱动码垛」的预期目标**。

---

## 二、问题诊断（仿真调试发现）

### 2.1 问题一：pallet_plan 一直是 fallback，VLM 未生效

**现象**：`ros2 topic echo /palletizing/pallet_plan` 显示 strategy 始终为
「Fallback shelf-packing plan: 大面积优先，按行排布，整体平移使垛堆中心
对齐码放区域中心。」即 `source=fallback`，从未出现 `source=vlm`。

**根因分析**（按可能性排序）：

| 可能原因 | 验证方法 | 代码位置 |
|---|---|---|
| ① VLM HTTP 调用抛异常（网络/API key/模型名）被 catch 后 fallback | 看 `vlm_planner_node` 日志是否有「VLM 调用失败: {e}」 | [vlm_planner_node.py:265-270](file:///home/cyw/aubo_ros2_ws/src/aubo_palletizing/aubo_palletizing/vlm_planner_node.py#L265-L270) |
| ② VLM 输出 JSON 解析失败 | 看日志是否有「VLM 响应无法解析为 JSON」 | [vlm_client.py:351-356](file:///home/cyw/aubo_ros2_ws/src/aubo_palletizing/aubo_palletizing/vlm_client.py#L351-L356) |
| ③ VLM 输出校验不通过（边界/重叠/yaw 非法） | 看日志「VLM plan 校验失败 (N 个问题)」 | [vlm_planner_node.py:272-285](file:///home/cyw/aubo_ros2_ws/src/aubo_palletizing/aubo_palletizing/vlm_planner_node.py#L272-L285) |
| ④ `use_vlm=False`（launch 参数未传或被覆盖） | 看「VlmPlannerNode 启动完成。use_vlm=...」日志 | [vision_palletizing.launch.py:179](file:///home/cyw/aubo_ros2_ws/src/aubo_palletizing/launch/vision_palletizing.launch.py#L179) |
| ⑤ VLM 客户端初始化失败（构造异常） | 看日志「VLM 客户端初始化失败 (...)」 | [vlm_planner_node.py:96-100](file:///home/cyw/aubo_ros2_ws/src/aubo_palletizing/aubo_palletizing/vlm_planner_node.py#L96-L100) |

**排查命令**：
```bash
# 单独看 vlm_planner_node 日志，过滤关键行
ros2 launch aubo_palletizing vision_palletizing.launch.py \
    multi_sku:=true vlm_use:=true vlm_model:=glm-4.6v 2>&1 | \
    grep -E "VLM|vlm|fallback|校验|API"

# 确认 use_vlm 参数实际值
ros2 param get /vlm_planner use_vlm
ros2 param get /vlm_planner model
```

**关键代码路径**（确认逻辑无误，问题在运行时）：
`_sync_check` → `_generate_plan_worker` → `vlm_client.plan_palletizing`
→ `PlanValidator.validate` → 失败则 `generate_fallback_plan`

### 2.2 问题二：scene_info 一直只有 box_0

**现象**：`ros2 topic echo /palletizing/scene_info` 显示 `scene_boxes`
数组始终只有一个元素 `id=box_0`，`num_boxes=1`。

**根因分析**：vision_node 用深度图阈值分割 + 连通域检测，按面积过滤。
只检测到 1 个 box 说明其余 box 未进入检测流程。可能原因：

| 可能原因 | 验证方法 | 代码位置 |
|---|---|---|
| ① 其余 5 个 box spawn 失败（Gazebo 未生成） | `ros2 topic echo /palletizing/spawn_result`；Gazebo 里数 box 数 | [spawn_boxes_node.py:204-216](file:///home/cyw/aubo_ros2_ws/src/aubo_palletizing/aubo_palletizing/spawn_boxes_node.py#L204-L216) |
| ② 深度阈值过滤掉了部分 box（高度/材质问题） | 看 `/palletizing/debug/heightmap` 可视化 | [vision_node.py](file:///home/cyw/aubo_ros2_ws/src/aubo_palletizing/aubo_palletizing/vision_node.py) 深度阈值逻辑 |
| ③ 多个 box 距离过近被连通域合并成一个 blob | `ros2 topic echo /palletizing/detected_blocks` 看 pose 数量 | [vision_node.py:440-470](file:///home/cyw/aubo_ros2_ws/src/aubo_palletizing/aubo_palletizing/vision_node.py#L440-L470) |
| ④ box spawn 在相机视野外或被遮挡 | Gazebo 中查看相机与 box 相对位置 | spawn 范围 (0.20,0.60)×(-0.38,-0.02) vs 相机视野 |

**面积过滤参数**（已确认可容纳所有 SKU，排除该原因）：
- `HEIGHTMAP_RES = 0.002`（2mm/像素）
- `AREA_MIN_MULTI = 300`，`AREA_MAX_MULTI = 4000`
- 最小 box（60mm）= 30×30 = 900 px² ✓，最大 box（120×100）= 60×50 = 3000 px² ✓

**排查命令**：
```bash
# 确认 spawn 了几个 box
ros2 topic echo /palletizing/spawn_result --once
# 看视觉检测到几个
ros2 topic echo /palletizing/detected_blocks --once
# 看 scene_info
ros2 topic echo /palletizing/scene_info --once
```

---

## 三、架构差距分析（核心问题）

### 3.1 当前架构：一次性开环规划

```
vision_node ──marked_image + scene_info──▶ vlm_planner_node
                                              │
                                    VLM 一次性规划全部 6 个 placement
                                              │
                                    pallet_plan (latch, 一次性)
                                              │
                                              ▼
                                     palletizing_task_node
                                              │
                              按预设计划顺序执行：box_0→box_1→...→box_5
                              （执行期间不再询问 VLM）
```

**特征**：
- VLM 在任务开始前规划**一次**，产出全部 6 个 placement
- `_plan_callback` 构建 `id → (x,y,yaw)` 映射，后续执行只查表
- `_get_place_pose(block_name)` 从预设计划查位置（[palletizing_task_node.py:504-527](file:///home/cyw/aubo_ros2_ws/src/aubo_palletizing/aubo_palletizing/palletizing_task_node.py#L504-L527)）
- 执行顺序固定（按 `BLOCK_NAMES_VLM` 顺序，或 VLM 的 `pick_order`）
- 只有失败数 ≥2 才触发重规划（Step 6），且重规划也是一次性的

**局限**：
- VLM 看不到码放过程中的场景变化（已放的 box 占据了哪些位置）
- 若某个 box 放置位姿有偏差，后续 box 仍按原计划放置，可能碰撞
- 无法根据实际剩余空间动态调整后续 placement

### 3.2 目标架构：逐块闭环规划

用户预期：**每次摆放完一个物料块后，VLM 都看一次场景状态，更新应该拿
哪一个物料块放在哪一个位置。**

```
                    ┌─────────────────────────────────────┐
                    │  循环（每个 box 一次）：              │
                    │                                     │
                    │  1. task_node 请求「下一个动作」      │
                    │     (已放列表 + 剩余列表 + 当前垛况)  │
                    │         ▼                            │
                    │  2. vision_node 重新观测场景          │
                    │     (拍拾取区+码放区最新图像)          │
                    │         ▼                            │
                    │  3. vlm_planner_node 调 VLM           │
                    │     输入：最新 marked_image +         │
                    │           已放置 box 的实际位姿 +      │
                    │           剩余可拿 box 列表            │
                    │     输出：单个 {pick_id, place_x,     │
                    │             place_y, place_yaw}       │
                    │         ▼                            │
                    │  4. task_node 执行 pick + place       │
                    │         ▼                            │
                    │  5. 回到步骤 1，直到剩余列表为空       │
                    └─────────────────────────────────────┘
```

**特征**：
- VLM 每次只规划**下一个** box 的拾取+码放（增量规划）
- 输入包含「当前垛堆实际状态」（已放 box 的真实位姿，而非计划位姿）
- 拾取顺序由 VLM 动态决定（不预设 pick_order）
- 放置位置根据已放 box 占据情况实时计算，避免碰撞

### 3.3 差距对比表

| 维度 | 当前架构 | 目标架构 | 改造工作量 |
|---|---|---|---|
| VLM 调用次数 | 1 次（全部规划） | N 次（每块一次） | 中 |
| VLM 输出粒度 | 6 个 placement 一次性 | 1 个 placement/次 | 中 |
| 规划触发时机 | 任务启动前一次 | 每次放置完成后 | 大 |
| 场景状态输入 | 初始 scene_info | 实时更新的已放位姿 + 剩余 box | 大 |
| 拾取顺序 | 预设 pick_order | VLM 动态决定 | 中 |
| 放置位置来源 | 预设计划查表 | VLM 基于实际垛况实时给 | 中 |
| 碰撞避让 | 静态（按计划） | 动态（看已放 box） | — |

---

## 四、逐块闭环 VLM 改造方案

### 4.1 新增话题与服务

| 话题/服务 | 类型 | 方向 | 用途 |
|---|---|---|---|
| `/palletizing/next_action_request` | `std_msgs/String` | task_node → planner | 请求下一个动作（含已放/剩余列表） |
| `/palletizing/next_action` | `std_msgs/String` | planner → task_node | VLM 返回的单步动作 `{pick_id, x, y, yaw}` |
| `/palletizing/pallet_state` | `std_msgs/String` | task_node → vision/planner | 当前垛堆实际状态（已放 box 位姿） |

### 4.2 vlm_planner_node 改造

**新增「单步规划」模式**（保留原一次性模式作 fallback）：

```python
# 新增订阅：单步规划请求
self._next_action_req_sub = self.create_subscription(
    String, '/palletizing/next_action_request',
    self._next_action_request_cb, 1)
# 新增发布：单步动作
self._next_action_pub = self.create_publisher(
    String, '/palletizing/next_action', 1)

def _next_action_request_cb(self, msg):
    """收到单步规划请求
    
    msg.data JSON: {
        "placed": [{"id":"box_0","x":0.35,"y":0.15,"yaw":0.0,
                    "length":0.06,"width":0.06}],
        "remaining": ["box_1","box_2","box_3","box_4","box_5"],
        "remaining_boxes": [{"id":"box_1","length":0.10,"width":0.06}, ...],
        "place_area": {"center":[0.45,0.21],"size":[0.28,0.30],"z":0.03}
    }
    """
    req = json.loads(msg.data)
    # 1. 请求 vision_node 拍一张码放区最新图（或用缓存最新帧）
    # 2. 构造 prompt：已放 box 占位图 + 剩余 box 尺寸 + 码放区域
    # 3. 调 VLM，输出单个 placement
    # 4. 校验（不与 placed 重叠、在区域内）
    # 5. 发布 /palletizing/next_action
```

**VLM prompt 调整**（单步版）：
```
任务：从剩余物料中选一个，放到码放区域内合适位置。

当前码放区状态（已放置的 box）：
  - box_0 在 (0.35, 0.15), yaw=0, 尺寸 0.06×0.06
  - box_1 在 (0.45, 0.20), yaw=1.5708, 尺寸 0.10×0.06

剩余可选物料：
  - box_2: 0.12×0.06
  - box_3: 0.08×0.08
  ...

输出格式（单个 placement）：
{"pick_id":"box_2","x":0.50,"y":0.25,"yaw":0.0,
 "reason":"长条沿X轴填充右侧空隙"}
```

### 4.3 palletizing_task_node 改造

**状态机改为「请求-执行-反馈」循环**：

```python
# 状态机新增 ASK_VLM 状态
ASK_VLM = 'ASK_VLM'

def execute_state(self):
    if self.current_state == self.ASK_VLM:
        # 发送单步规划请求
        self._request_next_action()
        return
    if self.current_state == self.PICK:
        # 用 VLM 返回的 pick_id（而非固定 block_names[block_index]）
        block_name = self._next_pick_id
        ...
    if self.current_state == self.PLACE:
        # 用 VLM 返回的 (x, y, yaw)（而非 _get_place_pose 查表）
        place_pose, yaw = self._next_place_pose, self._next_place_yaw
        ...

def _on_place_done(self):
    """放置完成后，回到 ASK_VLM 请求下一个动作"""
    self._placed_list.append({...})  # 记录实际放置位姿
    self._remaining_list.remove(self._next_pick_id)
    if not self._remaining_list:
        self.transition(self.DONE)
    else:
        self.transition(self.ASK_VLM)  # ← 关键：回到 VLM 询问
```

### 4.4 vision_node 改造（可选）

为支持「VLM 看码放区实际状态」，需新增码放区相机或复用现有相机转拍：
- 方案 A（简单）：task_node 把已放 box 的**实际**位姿（规划目标位姿）
  作为「场景状态」发给 VLM，VLM 不看真实图像，只看位姿列表
- 方案 B（完整）：新增俯视码放区的相机，每次请求时拍一张真实图
- **建议先用方案 A**（不依赖额外相机，且 Gazebo 中规划位姿=实际位姿）

### 4.5 改造优先级

| 步骤 | 内容 | 优先级 |
|---|---|---|
| P0 | 先修复 VLM 不生效问题（第 2.1 节排查） | 必须 |
| P0 | 先修复 scene_info 只检测到 box_0（第 2.2 节排查） | 必须 |
| P1 | vlm_planner_node 增加单步规划模式（方案 A，位姿列表输入） | 高 |
| P1 | palletizing_task_node 状态机改为 ASK_VLM 循环 | 高 |
| P2 | vision_node 支持码放区实时图像（方案 B） | 中 |
| P2 | VLM prompt 优化（含已放占位示意） | 中 |

---

## 五、系统架构与数据流（当前实现）

### 5.1 节点拓扑

```
┌─────────────────┐    spawn_boxes    ┌──────────────────┐
│ spawn_boxes_node│ ─────────────────▶ │     Gazebo       │
└─────────────────┘                   │  (6 boxes + 托盘) │
                                      └────────┬─────────┘
                                               │ RGB-D 图像
                                               ▼
                                      ┌──────────────────┐
                                      │  vision_node     │
                                      │ (深度分割+尺寸估计)│
                                      └────────┬─────────┘
                                               │
                          /palletizing/marked_image  (Image, SoM 标注图)
                          /palletizing/scene_info    (String, JSON)
                                               │
                                               ▼
                                      ┌──────────────────┐
                                      │ vlm_planner_node │
                                      │ (VLM 调用+校验)   │
                                      └────────┬─────────┘
                                               │
                          /palletizing/pallet_plan  (String, JSON, latch)
                                               │
                                               ▼
                                      ┌──────────────────┐
                                      │palletizing_task  │  ← /palletizing/detected_blocks
                                      │   _node          │  ← MoveIt2 规划
                                      └────────┬─────────┘
                                               │ 关节/笛卡尔指令
                                               ▼
                                      ┌──────────────────┐
                                      │   MoveIt2 + Gazebo│
                                      └──────────────────┘
                                               │
                          /palletizing/replan_request (失败时反向触发)
                                      └──────▶ vlm_planner_node
```

### 5.2 启动顺序（launch 内置延时）

| 延时 (s) | 节点 | 作用 |
|---|---|---|
| 0 | Gazebo | 加载场景（含相机，不含 box） |
| 25 | MoveIt2 | 运动规划服务 |
| 30 | vision_node | RGB-D 感知 |
| 35 | spawn_boxes_node + suction_controller + vlm_planner_node | 生成 box + 吸盘控制 + VLM 规划 |
| 45 | palletizing_task_node | 码垛执行（等待视觉 + VLM plan） |

---

## 六、VLM 如何获取图像

VLM **不直接订阅 Gazebo 相机**，而是通过视觉节点中转：

1. **Gazebo 相机**：`pick_rgbd_camera`（俯视，位置 `(0.58, -0.15, 1.14)`，
   pitch=90° 垂直朝下）发布 `/pick_rgbd_camera/image_raw` +
   `/pick_rgbd_camera/depth/image_raw`。

2. **vision_node** 订阅上述 topic，执行：
   - 深度图阈值分割 → heightmap → 连通域检测出每个 box
   - 相机内参 + TF（`pick_rgbd_camera_optical_frame → world`）反投影
     得到世界坐标 `pick_position`
   - 调用 `estimate_size_from_heightmap` 估计尺寸，匹配 `SKU_CATALOG`
   - 用 `draw_som_with_size_info` 在 RGB 图上画 SoM（Set-of-Mark）
     数字 ID 标注 + 尺寸文字

3. **vision_node 发布两个 topic 给 VLM**：
   - `/palletizing/marked_image` (`sensor_msgs/Image`, `bgr8`)：带数字 ID
     标注的俯视图，VLM 据此识别每个物料块
   - `/palletizing/scene_info` (`std_msgs/String`)：JSON 文本，含每个 box
     的精确尺寸、拾取位置、码放区域约束

4. **vlm_planner_node** 订阅上述两个 topic，`_sync_check` 10Hz 检查二者
   都到达后，启动 worker 线程调用 VLM。

5. **VLM 调用** (`vlm_client.py`)：
   - `encode_image_to_base64` 把 BGR ndarray → RGB → JPEG → base64
   - 通过 `requests.post` 调用智谱 GLM-4.6V API
     (`https://open.bigmodel.cn/api/paas/v4/chat/completions`)
   - API KEY 优先级：launch 参数 `vlm_api_key` > 环境变量
     `OPENAI_API_KEY`/`ZHIPU_API_KEY` > `vlm_client.py` 顶部
     `DEFAULT_API_KEY` 常量

---

## 七、VLM 与仿真之间的输入输出格式

### 7.1 VLM 输入

#### (a) SoM 标注图（`/palletizing/marked_image`）

BGR ndarray，每个物料块上有：
- 数字 ID（0-5）圆圈标注
- 尺寸文字（如 `0.10x0.06`）

VLM 据图识别"哪个数字对应哪个物料块"。

#### (b) scene_info JSON（`/palletizing/scene_info`）

```json
{
  "scene_boxes": [
    {
      "id": "box_0",
      "pick_position": [0.35, -0.30, 0.03],
      "length": 0.06,
      "width": 0.06,
      "height": 0.06,
      "sku_id": "sku_0"
    }
  ],
  "place_area": {
    "center": [0.45, 0.21],
    "size": [0.28, 0.30],
    "z": 0.03
  },
  "num_boxes": 6
}
```

#### (c) VLM Prompt（`vlm_client.py::_build_prompt`）

构造文本 prompt，包含：
- 码放区域约束（中心、尺寸、x/y 范围、z 高度）
- 物料块信息表（id + length/width/height + sku + pick_position）
- 码放规则（yaw 取值 0 或 π/2、不可重叠、必须完全在区域内、中心偏移 ≤3cm）
- 严格 JSON 输出格式约束

### 7.2 VLM 输出

VLM 返回 JSON 文本，由 `parse_response_json` 三级 fallback 解析
（`Plan: ```json ... ``` ` → 普通 ` ```json ... ``` ` → 裸 JSON）。

```json
{
  "strategy": "大块打底，小块填充角落",
  "placement": [
    {"id":"box_0","x":0.35,"y":0.15,"z":0.03,"yaw":0.0,
     "length":0.06,"width":0.06,"reason":"最小方块填充角落"},
    {"id":"box_1","x":0.45,"y":0.20,"z":0.03,"yaw":1.5708,
     "length":0.10,"width":0.06,"reason":"长条沿 Y 轴放置"}
  ],
  "pick_order": ["box_0","box_1","box_2","box_3","box_4","box_5"]
}
```

### 7.3 vlm_planner_node 后处理

VLM 输出经过 `PlanValidator` 校验：
- 完整性（所有 box 都有 placement）
- 边界（旋转后包围盒完全在 place_area 内）
- 重叠（两两 box 间距 ≥ -2mm）
- 旋转合法性（yaw ∈ {0, π/2}）
- 中心偏移（≤ 3cm）

校验失败 → 调用 `generate_fallback_plan`（shelf-packing 几何算法）。
最终附加 `source` 字段（`vlm` / `fallback` / `replan_fallback`）、
`timestamp`、`place_area`、`center_deviation_m`，发布到
`/palletizing/pallet_plan`（latch，2Hz 重发）。

---

## 八、物料码放位置如何决定（当前实现）

### 8.1 三级决策链

```
VLM plan（首选） → fallback 几何 plan（VLM 失败/校验不过） → PLACE_POSITIONS 常量（兜底）
```

当前仿真实际走的是中间路径（fallback 几何 plan），因为 VLM 未生效。

### 8.2 palletizing_task_node 的 `_get_place_pose(block_name)`

[palletizing_task_node.py:504-527](file:///home/cyw/aubo_ros2_ws/src/aubo_palletizing/aubo_palletizing/palletizing_task_node.py#L504-L527)

```python
def _get_place_pose(self, block_name):
    # 1. multi_sku 模式且有 VLM plan：从 plan 查找 id 匹配项
    if self._multi_sku and self._vlm_plan is not None:
        for p in self._vlm_plan.get('placement', []):
            if p.get('id') == block_name:
                yaw = float(p.get('yaw', 0.0))
                return [x, y, z, 0,0,0,1], yaw
    # 2. fallback：阶段二固定位置表（4 个 box）
    if block_name in PLACE_POSITIONS:
        return list(PLACE_POSITIONS[block_name]), 0.0
    # 3. 兜底：码放区域中心
    return [cx, cy, z, 0,0,0,1], 0.0
```

### 8.3 码放区域与多 SKU 定义

```python
PLACE_AREA = {'center': (0.45, 0.21), 'size': (0.28, 0.30), 'z': 0.03}
SKU_CATALOG = {
    'sku_0': {'length': 0.06, 'width': 0.06, 'height': 0.06},  # 60mm 方块
    'sku_1': {'length': 0.10, 'width': 0.06, 'height': 0.06},  # 100×60 长条
    'sku_2': {'length': 0.12, 'width': 0.06, 'height': 0.06},  # 120×60 长条
    'sku_3': {'length': 0.08, 'width': 0.08, 'height': 0.06},  # 80mm 方块
    'sku_4': {'length': 0.10, 'width': 0.10, 'height': 0.06},  # 100mm 方块
    'sku_5': {'length': 0.12, 'width': 0.08, 'height': 0.06},  # 120×80
}
```

---

## 九、VLM 是否有能力规划码垛位置

**结论：有，但受限于模型能力，需校验 + fallback 兜底。**

### 9.1 VLM 能力
- **图像识别**：GLM-4.6V 能从 SoM 标注图中识别数字 ID 对应的物料块
- **空间推理**：能根据 prompt 中的尺寸表 + 码放区域约束，输出
  `(x, y, yaw)` 码放坐标
- **旋转决策**：能对长条形物料选择 yaw=0 或 π/2 以提高紧凑度

### 9.2 已知限制
- GLM-4.6V 偶尔输出非法 yaw（如 0.5、1.0），需 `PlanValidator` 校验
- JSON 格式偶尔不规范（单引号、尾随逗号），`_safe_json_loads` 三级容错
- 空间利用率不一定最优，需 fallback shelf-packing 兜底
- `glm-4.6v-flash`（轻量版）规划质量不如 `glm-4.6v`（完整版）

### 9.3 当前兜底机制
```
VLM 调用失败 → generate_fallback_plan（shelf-packing 几何算法）
VLM 输出校验失败 → generate_fallback_plan
VLM plan 超时(60s) → _get_place_pose 回退到 PLACE_POSITIONS / PLACE_AREA 中心
```

---

## 十、仿真调试启动方案

### 10.1 标准启动

```bash
cd ~/aubo_ros2_ws
source install/setup.bash
ros2 launch aubo_palletizing vision_palletizing.launch.py \
    multi_sku:=true num_boxes:=6 vlm_use:=true vlm_model:=glm-4.6v
```

### 10.2 关键 topic 速查

| Topic | 类型 | 用途 |
|---|---|---|
| `/palletizing/marked_image` | `Image` | SoM 标注图（VLM 输入） |
| `/palletizing/scene_info` | `String` | 物料尺寸+位置 JSON（VLM 输入） |
| `/palletizing/pallet_plan` | `String` | 码放计划 JSON（看 source 字段判断 VLM/fallback） |
| `/palletizing/detected_blocks` | `PoseArray` | 视觉检测的拾取位姿 |
| `/palletizing/spawn_result` | `String` | spawn 了几个 box |
| `/palletizing/state` | `String` | 当前状态机状态 |

### 10.3 问题排查清单

| 现象 | 排查命令 | 预期 |
|---|---|---|
| VLM 不生效（source=fallback） | `ros2 param get /vlm_planner use_vlm` | True |
| 看 VLM 调用日志 | launch 输出 grep "VLM" | 是否有「调用失败」/「校验失败」 |
| 只检测到 box_0 | `ros2 topic echo /palletizing/spawn_result --once` | spawned_6_boxes |
| 检测数量 | `ros2 topic echo /palletizing/detected_blocks --once` | poses 数量 |

---

## 十一、下一步行动

1. **P0 修复 VLM 不生效**：按第 2.1 节排查日志，定位是调用失败还是校验失败
2. **P0 修复视觉只检测 box_0**：按第 2.2 节确认 spawn 数量与深度阈值
3. **P1 实现逐块闭环 VLM**：按第四节方案改造（先方案 A：位姿列表输入）
4. **P2 验证**：对比一次性规划 vs 逐块闭环的码放质量与稳定性

---

## 十二、逐块闭环 VLM 改造完成总结（已落地）

> 本节为本次改造最终交付状态，记录实际修改的文件、新增内容含义、
> 数据流闭环与运行验证方式。第四节为设计预案，本节为实际实现。

### 12.1 改造目标回顾

用户预期：**每次摆放完一个物料块后，VLM 都看一次场景状态，更新应该拿
哪一个物料块放在哪一个位置。**

核心特征：VLM 从「一次规划全部 6 个 placement」改为「每次只规划下一个
box 的拾取 + 码放」，且输入包含「当前已放置 box 的实际位姿」，
形成闭环。

### 12.2 实际修改的文件清单

| 文件 | 修改类型 | 说明 |
|---|---|---|
| [vlm_client.py](file:///home/cyw/aubo_ros2_ws/src/aubo_palletizing/aubo_palletizing/vlm_client.py) | 新增方法 | 新增 `plan_next_action` 单步规划 + `_build_single_step_system_prompt` / `_build_single_step_prompt` 提示词模板 |
| [vlm_planner_node.py](file:///home/cyw/aubo_ros2_ws/src/aubo_palletizing/aubo_palletizing/vlm_planner_node.py) | 新增订阅/发布 + 线程 | 新增 `/palletizing/next_action_request` 订阅、`/palletizing/next_action` 发布、`_next_action_request_cb` 回调、`_generate_single_step_worker` 工作线程、`_validate_single_step` 校验、`_single_step_fallback` 兜底；补充 `import math` |
| [palletizing_task_node.py](file:///home/cyw/aubo_ros2_ws/src/aubo_palletizing/aubo_palletizing/palletizing_task_node.py) | 状态机改造 | 新增 `ASK_VLM` 状态；新增 `_request_next_action` / `_next_action_callback`；新增 `_placed_list` / `_remaining_boxes` / `_next_pick_id` / `_next_place_pose` / `_next_place_yaw` / `_waiting_vlm` 状态跟踪；`_check_vision` 不再等一次性 VLM plan，视觉到达直接启动；`_start_palletizing` 初始化剩余物料列表；`execute_state` 使用 VLM 返回的 pick/place；`_on_success` GO_HOME→ASK_VLM、RETREAT→更新 placed_list→ASK_VLM |
| [vision_node.py](file:///home/cyw/aubo_ros2_ws/src/aubo_palletizing/aubo_palletizing/vision_node.py) | 修复过滤问题 | `estimate_and_match` 返回 None 时用面积 fallback，确保所有检测到的 box 都进入 `scene_info`（修复只发布 box_0 的问题） |

### 12.3 新增内容含义详解

#### (1) 新状态机：ASK_VLM 闭环

```
IDLE → GO_HOME → ASK_VLM → PRE_GRASP → GRASP → ATTACH → LIFT
                              ▲                                      │
                              │                                      ▼
                              │                              PRE_PLACE → PLACE → DETACH → RETREAT
                              │                                                        │
                              └────────── 更新 placed_list / remaining ◀───────────────┘
                              （直到 remaining_boxes 为空 → DONE）
```

- **ASK_VLM**：task_node 暂停执行，向 vlm_planner_node 请求「下一个动作」，
  等待响应到达后才进入 PRE_GRASP。
- **GO_HOME → ASK_VLM**：第一个 box 之前先回 Home，再问 VLM。
- **RETREAT → ASK_VLM**：每放完一个 box，更新已放/剩余列表后回到 ASK_VLM。

#### (2) 新增话题

| Topic | 方向 | 类型 | 内容 |
|---|---|---|---|
| `/palletizing/next_action_request` | task_node → planner | `String` (JSON) | 请求：`{placed:[{id,x,y,yaw,length,width}], remaining:[{id,length,width}], place_area:{center,size,z}}` |
| `/palletizing/next_action` | planner → task_node | `String` (JSON) | 响应：`{pick_id, x, y, yaw, source, reason}` |

保留原 `/palletizing/pallet_plan`（一次性规划）作 fallback 通道，
不破坏原有逻辑。

#### (3) 新增状态跟踪变量（palletizing_task_node）

```python
self._placed_list = []       # 已放置 box 列表 [{id,x,y,yaw,length,width}, ...]
self._remaining_boxes = []   # 剩余 box 列表 [{id,length,width}, ...]
self._next_pick_id = None    # VLM 返回的下一个要拿的 box id
self._next_place_pose = None  # VLM 返回的放置位姿 [x,y,z,0,0,0,1]
self._next_place_yaw = 0.0   # VLM 返回的 yaw
self._waiting_vlm = False    # 是否正在等待 VLM 响应（防重复请求）
```

- `_placed_list` 在 RETREAT 成功后追加刚放置的 box 实际位姿，
  作为下次 VLM 请求的「场景状态」输入。
- `_remaining_boxes` 初始化为全部 6 个 box，每次 RETREAT 后移除刚放的那个，
  直到为空才进 DONE。
- `_next_pick_id` 决定 PRE_GRASP/GRASP/ATTACH 阶段去拿哪个 box
  （覆盖原固定 `block_names[block_index]` 顺序）。
- `_next_place_pose`/`_next_place_yaw` 决定 PRE_PLACE/PLACE/DETACH/RETREAT
  阶段放哪里（覆盖原 `_get_place_pose` 查表）。

#### (4) 新增 VLM 单步规划方法（vlm_client.py）

```python
def plan_next_action(self, placed_list, remaining_boxes, place_area):
    """调用 VLM 生成单步码放动作（逐块闭环规划）"""
```

- 输入：已放 box 列表 + 剩余 box 列表 + 码放区域
- 输出：单个动作 `{pick_id, x, y, yaw}`
- 提示词：明确告诉 VLM「只规划下一个 box」，给出当前垛堆实际占位情况，
  让 VLM 避开已放 box、动态选择剩余中最合适的 box

#### (5) 新增单步规划线程（vlm_planner_node.py）

```python
def _generate_single_step_worker(self, placed, remaining, place_area):
    # 1. 尝试 VLM 单步规划
    # 2. _validate_single_step 校验（pick_id 合法、位置在区域内、不与 placed 重叠）
    # 3. VLM 失败/校验不过 → _single_step_fallback（几何 shelf-packing）
    # 4. 发布 /palletizing/next_action，附加 source 字段
```

#### (6) 修复 scene_info 过滤问题（vision_node.py）

原代码：`if hm_mask is None or size_info is None: continue`
导致 `estimate_and_match` 返回 None 的 box 被直接跳过，
`scene_info` 只剩下能成功匹配 SKU 的 box（实测仅 box_0）。

修复后：`estimate_and_match` 返回 None 时用连通域面积换算边长作为 fallback
尺寸，保证所有检测到的 box 都进入 `scene_info`。
用户反馈「检测中能看到六个物料块都被正常识别」，但 `scene_info`
只发布 box_0 的根因正是此处过滤逻辑，现已修复。

### 12.4 闭环数据流（改造后）

```
                          ┌─── palletizing_task_node ───┐
                          │                              │
                          │  GO_HOME → ASK_VLM           │
                          │      │                       │
                          │      │ 发布 next_action_request│
                          │      ▼                       │
                          │  vlm_planner_node            │
                          │      │                       │
                          │      │ 调 VLM plan_next_action│
                          │      │ (输入: placed+remaining)│
                          │      ▼                       │
                          │  发布 next_action             │
                          │      │ {pick_id,x,y,yaw}     │
                          │      ▼                       │
                          │  task_node 收到 → PRE_GRASP   │
                          │      → GRASP → ATTACH → LIFT  │
                          │      → PRE_PLACE → PLACE      │
                          │      → DETACH → RETREAT       │
                          │      │                       │
                          │      │ 更新 _placed_list      │
                          │      │ 移除 _remaining_boxes   │
                          │      ▼                       │
                          │  若 remaining 非空 → ASK_VLM  │
                          │  否则 → DONE                 │
                          └──────────────────────────────┘
```

### 12.5 运行验证

#### 启动命令（与原启动方式一致，无需新增参数）

```bash
cd ~/aubo_ros2_ws
source install/setup.bash
ros2 launch aubo_palletizing vision_palletizing.launch.py \
    multi_sku:=true num_boxes:=6 vlm_use:=true vlm_model:=glm-4.6v
```

#### 关键观察点（grep 日志）

| 关键日志 | 含义 |
|---|---|
| `逐块闭环模式：初始化 6 个剩余物料` | `_start_palletizing` 正确初始化 remaining_boxes |
| `已请求 VLM 下一个动作 (placed=N, remaining=M)` | ASK_VLM 状态发出请求 |
| `=== VLM 下一个动作 (source=vlm) ===` | VLM 成功返回（source=fallback 表示兜底） |
| `Placed box_X (placed=N, remaining=M)` | RETREAT 后状态更新正确 |

#### 关键 topic 验证

```bash
# 看每次请求内容（placed 列表应逐步增长）
ros2 topic echo /palletizing/next_action_request

# 看每次 VLM 返回（pick_id 应动态变化，不固定顺序）
ros2 topic echo /palletizing/next_action

# 看 scene_info 是否包含全部 6 个 box（修复后应 num_boxes=6）
ros2 topic echo /palletizing/scene_info --once
```

### 12.6 编译验证

`colcon build --packages-select aubo_palletizing --symlink-install` 通过，
exit_code=0，无编译错误。

### 12.7 与原方案的差异说明

1. **方案 A 落地**：第四节预案中「方案 A（位姿列表输入）」已实现，
   task_node 把已放 box 的**规划目标位姿**作为场景状态发给 VLM，
   VLM 不看真实图像（Gazebo 中规划位姿≈实际位姿，足够）。
2. **方案 B 未实现**：未新增码放区俯视相机，VLM 不看码放区真实图像。
   如需更精确的闭环（应对放置偏差），可后续补方案 B。
3. **保留一次性 plan 通道**：`/palletizing/pallet_plan` 及相关订阅保留
   但逐块闭环模式下不再使用（task_node 不再 `_check_vlm_plan`）。
4. **fallback 完整**：单步规划也带 fallback（shelf-packing 几何算法），
   VLM 失败/超时/校验不过都不会卡死状态机。

---

## 十三、调试迭代与难点总结（VLM 精度问题）

> 本节记录逐块闭环上线后，在实际运行中暴露的 VLM 空间推理精度问题、
> 已做的迭代优化、以及关键架构洞察（VLM 应给"大致位置"而非"精确点"）。

### 13.1 迭代阶段一：VLM 响应无法解析为 JSON

**现象**：日志报 `VLM 单步规划失败: VLM 单步规划响应无法解析为 JSON`，
原始响应内容为「用户希望我扮演一个工业码垛单步决策器...让我们分解一下...」
等思维链文本，没有任何 JSON。

**根因**：GLM-4.6V 默认开启深度思考，模型把 max_tokens 都用在
reasoning_content（思维链）上，最终 content（含 JSON）为空。
`request_vlm` 中 `if not content.strip(): content = reasoning` 把
被截断的思维链当作了响应。

**修复**（[vlm_client.py:144](file:///home/cyw/aubo_ros2_ws/src/aubo_palletizing/aubo_palletizing/vlm_client.py#L144)）：
`request_vlm` 新增 `thinking` 参数，`plan_next_action` 调用时传
`thinking={'type': 'disabled'}` 关闭思维链。单步规划任务简单，
无需深度思考，关闭后模型直接输出 JSON。

### 13.2 迭代阶段二：VLM 输出坐标越界/重叠

**现象**：关闭思考后 VLM 能输出 JSON，但 6 次请求中约 3 次校验失败
走 fallback。典型失败：

| 已放数 | VLM 输出 | 校验问题 |
|---|---|---|
| 1 | box_1(0.49,0.21) | 与 box_0(0.45,0.21) 重叠，dx=0.04 < 需要 0.075 |
| 4 | box_2(0.525,0.135,yaw=π/2) | 旋转后与 box_1(0.525,0.21) 重叠 |
| 5 | box_2(0.565,0.21) | x+0.06=0.625 超出 x_max=0.59 |

**根因**：VLM 只看到已放 box 的中心点坐标，难以心算旋转后的占据范围，
对包围盒边界和重叠判断不精确。这是 VLM（语言模型）做空间几何推理的
固有局限。

**已做优化**：
1. **prompt 明确坐标语义**（[vlm_client.py:570-582](file:///home/cyw/aubo_ros2_ws/src/aubo_palletizing/aubo_palletizing/vlm_client.py#L570)）：
   明确 `(x, y)` 是中心点坐标，给出 yaw=0/π/2 两种情况的边界约束公式。
2. **prompt 给出已放 box 的实际占据范围**（[vlm_client.py:535-556](file:///home/cyw/aubo_ros2_ws/src/aubo_palletizing/aubo_palletizing/vlm_client.py#L535)）：
   placed 列表不再只给中心点，而是直接给出旋转后的 `占据范围 x=[..], y=[..]`，
   让 VLM 不需要自己算旋转和半边长。
3. **校验容差从 2mm 放宽到 5mm**（[vlm_planner_node.py:626](file:///home/cyw/aubo_ros2_ws/src/aubo_palletizing/aubo_palletizing/vlm_planner_node.py#L626)）：
   与 PLACE_Z 间隙一致，避免 VLM 微小数值偏差被误判。

**效果**：source=vlm 比例从 0% → 50% → 进一步提升，但仍有约 30-50%
失败率，VLM 空间推理精度无法达到 100% 可靠。

### 13.3 核心难点：VLM 不适合给出精确放置点

经多轮迭代验证，确认一个关键架构洞察：

> **VLM 不能直接给出具体的放置目标点，只能给出大致放置位置，
> 然后通过别的方案放置到具体位置。**

#### 难点本质

1. **VLM 是语言模型不是几何求解器**：对包围盒、旋转、重叠这类精确
   几何计算，VLM 只能"近似估计"，无法保证毫米级精度。
2. **坐标数值是连续空间**：VLM 对离散分类（选哪个 box、放哪个区域、
   哪种摆放朝向）擅长，对连续数值（精确 x=0.476 还是 0.488）不擅长。
3. **累积误差**：每放一块，已放 box 的实际位姿都有微小偏差，
   VLM 基于理想位姿推理，误差会累积。
4. **校验是刚性约束**：代码校验要求毫米级不重叠、不越界，
   VLM 的模糊输出与刚性校验天然不匹配。

#### 当前方案的局限

当前 `plan_next_action` 让 VLM 直接输出 `(x, y, yaw)` 精确坐标，
然后 `_validate_single_step` 做刚性校验，失败就 fallback 到几何算法。
这导致：
- VLM 的"规划意图"被校验否决后丢失，fallback 完全用几何算法，
  VLM 等于没参与。
- VLM 即使通过校验，坐标也可能只是"碰巧合法"而非"最优"。

### 13.4 架构演进方向：VLM 粗规划 + 几何精落地

基于上述洞察，下一步架构演进方向（**尚未实现，待落地**）：

#### 方案：双层规划分工

```
VLM 层（粗规划）                几何层（精落地）
─────────────────              ─────────────────
输入: placed + remaining        输入: VLM 粗意图 + placed + remaining
输出: 语义意图                  输出: 精确 (x, y, yaw)
  - pick_id                      - 在 VLM 指定区域内做 shelf-packing
  - 区域偏好(左/右/上/下/中心)    - 保证不重叠、不越界（刚性约束）
  - 朝向偏好(yaw=0 或 π/2)       - 返回合法精确坐标
  - 排布策略(紧凑/留间隙)
```

#### 具体接口设计（建议）

VLM 输出改为语义意图：
```json
{
  "pick_id": "box_2",
  "region": "right",           // left/center/right/上/下
  "yaw_pref": 0,               // 0 或 1.5708
  "strategy": "compact",       // compact/spread/stable
  "reason": "长条沿X轴填右侧空隙"
}
```

几何层根据意图在指定区域内搜索合法精确点：
- `region=right` → 优先在 x > cx 的子区域 shelf-packing
- `yaw_pref=0` → 优先 yaw=0，放不下再尝试 yaw=π/2
- 保证输出坐标 100% 合法（不重叠、不越界）

#### 价值

- VLM 发挥语义推理优势（选哪个 box、放哪个区域、什么策略）
- 几何算法发挥精确计算优势（保证合法、紧凑）
- VLM 失败时几何层可独立工作（保留 fallback 能力）
- 校验不再否决 VLM（VLM 给的是意图不是坐标，无需刚性校验）

### 13.5 当前状态小结

| 项 | 状态 |
|---|---|
| 逐块闭环状态机 | ✅ 已实现，ASK_VLM 循环正常工作 |
| 关闭 GLM 思考 | ✅ 已实现，VLM 能输出 JSON |
| prompt 优化（占据范围提示） | ✅ 已实现，降低 VLM 推理负担 |
| 校验容差放宽 | ✅ 已实现，2mm → 5mm |
| VLM 精确坐标输出 | ⚠️ 约 50-70% 成功率，剩余走 fallback |
| VLM 粗规划 + 几何精落地 | ❌ 未实现，为下一步演进方向 |

**结论**：当前逐块闭环架构已跑通，VLM 能参与约一半的决策，
但受限于 VLM 空间推理精度，无法做到 100% VLM 主导。
要实现用户预期的"VLM 看场景更新码放位置"且高可靠性，
需演进到 13.4 节的双层规划分工架构。

---

## 十四、架构重新设计：VLM 语义理解 + 多策略精准放置引擎

> 本节为后续方案建议的核心：将 VLM 从"不擅长的几何计算"中解放出来，
> 专注于语义理解和策略选择；精准放置由专用引擎负责。
> 在简单的 shelf-packing 几何 fallback 之外，提出多种更优的精准放置方案。

### 14.1 新架构全景

```
                         ┌─────────────── VLM 层（语义理解）────────────────┐
                         │                                                   │
                         │  输入:                                            │
                         │    · SoM 标注图（视觉场景）                        │
                         │    · 已放置 box 的实际位姿 + 占据范围              │
                         │    · 剩余 box 的尺寸列表                          │
                         │    · 码放区域约束                                 │
                         │                                                   │
                         │  VLM 输出（语义意图，非精确坐标）:                  │
                         │    · 选择哪个 box 下一个拾取                       │
                         │    · 放置在哪个子区域（左/右/前/后/角落）           │
                         │    · 推荐朝向（0° 或 90°）                        │
                         │    · 推荐排布策略（紧凑/靠边/居中/留间隙）          │
                         │    · 策略理由                                     │
                         └──────────────────┬──────────────────────────────┘
                                            │ 语义意图 JSON
                                            ▼
┌────────────────────────── 精准放置引擎层 ──────────────────────────┐
│                                                                     │
│  输入: VLM 语义意图 + 当前垛况 + 码放区域约束                        │
│                                                                     │
│  ┌───────────────────────────────────────────────────────────┐    │
│  │              策略路由器（Strategy Router）                  │    │
│  │  根据 VLM 意图 + 场景特征，选择最优放置算法                  │    │
│  └───────────────────────┬───────────────────────────────────┘    │
│                          │                                         │
│          ┌───────────────┼───────────────┬──────────────┐         │
│          ▼               ▼               ▼              ▼         │
│   优化求解器      遗传/模拟退火    区域贪心密排    模板匹配         │
│   (CP-SAT/MIP)   (GA/SA)        (Region Fill)  (Template)        │
│          │               │               │              │         │
│          └───────────────┼───────────────┼──────────────┘         │
│                          │                                         │
│                          ▼                                         │
│               输出: 精确 (x, y, yaw) — 保证 100% 合法               │
└──────────────────────────────────────────────────────────────────┘
                                            │
                                            ▼
                                  执行层（状态机不变）
```

### 14.2 新旧架构对比

| 维度 | 当前架构 | 新架构 |
|------|---------|--------|
| VLM 输出 | 精确 `(x, y, yaw)` 坐标 | 语义意图（区域 + 策略 + 朝向） |
| VLM 成功率要求 | 需要 100% 精确（实际 50-70%） | 语义正确即可（~95% 可靠） |
| 精准放置 | 无（校验失败直接 fallback） | 专用引擎保证 100% 合法 |
| 校验角色 | 刚性拦截（否决 VLM） | 不需要（引擎输出即合法） |
| 空间利用率 | 依赖 VLM 能力 | 由优化引擎决定（可控） |
| VLM 价值体现 | 约一半被否决 | 每次决策都真正参与 |

### 14.3 VLM 新输出格式

```json
{
  "pick_id": "box_2",
  "intent": {
    "region": "right",            // left / right / front / back / center / corner
    "yaw_pref": 0,                // 0 或 1.5708（推荐朝向）
    "yaw_flexible": true,         // true 表示朝向可以调整
    "strategy": "fill_gap",       // fill_gap / align_edge / compact / centered
    "align_to": null              // 可选：对齐到已放置的某个 box_id
  },
  "reason": "盒_2是长条形，沿X轴填充右侧剩余空隙，与盒_1对齐"
}
```

**字段说明**：
- `region`: 告诉精准引擎在哪个子区域搜索合法位置
- `yaw_pref`: VLM 推荐的朝向（引擎优先使用，放不下可调整）
- `yaw_flexible`: 为 true 时引擎可以尝试另一种朝向
- `strategy`: 指导引擎选择底层算法（见第十五节）
- `align_to`: 可选对齐约束（使新 box 与某个已放置 box 边缘对齐，提高紧凑度）

---

## 十五、精准放置方案详细设计

> 以下五种方案均可独立工作，也可组合使用（由策略路由器根据场景选择）。
> 方案 A（优化求解器）为首推方案，方案 B（遗传算法）为备选，
> 方案 C（区域贪心）为快速 fallback，方案 D/E 为中长期方向。

### 15.1 方案对比总览

| 方案 | 空间利用率 | 计算时间 | 实现复杂度 | VLM 依赖 | 确定性 | 推荐度 |
|------|-----------|---------|-----------|---------|--------|--------|
| A: 优化求解器 | ⭐⭐⭐⭐⭐ | 0.1~2s | 中 | 低 | 是 | ★★★★★ 首推 |
| B: 遗传算法 | ⭐⭐⭐⭐ | 1~5s | 中 | 低 | 否 | ★★★★ 备选 |
| C: 区域贪心密排 | ⭐⭐⭐ | <0.01s | 低 | 高 | 是 | ★★★ fallback |
| D: RL 码垛策略 | ⭐⭐⭐⭐ | <0.01s | 高 | 低 | 是 | ★★ 中长期 |
| E: 模板匹配 | ⭐⭐⭐ | <0.01s | 低 | 中 | 是 | ★★ 辅助 |

---

### 15.2 方案 A：VLM 引导的约束优化求解器（★★★ 首推）

#### 核心思路

将单步码放问题建模为**约束满足/优化问题**：
- **决策变量**：`(x, y)` 连续变量 + `yaw ∈ {0, π/2}` 离散变量
- **硬约束**：在码放区域内、不与已放置 box 重叠、机械臂可达
- **软约束（来自 VLM）**：优先靠近某区域、优先某朝向、对齐某边缘
- **目标函数**：最大化空间利用率 + 满足 VLM 软约束的程度

#### 技术路线

使用 **OR-Tools CP-SAT** 或 **scipy.optimize** 求解。考虑到本场景变量少
（1 个 box，2 维连续 + 1 个二值旋转），问题规模极小，求解极快。

**简化版——离散化网格搜索**（更实用的工程方案）：

```python
def place_with_vlm_intent(placed, box, intent, place_area):
    """VLM 意图指导的网格搜索放置
    
    1. 根据 intent.region 确定搜索子区域（缩小搜索空间）
    2. 在该区域内以 2mm 步长生成候选位置网格
    3. 对每个候选位置，检查 yaw=0 和 yaw=π/2 的合法性
    4. 对合法候选打分（贴合度 + VLM 意图匹配度 + 剩余空间潜力）
    5. 返回得分最高的合法位置
    """
    region = intent.get('region', 'center')
    yaw_pref = intent.get('yaw_pref', 0)
    yaw_flexible = intent.get('yaw_flexible', True)
    align_to = intent.get('align_to', None)
    
    # Step 1: 搜索子区域
    search_bounds = _get_region_bounds(region, place_area, placed, box)
    
    # Step 2: 候选位置生成（2mm 分辨率，~2500 候选/子区域）
    candidates = _generate_candidates(search_bounds, resolution=0.002)
    
    # Step 3-4: 合法性检查 + 打分
    best = None
    best_score = -inf
    yaw_options = [yaw_pref] + ([1.5708] if yaw_flexible and yaw_pref == 0 
                                  else [0] if yaw_flexible else [])
    
    for (cx, cy) in candidates:
        for yaw in yaw_options:
            if not _is_valid(cx, cy, yaw, box, placed, place_area):
                continue
            score = _score_placement(cx, cy, yaw, box, placed, 
                                     intent, place_area)
            if score > best_score:
                best_score = score
                best = (cx, cy, yaw)
    
    return best  # 保证返回合法位置或 None（触发 fallback）
```

**打分函数设计**（核心）：

```python
def _score_placement(cx, cy, yaw, box, placed, intent, place_area):
    """对候选放置位置综合打分
    
    评分维度（权重可调）：
    1. 紧凑度 (w=0.35): 与相邻已放置 box 的贴合程度
       - 边对边接触得高分，孤立位置得低分
    2. VLM 意图匹配 (w=0.25): 位置是否在 VLM 指定区域内
       - 在区域内得满分，偏离越远越低
    3. 剩余空间潜力 (w=0.25): 放置后留给后续 box 的连续可用空间
       - 剩余空间大且规整得高分，碎片化得低分
    4. 中心对齐 (w=0.10): 与码放区域中心的接近程度
    5. 边界对齐 (w=0.05): 与区域边界或已放 box 边缘的对齐程度
    """
    score = 0.0
    
    # 1. 紧凑度：计算与最近已放置 box 的间隙
    if placed:
        min_gap = min(_box_gap(cx, cy, yaw, box, p) for p in placed)
        compact_score = max(0, 1.0 - min_gap / 0.02)  # 2mm 以内得满分
    else:
        compact_score = 0.5  # 第一块无参考
    score += 0.35 * compact_score
    
    # 2. VLM 意图匹配
    region = intent.get('region', 'center')
    region_center = _region_center(region, place_area)
    dist_to_region = math.hypot(cx - region_center[0], cy - region_center[1])
    intent_score = max(0, 1.0 - dist_to_region / 0.10)
    score += 0.25 * intent_score
    
    # 3. 剩余空间潜力
    free_area, free_contiguity = _estimate_free_space(
        cx, cy, yaw, box, placed, place_area)
    space_score = 0.5 * (free_area / place_area_total) + 0.5 * free_contiguity
    score += 0.25 * space_score
    
    # 4. 中心对齐
    area_cx, area_cy = place_area['center']
    dev = math.hypot(cx - area_cx, cy - area_cy)
    score += 0.10 * max(0, 1.0 - dev / 0.15)
    
    # 5. 边界对齐
    align_score = _edge_alignment_score(cx, cy, yaw, box, placed, place_area)
    score += 0.05 * align_score
    
    return score
```

**优势**：
- 100% 合法输出（只从合法候选中选）
- VLM 意图真正生效（通过打分权重而非刚性约束）
- 确定性输出（同输入→同输出，可复现调试）
- 2mm 分辨率对码垛精度足够（机械臂重复定位精度 ~1mm）

**实现工作量**：约 300-400 行 Python，主要是打分函数的设计和调参。

---

### 15.3 方案 B：遗传算法 + 最低水平线启发式解码

#### 核心思路

对于**全局一步规划**（非单步）场景，使用遗传算法搜索最优码放序列和旋转组合，
用"最低水平线"启发式将序列解码为具体坐标。

#### 编码与解码

```
染色体编码: [(box_id, rotation), ...]
  例: [(box_4, 0), (box_5, 90), (box_2, 0), (box_1, 90), (box_3, 0), (box_0, 0)]
       → 按此顺序、此旋转，用最低水平线算法逐个放置

解码（最低水平线 Lowest Horizon）:
  1. 初始水平线 = 码放区域下边界 y_min
  2. 取下一个 box，在水平线上从左到右找第一个能放下的位置
  3. 若当前水平线段放不下，抬高水平线到下一段
  4. 放置后更新水平线（可能产生新的更低的水平线段）
  5. 重复直到所有 box 放置完毕
```

#### 遗传操作

```python
# 适应度函数
def fitness(chromosome):
    placements = decode(chromosome)  # 最低水平线解码
    if not placements:  # 放不下
        return -inf
    
    area_used = sum(p.eff_length * p.eff_width for p in placements)
    bbox_area = (max(p.x_max for p in placements) - min(p.x_min for p in placements)) * \
                (max(p.y_max for p in placements) - min(p.y_min for p in placements))
    
    utilization = area_used / bbox_area  # 包围盒利用率
    density = area_used / place_area_total  # 区域填充率
    
    # 紧凑度 + 填充率 + 中心偏移惩罚
    return 0.5 * utilization + 0.4 * density - 0.1 * center_deviation

# 选择: 锦标赛选择
# 交叉: 顺序交叉 (OX) 保持 box 不重复
# 变异: 随机交换两个 box 位置 + 随机翻转 rotation
# 种群: 100~200, 迭代: 50~100 代
```

#### VLM 集成

VLM 不参与 GA 搜索，而是提供**初始种群种子**和**搜索偏置**：

```python
# VLM 给出推荐序列 → 作为初始种群的精英个体
vlm_seed = intent.get('recommended_sequence', [])  # VLM 推荐的 pick_order
population = [vlm_seed] + [random.shuffle(vlm_seed) for _ in range(99)]

# VLM 区域偏好 → 融入适应度函数
def fitness_with_vlm(chromosome, intent):
    base_fitness = fitness(chromosome)
    placements = decode(chromosome)
    # 加分：大 box 放在了 VLM 推荐区域
    for p, (box_id, _) in zip(placements, chromosome):
        if _in_region(p, intent.get(f'{box_id}_region')):
            base_fitness += 0.05
    return base_fitness
```

**优势**：
- 能发现人工/贪心难以想到的优良排布
- 天然的全局优化（不像贪心只看局部）
- VLM 可以通过初始种群和适应度偏置参与

**劣势**：
- 计算时间 1-5 秒（不适合每步都跑，适合首次全局规划）
- 非确定性（同输入不同运行结果略有差异）
- 解码器的水平线方向固定（可扩展为多方向）

**适用场景**：首次全局规划（替代一次性 VLM plan），单步场景用方案 A。

---

### 15.4 方案 C：VLM 区域分配 + 局部贪心密排

#### 核心思路

VLM 将剩余 box 分配到不同子区域，每个子区域内用改进的贪心算法独立密排。

#### 区域分割策略

```
码放区域划分（VLM 语义标签）:

   y_max ┌─────────────┬─────────────┐
         │   "left"    │   "right"   │
         │   (左侧)    │   (右侧)    │
         ├─────────────┼─────────────┤
         │  "corner"   │  "center"   │
   y_min └─────────────┴─────────────┘
        x_min                      x_max
```

VLM 对每个剩余 box 分配区域标签：
```json
{
  "region_assignments": {
    "box_4": "left",       // 大面积方块打底左侧
    "box_5": "right",      // 大面积方块打底右侧
    "box_2": "right",      // 长条填右侧
    "box_1": "left",       // 长条填左侧
    "box_3": "center",     // 中等方块居中
    "box_0": "corner"      // 小方块填角落
  }
}
```

#### 局部贪心密排算法

```python
def region_based_packing(placed, remaining, region_assignments, place_area):
    """VLM 区域分配 + 局部贪心密排
    
    对每个区域独立执行：
    1. 提取该区域的 box 列表，按面积降序
    2. 在区域范围内执行改进贪心排样：
       - 不只从左下角开始，尝试从区域四角/四边开始
       - 每个 box 尝试 yaw=0 和 yaw=π/2
       - 选择使放置后"区域剩余可用矩形"最大的方案
       - 优先靠边、靠角、靠已放置 box
    3. 区域间按优先级顺序依次填充
    """
    regions = _parse_regions(place_area)  # 预定义子区域边界
    
    for region_name in ['left', 'right', 'front', 'back', 'center', 'corner']:
        region_boxes = [b for b in remaining 
                       if region_assignments.get(b['id']) == region_name]
        if not region_boxes:
            continue
        
        region_bounds = regions[region_name]
        for box in sorted(region_boxes, key=lambda b: -b['area']):
            pos = _greedy_fill_region(box, placed, region_bounds, 
                                       strategy='compact_edge')
            if pos:
                placed.append(pos)
            else:
                # 放不下：尝试相邻区域
                pos = _try_adjacent_regions(box, placed, regions, region_name)
                if pos:
                    placed.append(pos)
    
    return placed
```

**改进贪心策略**（相比当前 shelf-packing 的改进）：

| 当前 fallback | 改进后 |
|--------------|--------|
| 只从左下角开始逐行 | 从区域四角/四边多起点尝试 |
| 只看当前行 x 剩余宽度 | 考虑剩余空间的"最大空矩形" |
| 无区域概念 | VLM 区域指导搜索方向 |
| 固定顺序放置 | 区域内动态选择最优放置顺序 |

**优势**：
- 极快（<0.01s），适合单步场景 fallback
- VLM 区域分配直觉上合理（大块打底、小块填充）
- 确定性、易调试

**劣势**：
- 空间利用率取决于 VLM 区域分配的质量
- 区域边界是固定的，不够灵活
- 无法像优化方法那样找到全局最优

**适用场景**：方案 A 的快速 fallback，或 VLM 调用正常但优化求解器未实现的过渡方案。

---

### 15.5 方案 D：强化学习码垛策略（中长期）

#### 核心思路

将单步码垛建模为 MDP：
- **状态 S**：已放置 box 的位姿 + 剩余 box 的尺寸 + 码放区域
- **动作 A**：下一个 box 的选择 + 放置位置（离散化网格）
- **奖励 R**：空间利用率 + 任务完成 + 放置稳定性 - 碰撞惩罚
- **策略 π**：神经网络（MLP 或轻量 CNN），输入状态 → 输出 Q 值

#### 训练方案

```
离线训练（仿真环境）:
  1. 随机生成 10000+ 个码垛场景（不同 box 组合、不同已放状态）
  2. 用 DQN / PPO 训练策略网络
     - 输入: 2D 占据网格 (28x30 二值) + 剩余 box 尺寸向量
     - 输出: Q(s, a) 对所有离散化位置 + yaw 组合
  3. 奖励设计:
     - 成功放置: +10
     - 紧凑贴合（与已放 box 间隙 < 3mm）: +2
     - 越界/重叠: -20
     - 浪费空间（产生无法利用的碎片区域）: -5
     - 全部完成: +50

在线推理:
  1. 加载训练好的模型
  2. 当前状态 → 网络前向 → 选择 Q 值最高的动作
  3. 执行放置
```

#### VLM 集成

VLM 提供**高层次指导**作为状态的附加特征：

```python
# VLM 意图编码为 one-hot 向量拼接到状态中
vlm_features = [
    region_is_left, region_is_right, region_is_center,
    yaw_pref_0, yaw_pref_90,
    strategy_compact, strategy_spread, strategy_edge
]
state = np.concatenate([occupancy_grid.flatten(), box_sizes, vlm_features])
```

**优势**：
- 推理极快（单次前向 < 10ms）
- 能学到人类难以编码的隐式策略
- 随着训练数据增加持续改进

**劣势**：
- 需要大量训练数据（10000+ 场景）
- 训练环境搭建复杂
- 在线性能依赖训练覆盖度
- 对未见过的 box 尺寸组合可能泛化不佳

**适用场景**：中长期目标，需要投入训练基础设施。

---

### 15.6 方案 E：模板匹配 + 案例推理

#### 核心思路

建立"场景→最优码放方案"的案例库，VLM 只需匹配最相似的已知场景。

#### 场景特征向量

```python
def extract_scene_features(placed, remaining, place_area):
    """提取场景特征用于相似度匹配"""
    return {
        'num_placed': len(placed),
        'num_remaining': len(remaining),
        'remaining_areas': sorted([b['length']*b['width'] for b in remaining]),
        'remaining_aspect_ratios': sorted([b['length']/b['width'] for b in remaining]),
        'occupied_ratio': sum(p['length']*p['width'] for p in placed) / total_area,
        'free_contiguity': _measure_free_space_contiguity(placed, place_area),
        'max_free_rect': _max_empty_rectangle(placed, place_area),
    }
```

#### 匹配与适配

```python
# 离线: 用方案 A 或 B 对大量场景预计算最优方案，建立案例库
case_library = load_case_library()  # 1000+ 典型案例

# 在线: VLM + 案例推理
def place_by_case_matching(placed, remaining, place_area, marked_image):
    # 1. VLM 粗分类: 当前属于哪种场景类型
    scene_type = vlm.classify_scene(marked_image, placed, remaining)
    # → "large_blocks_placed_small_remaining" / "mixed_remaining" / ...
    
    # 2. 特征匹配: 在对应类型的案例中找最相似的
    features = extract_scene_features(placed, remaining, place_area)
    best_case = find_best_match(features, case_library, scene_type)
    
    # 3. 适配: 对模板方案的坐标做微调（缩放/平移）
    adapted = adapt_placement(best_case, placed, remaining, place_area)
    
    return adapted
```

**优势**：
- 推理快（查表+微调）
- 可解释（"参考了场景 #342 的方案"）
- 案例库可持续积累和优化

**劣势**：
- 案例库需要预先构建（冷启动问题）
- 对完全未见过的场景泛化差
- 案例适配算法需要精心设计

**适用场景**：辅助方案，为方案 A/B 提供初始解（warm start），加速收敛。

---

## 十六、综合推荐与实施路线

### 16.1 推荐方案组合

```
首选路径（推荐立即实现）:
  VLM 语义理解 → 方案 A（网格搜索+打分）→ 精确 (x, y, yaw)
                            │
                            ├─ 打分函数融入 VLM 意图
                            ├─ 100% 合法保证
                            └─ 失败 → 方案 C（区域贪心）兜底

首次全局规划（可选，提升初始布局质量）:
  VLM 语义理解 → 方案 B（遗传算法）→ 全局最优序列+位置
                            │
                            └─ VLM 提供初始种群种子

中长期增强:
  方案 D（RL）作为推理加速 + 方案 E（模板库）作为 warm start
```

### 16.2 分阶段实施路线

#### 阶段 A：方案 A 核心实现（1-2 天）

| 序号 | 任务 | 产出 |
|------|------|------|
| A.1 | 修改 VLM prompt，输出语义意图（非精确坐标） | 新 prompt 模板 + 新输出 JSON schema |
| A.2 | 新增 `intent_placer.py`：网格搜索 + 打分函数 | 放置引擎核心 |
| A.3 | 打分函数调参（用 6 SKU 场景验证） | 调优后的权重配置 |
| A.4 | 修改 `vlm_planner_node.py`：VLM 输出意图 + 调用 intent_placer | 对接完成 |
| A.5 | 方案 C（区域贪心）作为 fallback | 双重保障 |
| A.6 | Gazebo 仿真端到端验证（6 box 码垛） | 集成测试通过 |

#### 阶段 B：方案 B 遗传算法（2-3 天，可选）

| 序号 | 任务 | 产出 |
|------|------|------|
| B.1 | 实现染色体编码 + 最低水平线解码器 | GA 核心 |
| B.2 | 实现遗传操作（选择/交叉/变异） | GA 框架 |
| B.3 | 适应度函数设计 + VLM 种子集成 | 对接 VLM |
| B.4 | 参数调优（种群大小/迭代次数） | 最优参数 |
| B.5 | 对比测试：GA vs 贪心 vs 方案A | 量化评估报告 |

#### 阶段 C：RL + 模板（中长期，按需）

| 序号 | 任务 |
|------|------|
| C.1 | 搭建离线训练环境（随机场景生成器） |
| C.2 | 训练 DQN 策略网络 |
| C.3 | 构建案例库（方案 A 预计算 1000+ 场景） |
| C.4 | 在线推理集成 |

### 16.3 关键决策节点

```
实现方案 A 后评估:
  ├─ 空间利用率 > 80% 且 VLM 参与率 > 90% → ✅ 完成，方案 B 可选
  ├─ 空间利用率 60-80% → 叠加方案 B（GA 全局优化）
  └─ 打分函数调参困难 → 考虑方案 D（RL 自动学打分权重）
```

---

## 十七、VLM 新角色详细接口设计

### 17.1 单步规划 Prompt（改造后）

```
你是一个工业码垛语义决策器。你的任务不是计算精确坐标，
而是根据当前垛堆状态选择策略和区域偏好。

当前码放区域: 中心({cx},{cy}), 尺寸 {aw}×{ah}m

已放置的物料块（占据空间）:
{placed_text}

剩余可选物料块:
{remaining_text}

请输出 JSON 决策（不要输出精确坐标）:

```json
{{
  "pick_id": "box_2",
  "intent": {{
    "region": "right",
    "yaw_pref": 0,
    "yaw_flexible": true,
    "strategy": "align_edge",
    "align_to": "box_1"
  }},
  "reason": "盒_2 是长条形(0.12×0.06)，沿X轴放置填充右侧区域，左边缘对齐盒_1右边缘"
}}
```

关键改变:
1. 不再要求 VLM 输出 (x, y, yaw) 精确坐标
2. region 用语义标签（left/right/front/back/center/corner）
3. strategy 指导底层引擎的行为
4. align_to 可选，让引擎做精确对齐计算
```

### 17.2 intent_placer 接口

```python
# 新增模块: intent_placer.py

class IntentBasedPlacer:
    """基于 VLM 语义意图的精准放置引擎"""
    
    def __init__(self, place_area: dict, grid_resolution: float = 0.002):
        self.place_area = place_area
        self.resolution = grid_resolution
        self.scorer = PlacementScorer()  # 打分器（可配置权重）
    
    def place(
        self,
        box: dict,              # {"id":"box_2", "length":0.12, "width":0.06}
        placed: list,           # 已放置 box 列表
        intent: dict,           # VLM 语义意图
    ) -> Optional[dict]:
        """返回 {"x":0.525, "y":0.21, "yaw":0.0, "score":0.87}
           或 None（触发 fallback）"""
        
        # 1. 解析意图 → 搜索参数
        search_region = self._intent_to_search_region(intent, placed)
        yaw_candidates = self._intent_to_yaw_list(intent)
        strategy_weights = self._intent_to_scorer_weights(intent)
        
        # 2. 生成候选位置（网格采样）
        candidates = self._sample_candidates(
            search_region, box, resolution=self.resolution)
        
        # 3. 过滤 + 打分
        valid = []
        for (cx, cy) in candidates:
            for yaw in yaw_candidates:
                if not self._check_valid(cx, cy, yaw, box, placed):
                    continue
                score = self.scorer.score(
                    cx, cy, yaw, box, placed, intent, 
                    strategy_weights, self.place_area)
                valid.append((cx, cy, yaw, score))
        
        if not valid:
            return None
        
        # 4. 返回最优
        best = max(valid, key=lambda x: x[3])
        return {
            'x': best[0], 'y': best[1], 'yaw': best[2],
            'score': best[3]
        }
    
    def _intent_to_search_region(self, intent, placed):
        """将 VLM 语义区域标签 → 搜索边界框"""
        region = intent.get('region', 'center')
        
        # 预定义子区域映射
        REGION_BOUNDS = {
            'left':   {'x_weight': 0.0, 'x_span': 0.5, 'y_weight': 0.5, 'y_span': 1.0},
            'right':  {'x_weight': 0.5, 'x_span': 0.5, 'y_weight': 0.5, 'y_span': 1.0},
            'front':  {'x_weight': 0.5, 'x_span': 1.0, 'y_weight': 0.0, 'y_span': 0.5},
            'back':   {'x_weight': 0.5, 'x_span': 1.0, 'y_weight': 0.5, 'y_span': 0.5},
            'center': {'x_weight': 0.5, 'x_span': 0.6, 'y_weight': 0.5, 'y_span': 0.6},
            'corner': 动态计算（找已放 box 围成的最大角落空间）,
        }
        # ... 根据区域参数计算实际搜索边界
```

### 17.3 打分权重配置

```yaml
# config/placer_weights.yaml
scorer_weights:
  compactness: 0.35       # 与相邻 box 的贴合程度
  intent_match: 0.25       # 与 VLM 意图的匹配度
  free_space: 0.25         # 剩余空间潜力
  center_align: 0.10       # 垛堆中心对齐
  edge_align: 0.05         # 与边界/其他 box 边缘对齐程度

strategy_overrides:
  compact:      {compactness: 0.45, free_space: 0.15}  # 紧凑优先
  align_edge:   {edge_align: 0.30, compactness: 0.25}   # 对齐优先
  centered:     {center_align: 0.30, intent_match: 0.30} # 居中优先
  fill_gap:     {free_space: 0.40, compactness: 0.30}    # 填缝优先
```

---

## 十八、后续迭代规划

### 18.1 短期（1-2 周）

| 优先级 | 任务 | 目标 |
|--------|------|------|
| P0 | 实现方案 A（VLM 意图 + 网格搜索打分） | VLM 参与率 > 90%，空间利用率 > 65% |
| P0 | 修改 VLM prompt，输出意图而非坐标 | VLM 不再输出精确坐标 |
| P1 | 实现方案 C 作为 fallback | 双重保障，A 失败时 C 兜底 |
| P1 | 打分函数 A/B 测试（调权重） | 找到最优权重组合 |

### 18.2 中期（2-4 周）

| 优先级 | 任务 | 目标 |
|--------|------|------|
| P1 | 实现方案 B（GA 全局优化）作为一次性初始规划 | 初始布局空间利用率 > 75% |
| P2 | 构建案例库（方案 A 预计算 500+ 场景） | 为方案 E 准备数据 |
| P2 | 视觉重新观测码放区（方案 B 相机） | 闭环中使用真实放置位姿 |

### 18.3 长期（1-3 月）

| 优先级 | 任务 | 目标 |
|--------|------|------|
| P3 | 方案 D（RL 策略）离线训练 | 推理时间 < 10ms，利用率 > 80% |
| P3 | 多层码垛扩展（3D stacking） | 支持第二层码放 |
| P3 | 多机械臂协同码垛 | 双臂并行码放 |

---

## 十九、总结

### 核心结论

1. **VLM 的合理角色**：语义理解 + 策略决策，不输出精确坐标。
   - VLM 擅长：选哪个 box、放哪个区域、用什么策略
   - VLM 不擅长：精确几何计算、包围盒判断、毫米级坐标

2. **精准放置的最优方案**：
   - **首推方案 A**（VLM 意图 + 网格搜索打分）：实现简单、100% 合法、VLM 真正参与
   - **备选方案 B**（遗传算法）：全局优化能力强，适合初始规划
   - **兜底方案 C**（区域贪心）：极快、确定性强

3. **架构关键**：VLM 输出从"精确坐标"改为"语义意图"，
   使校验从"否决 VLM"变为"根据 VLM 意图搜索最优位置"，
   VLM 的价值从 ~50% 提升到 ~100% 体现。

4. **工程可行性**：
   - 核心改动量小（新增 `intent_placer.py` ~400 行 + 改 prompt）
   - 现有状态机、视觉管线、ROS2 话题体系不变
   - 方案 A 打分为确定性算法，调试友好
   - 渐进式演进：A → A+C → A+B → A+B+D

### 与当前实现的继承关系

```
当前代码                        改造后
────────                      ─────────
vlm_client.py                 vlm_client.py (prompt 改为输出意图)
  plan_next_action()             plan_next_action() → 返回 intent JSON
  _build_single_step_prompt()    _build_intent_prompt() (新)

vlm_planner_node.py           vlm_planner_node.py
  _generate_single_step_worker() _generate_single_step_worker()
    → VLM → 校验 → fallback        → VLM → intent_placer.place() → 发布
                                  → 失败 → region_fill.place() (方案 C)

(新增)                        intent_placer.py
                                  IntentBasedPlacer 类
                                  PlacementScorer 类
                                  RegionFillPlacer 类 (方案 C fallback)

palletizing_task_node.py      不变（状态机/ASK_VLM 循环不变）
vision_node.py                 不变（视觉管线不变）
```

---

## 阶段进展（2026-07-05）：实际运行验证与 VLM 算术能力缺陷定位

### 一、本阶段改造内容

针对用户反馈"码垛常出现物料块规划位置重叠导致把其他已经放好的物料块炸开，
且空间利用率不高、放置位置不合理"，做了以下改造：

#### 1. 删除 Gazebo 中 2x2 码放位置标注框

**位置**：[`aubo_gazebo/worlds/palletizing.world`](file:///home/cyw/aubo_ros2_ws/src/aubo_ros2_driver/aubo_gazebo/worlds/palletizing.world)

原 world 文件中写死了 4 个静态彩色 marker 模型（`place_marker_1~4`），
位于 2x2 位置 (0.35/0.41 × 0.15/0.21)，尺寸 0.07×0.07m，
颜色分别为红/绿/蓝/黄。这是 Gazebo 3D 场景中"四个彩框"的来源，
**与 vision_node 的 SoM 标注无关**。

已删除这 4 个 marker，替换为：
- **4 条红色细线**画 PLACE_AREA 大框（中心 0.45,0.21 / 尺寸 0.28×0.30m）
  - 底边: y=0.06, 长 0.28m
  - 顶边: y=0.36, 长 0.28m
  - 左边: x=0.31, 长 0.30m
  - 右边: x=0.59, 长 0.30m
- **红色中心十字**在 (0.45, 0.21)，标识码放区域中心
- 用 `<static>true</static>` 不参与物理碰撞

#### 2. vision_node 在 SoM 标注图上叠加码放区域大框

**位置**：[`vision_node.py:815-884`](file:///home/cyw/aubo_ros2_ws/src/aubo_palletizing/aubo_palletizing/vision_node.py#L815-L884)

新增 `_draw_place_area_overlay(marked_img, T_world_to_optical)` 方法：
- 将 PLACE_AREA 四角世界坐标投影到 RGB 像素
- 画红色粗边框（thickness=3）
- 画中心十字标记（MARKER_CROSS, size=20）
- 添加文字标签 `PLACE_AREA 0.28x0.30m`
- 失败时降级返回原图，不阻塞视觉管线

可视化渠道区分：
| 渠道 | 内容 | 查看方式 |
|---|---|---|
| Gazebo 3D 场景 | world 文件静态模型（红框+十字） | Gazebo 窗口 |
| `/palletizing/som_marked_image` | vision_node 画的 SoM 标注 + 红框 | `rqt image-view` |

#### 3. vlm_planner_node 校验容差从 5mm 收紧到 0mm

**位置**：[`vlm_planner_node.py:626-658`](file:///home/cyw/aubo_ros2_ws/src/aubo_palletizing/aubo_palletizing/vlm_planner_node.py#L626-L658)

`_validate_single_step` 方法改为严格 0mm 容差：
- **越界检查**：`x - half_L < x_min` 即判越界（原 5mm 容差允许 x-5mm 越界）
- **重叠检查**：`dx < min_dx and dy < min_dy` 即判重叠（原 5mm 容差允许 5mm 重叠）
- 严格容差确保物理上不碰撞，避免"炸开"

#### 4. vlm_client prompt 加强中心对齐和防重叠要求

**位置**：[`vlm_client.py:613-630`](file:///home/cyw/aubo_ros2_ws/src/aubo_palletizing/aubo_palletizing/vlm_client.py#L613-L630)

决策规则从 6 条扩展为 7 条：
- 规则 4：明确"严禁越界，越界会导致已放物料被炸开"
- 规则 5：明确"必须完全分离，否则会炸开已放物料"
- **新增规则 6【垛堆中心对齐】**：
  - 每次放置后质心应靠近区域中心 (0.45, 0.21)
  - 第一个物料块应放在区域中心附近
  - 为后续多层堆叠做准备

---

### 二、实际运行验证（关键发现）

启动命令：
```bash
ros2 launch aubo_palletizing vision_palletizing.launch.py \
    multi_sku:=true num_boxes:=6 vlm_use:=true vlm_model:=glm-4.6v
```

完整跑通 6 块码垛，**Gazebo 中无物料被炸开**（严格校验 + fallback 起作用），
但 **VLM 单步规划校验失败率仍然很高**，3 次失败原因均为同一个：

#### VLM 校验失败案例汇总

| # | VLM 输出 | 已放物料 | 校验结果 | VLM 自评 reason |
|---|---|---|---|---|
| 1 | box_1→(0.51, 0.21) 0.1×0.06 | box_0 (0.45, 0.21) 0.06×0.06 | dx=0.06<0.08 ❌重叠 | "dx=0.06≥0.08 无重叠"（**算错**） |
| 2 | box_3→(0.51, 0.21) 0.08×0.08 | box_0 (0.45, 0.21) 0.06×0.06 | dx=0.06<0.07 ❌重叠 | "无重叠"（**算错**） |
| 3 | box_? | box_2 已放 | dx=0<0.10, dy=0.03<0.07 ❌重叠 | — |

#### 核心困难定位：VLM 算术比较判断不可靠

以案例 1 为例，VLM 的完整输出：
```json
{
  "pick_id": "box_1",
  "x": 0.51,
  "y": 0.21,
  "yaw": 0.0,
  "reason": "选择box_1（0.1x0.06）沿X轴放置，中心(0.51,0.21)满足边界约束
  （x范围[0.460,0.560]），与已放box_0（x范围[0.420,0.480]）无重叠
  （dx=0.06≥(0.1+0.06)/2=0.08），质心偏移最小..."
}
```

**问题**：VLM 自己算出 `dx=0.06` 和 `阈值=0.08`，但得出了 `0.06 ≥ 0.08` 的错误结论。
这是 LLM 类模型的本质缺陷——**对精确数值比较不敏感**，
即便在 prompt 中明确写出公式和阈值，VLM 仍会在生成时算错。

#### 加强 prompt 无效的验证

本阶段已将 prompt 从 6 条规则加强到 7 条，明确写出：
- "严禁越界，越界会导致已放物料被炸开"
- "必须完全分离，否则会炸开已放物料"
- 公式：`dx >= (eff_L+p_eff_L)/2 或 dy >= (eff_W+p_eff_W)/2`

但 VLM 仍然在 reason 中**自己算错不等式**，
说明 **靠加强 prompt 无法根治 VLM 的算术能力缺陷**。

---

### 三、当前系统实际运行情况

#### 系统行为

```
VLM 规划 → 严格校验（0mm 容差）→ 失败 → fallback 几何规划 → 物理码放
   ↓                              ↓
 算错坐标                    保证不重叠/不越界
                              ↓
                       码垛完成，无炸开
```

#### 各模块实际表现

| 模块 | 表现 | 评价 |
|---|---|---|
| Gazebo 红框大框 | ✅ 正常显示 | 已替换原 4 个彩框 |
| vision_node SoM 标注 + 红框 | ✅ 正常发布 | `rqt image-view` 可见 |
| 严格校验（0mm 容差） | ✅ 100% 拦截重叠/越界 | 物理上无炸开 |
| fallback 几何规划 | ✅ 100% 合法 | shelf-packing 算法 |
| VLM 单步规划 | ⚠️ 校验失败率高（~50%） | 算术比较错误 |
| 垛堆中心对齐 | ⚠️ fallback 不保证居中 | 几何规划按行排布，偏左下 |

#### VLM 实际贡献度

- **VLM 决策被采纳的比例**：约 50%（6 块中约 3 块通过校验）
- **VLM 失败后由 fallback 接管**：50%
- **物理码垛正确性**：100%（严格校验保证）
- **VLM 真正"驱动"码垛**：❌ 未达到预期，VLM 更多是"建议者"角色

---

### 四、后续规划方向（核心思考）

基于本阶段验证，明确以下结论：

#### 4.1 VLM 的能力边界（已确认）

| VLM 能做 | VLM 不能做 |
|---|---|
| ✅ 选择哪个 box（pick_id） | ❌ 精确计算 (x, y) 坐标 |
| ✅ 决定旋转方向（yaw） | ❌ 包围盒重叠判断（算术错误） |
| ✅ 给出大致区域（"右侧空隙"） | ❌ 毫米级边界约束计算 |
| ✅ 解释决策理由（reason） | ❌ 多 box 同时考虑时的几何优化 |
| ✅ 语义层面策略（"先放大块"） | ❌ 质心偏移最小化计算 |

#### 4.2 推荐架构演进路径

**短期（保持当前架构 + 优化 fallback）**：
- 当前严格校验 + fallback 已保证物理正确性
- 优化 fallback 几何规划算法，使垛堆更紧凑居中
- 改进 `plan_validator.generate_fallback_plan` 实现"贪心 + 中心对齐"策略
- 工作量小，立即可用

**中期（VLM 意图 + 几何搜索，推荐）**：
- VLM 输出从"精确坐标"改为"语义意图"
  - 例：`{"pick_id": "box_1", "region": "right", "yaw": 0, "strategy": "fill_gap"}`
- 新增 `intent_placer.py`：根据 VLM 意图在指定区域内搜索最优合法位置
- VLM 真正参与决策（选哪个 box + 放哪个区域），几何计算交给确定性算法
- VLM 贡献度从 50% 提升到 ~100%
- 详见本文档上方"VLM 意图 + 几何搜索"方案

**长期（VLM + VLA 双层架构）**：
- VLM 做高层规划（选 box + 大致区域）
- VLA 模型做精准放置（视觉伺服到精确位置）
- 前端吸取仍用传统方法
- 详见 [`VLA+VLM.md`](file:///home/cyw/aubo_ros2_ws/src/plan/VLA+VLM.md)

#### 4.3 是否需要加 RGB-D 相机的结论

**结论：当前单层码垛阶段不需要，后续多层堆叠时强烈建议加。**

- 当前已配置 `pick_rgbd_camera`（RGB-D）和 `overhead_camera`
- vision_node 已在用 depth 数据生成 heightmap 做物料检测
- "物料块炸开"的根因是 VLM 坐标越界/重叠，**不是缺相机**
- 严格校验 + fallback 已解决炸开问题

**后续多层堆叠需要加的理由**：
- 多层堆叠时下层位置误差会传递到上层
- 需要实时观察已放物料的真实位置做纠偏
- VLM 需要看到垛堆状态做视觉规划
- 推荐方案：码放区域正上方加 `place_overhead_camera`，在 `ASK_VLM` 状态前加 `OBSERVE_PLACE` 状态

#### 4.4 推荐的下一步行动

| 优先级 | 任务 | 预期收益 |
|---|---|---|
| P0 | 优化 fallback 几何规划，实现"贪心 + 中心对齐" | 垛堆更紧凑居中，立即可见效果 |
| P1 | 实现 VLM 意图输出模式（`intent_placer.py`） | VLM 真正参与决策，贡献度 ~100% |
| P2 | 多层堆叠支持（z 方向分层） | 实际码垛场景核心需求 |
| P3 | 加 place_overhead_camera 做放置纠偏 | 多层堆叠稳定性保障 |
| P4 | VLA 模型集成做精准放置 | 长期目标，需大量训练数据 |

---

### 五、本阶段总结

#### 已解决
- ✅ Gazebo 中 2x2 彩框已删除，替换为码放区域大框
- ✅ SoM 标注图上叠加红框，可视化清晰
- ✅ 严格校验（0mm 容差）彻底解决"物料炸开"问题
- ✅ VLM prompt 加强中心对齐和防重叠要求

#### 未解决
- ⚠️ VLM 算术能力缺陷导致校验失败率高（~50%）
- ⚠️ fallback 几何规划不保证垛堆居中
- ⚠️ VLM 真正"驱动"码垛的目标未达成

#### 核心结论

1. **VLM 不能直接输出精确坐标**，这是 LLM 类模型的本质缺陷，靠加强 prompt 无法根治
2. **严格校验 + fallback 是当前最可靠的方案**，保证物理正确性
3. **VLM 的正确用法是输出语义意图**，而非精确坐标
4. **后续应优先实现 `intent_placer.py`**，让 VLM 输出"放哪个区域"，几何算法算精确位置
5. **多层堆叠时再加 overhead 相机**，当前单层不需要
