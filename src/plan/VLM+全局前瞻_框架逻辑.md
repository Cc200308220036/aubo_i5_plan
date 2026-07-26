# VLM + Fallback 全局前瞻紧凑规划：框架逻辑与演进分析

> **文档目的**：系统记录 VLM+几何监督+fallback 码垛规划系统的两个主要版本——Legacy 单步自由坐标模式和 Top-K 候选选择模式——的完整架构、数据传输、算法逻辑、测试结果与演进过程，支撑技术汇报。
>
> **关键源文件**：
> - [`vlm_planner_node.py`](../aubo_palletizing/aubo_palletizing/vlm_planner_node.py) — VLM 规划主节点（五层 fallback 体系 + Top-K 候选选择）
> - [`vlm_client.py`](../aubo_palletizing/aubo_palletizing/vlm_client.py) — VLM API 客户端（GLM-4.6V 调用 + 完整 Prompt 构造）
> - [`geometry_candidate_planner.py`](../aubo_palletizing/aubo_palletizing/geometry_candidate_planner.py) — 确定性几何 Top-K 候选规划器（Beam Search）
> - [`palletizing_task_node.py`](../aubo_palletizing/aubo_palletizing/palletizing_task_node.py) — 码垛状态机主节点（11 步执行流程 + 动态抓取顺序）
> - [`plan_validator.py`](../aubo_palletizing/aubo_palletizing/plan_validator.py) — 计划校验器 + Shelf Packing 整场 fallback
> - [`fallback_全局前瞻紧凑规划分析.md`](./fallback_全局前瞻紧凑规划分析.md) — 五层 fallback 体系详细算法分析
>
> **测试结果目录**：
> - Legacy 自由坐标模式：[`test_results/2026-07-19_vlm_main_chain/`](./test_results/2026-07-19_vlm_main_chain/)
> - Top-K 候选模式：[`test_results/2026-07-21_topk_single_layer/`](./test_results/2026-07-21_topk_single_layer/)

---

## 一、概述

当前系统实现了一套**"VLM 语义理解 + 确定性几何规划 + 多层 fallback 兜底"**的混合码垛架构。系统经历了两个主要版本：

| 版本 | 时期 | VLM 职责 | 紧凑率 | 核心问题 |
|------|------|---------|--------|---------|
| **Legacy 自由坐标** | 2026-07-19 | VLM 直接输出 (x, y, yaw) 连续坐标 | 69.13% | VLM 不擅长毫米级几何计算，输出坐标与语义意图矛盾 |
| **Top-K 候选选择** | 2026-07-21 | VLM 从几何层预生成的不可变候选表中选择 candidate_id | 93.79% | — |

本文档先详细分析 Legacy 版本的完整实现（包括 VLM 输入/输出、几何修正机制、fallback 前瞻搜索算法、测试根因），再说明 Top-K 候选选择模式的改进逻辑与效果。

---

## 二、Legacy 单步自由坐标模式：架构与数据流

### 2.1 实施路径

该版本的核心思路是：**逐块闭环——每放完一个物料后，将当前已放置状态（含 RGB-D 图像）发给 VLM，由 VLM 直接输出下一个物料的放置坐标**。架构链路如下：

```
palletizing_task_node                    vlm_planner_node              GLM-4.6V API
       │                                       │                           │
       │── next_action_request ──────────────►│                           │
       │   {placed, remaining,                │                           │
       │    selected_pick_id,                  │                           │
       │    force_fallback,                    │                           │
       │    place_area}                        │                           │
       │                                       │                           │
       │                                       │── plan_next_action() ───►│
       │                                       │   + Place RGB-D 图像      │
       │                                       │   + 完整决策规则文本      │
       │                                       │                           │
       │                                       │◄── {pick_id, x, y,        │
       │                                       │     yaw, reason} ────────│
       │                                       │                           │
       │                                       │── 校验+几何修正+fallback  │
       │                                       │                           │
       │◄── next_action ──────────────────────│                           │
       │   {pick_id, x, y, yaw,                │                           │
       │    source, reason}                    │                           │
       │                                       │                           │
       │── 执行 PRE_GRASP→GRASP→...→RETREAT    │                           │
       │── 更新 placed_list/remaining_boxes    │                           │
       │── 循环直至 6/6 完成                    │                           │
```

### 2.2 框架逻辑

**palletizing_task_node（执行侧）**：

```
GO_HOME → _prepare_next_pick()                      ← 几何层联合规划抓取顺序
       → PRE_GRASP（运动到位）                        ← 仅首块 OMPL，后续 Cartesian
       → _request_place_capture()                    ← 等无遮挡码放区 RGB-D
       → _request_next_action()                      ← 发送单步规划请求
            │
            ▼ (等待 next_action 回调)
       → GRASP → ATTACH → LIFT → PRE_PLACE → PLACE
       → DETACH → RETREAT
       → 更新 _placed_list / _remaining_boxes
       → _prepare_next_pick()                        ← 重新联合规划
       → 循环
```

**vlm_planner_node（规划侧）**：

```
收到 next_action_request
  │
  ├── geometry_candidate_planner.plan()               ← 几何层首先生成候选
  │
  ├── 若 planning_mode != "topk_vlm"（Legacy 路径）：
  │     ├── vlm_client.plan_next_action()             ← 调用 VLM 自由坐标
  │     ├── _validate_single_step()                   ← Layer 1 校验
  │     │     └── 失败 → _corrective_supervise()      ← Layer 2 修正
  │     │           └── 失败 → _single_step_fallback() ← Layer 3-5 fallback
  │     └── 发布 next_action
  │
  └── 若 planning_mode == "topk_vlm"（Top-K 路径）：
        ├── vlm_client.select_candidate()             ← VLM 选 candidate_id
        ├── 从候选表回填坐标                            ← 禁止 VLM 生成坐标
        └── 发布 next_action
```

---

## 三、Legacy 单步自由坐标模式：VLM 输入详解

### 3.1 首轮 Prompt（`_build_single_step_prompt`）

VLM 客户端通过 `plan_next_action()` 方法发起调用。当 `_single_step_turn == 0`（首轮，即第一块物料），使用**完整决策规则文本**作为 prompt。

**多模态输入**：
1. **系统提示词**（system prompt）：
   > "你是一个工业码垛（palletizing）单步决策器。根据当前已放置物料块的位置和剩余物料块的尺寸，为机器人可达性监督器指定的 required_pick_id 给出其在码放区域内的放置位置，不得自行更改抓取物料。单层码垛，无需考虑上层堆叠。所有输出严格使用 JSON 格式，不要输出多余文本。"

2. **Place RGB-D 组合图**：左侧为码放区域 RGB 图像，右侧为深度换算的世界高度伪彩色图（暖色=高，冷色=低，黑色=无有效深度）

3. **User Prompt 文本**（完整决策规则，约 1000+ 字）：

```
任务：为系统指定的物料块 required_pick_id="box_4" 规划码放位置，
遵循"边界填充优先"策略。抓取顺序由机器人可达性监督器确定，不得改选其他物料。

码放区域（世界坐标系，单位米）：
- 中心: (0.45, 0.21)
- 区域尺寸: 0.28m × 0.30m
- x 范围: [0.310, 0.590]
- y 范围: [0.060, 0.360]
- 码放高度 z: 0.03m

已放置的物料块（占据空间，不可重叠）：
  (空，尚未放置任何物料块)

剩余可选物料块：
  - id="box_4", length=0.1, width=0.1
  - id="box_5", length=0.12, width=0.08
  ...（全部 6 个 SKU 尺寸）

【当前填充状态】（由系统计算，直接采用，不要推翻）：
- 当前阶段: 阶段A：填满下边界行（沿 +x 方向紧贴排列，铺满 [x_min, x_max] 下边）
- 下边界行（贴 y=0.060 的物料）剩余 free interval (x 方向): [0.310,0.590]
- 下边界行顶 y = 0.060
- 左边界列（贴 x=0.310 的物料）剩余 free interval (y 方向，自下边界行顶起): [0.060,0.360]
- 全局紧凑度: 1.00（已放物料面积/包围盒面积，1.0=完全实心，<0.7=稀疏）

【决策规则】
1. 阶段优先级（当前阶段未填满不得跳到下一阶段，避免边界空间浪费）：
   - 阶段A 下边界行未填满（free interval 非空）时，必须在下边界行的某个 free interval 内放置
   - 阶段A 填满后进入阶段B：在左边界列的 free interval 内沿 +y 紧贴排列
   - 阶段B 填满后进入阶段C：紧贴已放物料向中间填充剩余空间
2. 末端可水平旋转，应主动选择更利于填满当前 free interval 的朝向：
   - yaw=0: length 沿 X 轴，width 沿 Y 轴
   - yaw=π/2(1.5708): length 沿 Y 轴，width 沿 X 轴
3. 接触意图（必须满足，不得悬空留大间隙）：
   - 阶段A：物料下边贴 y=0.060；左边贴 x=0.310（首个）或贴前一块物料右边（后续）
   ...
   【精确坐标计算公式】（务必按公式计算，不要凭感觉估坐标）：
   - 贴区域下边界: y = 0.060 + eff_W/2
   - 贴区域左边界: x = 0.310 + eff_L/2
   - 贴前块右边（本块左边贴前块右边 x_right）: x = x_right + eff_L/2
   - 贴前块上边（本块下边贴前块上边 y_top）: y = y_top + eff_W/2
   ...
4. 【禁止孤岛放置】物料不得在空旷区域孤立放置
5. 输出的 (x, y) 是物料块中心点坐标。包围盒必须完全位于码放区域内
6. 严禁越界、严禁与已放置物料重叠
7. 物料块之间可紧贴放置，间隙≤2mm

【输出要求】先在 reason 中说明：当前阶段、选择的 free interval、为何选此物料与朝向、
接触意图；再给出坐标。输出严格 JSON 格式，不要输出其他内容：
```

### 3.2 后续轮 Prompt（`_build_single_step_update_prompt`）

从第二轮起，使用**紧凑动态上下文**，不再重复首轮的完整决策规则。Prompt 构造如下：

```
这是第一个决策之后的状态更新。沿用首轮全部决策规则，不要要求我重发规则。
动态状态：{
  "placed":[
    {"id":"box_4","x":0.455,"y":0.180,"yaw":0.0,"length":0.1,"width":0.1}
  ],
  "remaining":[
    {"id":"box_0","length":0.06,"width":0.06},
    {"id":"box_1","length":0.10,"width":0.06},
    ...
  ],
  "required_pick_id":"box_5",
  "place_area":{"center":[0.45,0.21],"size":[0.28,0.30],"z":0.03},
  "fill_state":{
    "stage":"A_bottom",
    "stage_desc":"阶段A：填满下边界行...",
    "bottom_free":[[0.310,0.590]],
    "left_free":[[0.060,0.360]],
    "bottom_row_top":0.060,
    "compactness":1.0,
    "compactness_hint":""
  }
}
本轮必须规划 required_pick_id="box_5"，不得更换物料。
本轮附图左侧为 PLACE_AREA RGB，右侧为深度换算的世界高度图；
暖色代表更高、冷色代表更低、黑色代表无有效深度。请比较图像与
placed 数值，判断实际码放是否紧凑、是否出现明显偏移或异常，再调整
下一物料位置。只输出 pick_id/x/y/yaw/reason JSON。
```

**关键差异**：
| 维度 | 首轮 | 后续轮 |
|------|------|--------|
| 规则文本 | 完整 ~1000 字决策规则 | 紧凑 JSON + "沿用首轮规则" |
| placed 信息 | 空（或初始状态） | 全量已放置物料含占据范围 |
| fill_state | 完整 free interval | 紧凑 JSON 格式 |
| RGB-D 图 | 有（建立视觉基线） | 有（检测偏移/异常） |
| required_pick_id | 有（几何层确定） | 有（不可更换） |

### 3.3 多轮上下文管理

`PalletVLMClient` 维护了一个多轮对话上下文，通过 Chat Completions 接口的 messages 数组实现：

```python
# 首轮
messages = [
    {'role': 'system', 'content': system_prompt},
    user_message,    # 首轮完整 prompt + 图像
]

# 后续轮
messages = (
    _single_step_context +          # [system, user_turn1, assistant_turn1]
    _single_step_recent_turns +     # 最近 4 轮 [user, assistant, ...]
    [user_message]                   # 当前轮紧凑 prompt + 图像
)
```

**重要实现细节**：几何修正后的最终坐标（而非 VLM 原始输出）才通过 `commit_single_step_result()` 提交到上下文。这避免了 VLM 在后续轮中模仿之前被修正/拒绝的错误坐标。

---

## 四、Legacy 单步自由坐标模式：VLM 输出详解

### 4.1 输出格式

VLM 被要求输出严格 JSON，不允许额外文本：

```json
{
  "pick_id": "box_4",
  "x": 0.360,
  "y": 0.110,
  "yaw": 0.0,
  "reason": "阶段A填下边界行free[0.310,0.590]；选 box_4(0.10×0.10) yaw=0；下边贴y=0.060，左边贴x=0.310"
}
```

各字段含义：

| 字段 | 类型 | 说明 |
|------|------|------|
| `pick_id` | string | 必须等于 `required_pick_id`（不可自行更改物料） |
| `x` | float | 物料中心点 X 坐标（世界坐标系，单位米） |
| `y` | float | 物料中心点 Y 坐标（世界坐标系，单位米） |
| `yaw` | float | 绕世界 Z 轴旋转弧度，仅允许 `0.0` 或 `1.5708`(π/2) |
| `reason` | string | 决策理由（当前阶段、选择的 free interval、朝向选择依据、接触意图） |

### 4.2 输出解析与校验

VLM 原始响应经 `parse_response_json()` 三级 fallback 解析后，由 `_validate_single_step()` 进行**五维硬约束校验**：

| # | 校验维 | 检查内容 | 容差 |
|---|--------|---------|------|
| 1 | pick_id | 必须在 remaining 列表中 | 精确匹配 |
| 2 | yaw | 必须为 0.0 或 π/2≈1.5708 | 1e-3 rad |
| 3 | 边界 | 旋转后包围盒完全位于码放区域内 | 0mm |
| 4 | 重叠 | 与所有已放置物料 AABB 无交集 | 0mm |
| 5 | 连通性 | 除首块外，必须紧贴至少一个已放置物料 | 6mm |

### 4.3 GLM-4.6V API 调用配置

```python
request_vlm_messages(
    messages=messages,
    model='glm-4.6v',           # 或 glm-4.6v-flash
    temperature=0.01,            # 极低温度，接近确定性输出
    max_tokens=4096,
    timeout=120,
    thinking={'type': 'disabled'},  # 关闭思维链，直接输出 JSON
)
```

- **temperature=0.01**：最小化输出随机性，追求稳定可复现的坐标
- **thinking=disabled**：避免 reasoning_content 占满 token 导致 JSON 未生成即截断
- **重试策略**：429/5xx 自动指数退避重试（最多 3 次，每次延迟 1.5×2^n + jitter）

---

## 五、几何修正机制详解

当 VLM 输出的坐标未通过 `_validate_single_step()` 校验时，系统依次尝试两层修正，最终回退到 fallback 搜索。

### 5.1 Layer 1：硬约束校验 (`_validate_single_step`)

```
输入: action = {pick_id, x, y, yaw}, placed, remaining, place_area
      │
      ├── [1] pick_id 不在 remaining 中？ → 直接拒绝 (False)
      ├── [2] yaw ∉ {0, π/2}？           → 直接拒绝 (False)
      ├── [3] 包围盒超出区域边界？        → 记录 issues
      ├── [4] 与任何已放物料重叠？        → 记录 issues
      └── [5] 孤岛放置（不贴任何已放物料）？→ 记录 issues
                                               │
                                    任意 issue → 进入 Layer 2 修正
                                    无 issue   → 通过，直接执行
```

### 5.2 Layer 2：修正式几何监督 (`_corrective_supervise`)

这是对 VLM 输出坐标的**最⼩修正层**，目标是把"接近合法"的坐标微调到合法，而非重新规划。

**算法流程**：

```
输入: VLM (x, y, yaw)
      │
      ├── Step 1: 越界修正
      │   clamp x 使包围盒在 [x_min, x_max] 内
      │   clamp y 使包围盒在 [y_min, y_max] 内
      │
      ├── Step 2: 重叠修正（迭代，最多 20 次）
      │   for each 重叠的 placed_box:
      │       计算 overlap_x = min_dx - dx
      │       计算 overlap_y = min_dy - dy
      │       选择重叠量更⼩的轴方向
      │       计算正/反两个推开目标位置
      │       检查推开目标是否越界
      │       ├── 至少一个方向不越界 → 推至 min_dx + 4mm 安全间隙
      │       └── 两个方向都越界     → 标记 unresolvable
      │   
      │   安全机制：
      │   - unresolvable 检测 → 立即返回 None（放弃修正）
      │   - 周期性振荡检测（A→B→A→B） → 返回 None
      │   - 迭代上限 20 次
      │
      ├── Step 2.5: 贴边吸附 (_snap_to_nearest_edge)
      │   推开后物料可能散落在区域中央，寻找最近的合法贴边位置：
      │   候选 = 贴每个已放物料四边 + 贴区域四边界
      │   排序：距离最近优先；距离相同优先贴已放物料
      │
      ├── Step 3: 最终校验
      │   修正后的 (x, y) 再次通过 _validate_single_step()
      │   ├── 通过 → 返回 (x_corrected, y_corrected), source="vlm_corrected"
      │   └── 失败 → 返回 None（进入 Layer 3 fallback）
```

**关键设计约束**：
- 安全间隙 4mm：防止 ODE 物理引擎数值穿透和接触弹开
- 越界优先过滤：避免"推开→越界→clamp→仍重叠"的死循环
- 贴边吸附：确保修正后物料不散落在区域中央形成空洞

### 5.3 2026-07-19 测试中的修正实例

#### 实例 1：box_5（第 2 块）

```
VLM 输出: (x=0.455, y=0.180, yaw=0.0), size=0.12×0.08
校验失败: 与 box_4(0.455, 0.180, 0.10×0.10) 重叠

修正过程:
  overlap_x = (0.10+0.12)/2 - |0.455-0.455| = 0.110
  overlap_y = (0.10+0.08)/2 - |0.180-0.180| = 0.090
  overlap_y < overlap_x → 优先沿 Y 轴推开
  y_pos = 0.180 + 0.090 + 0.004 = 0.274  ✓ 不越界
  y_neg = 0.180 - 0.090 - 0.004 = 0.086  ✓ 不越界
  选最小修正: y_pos → y=0.274 (推开 94mm)

修正结果: (0.455, 0.274), source="vlm_corrected"
```

#### 实例 2：box_3（第 3 块）

```
VLM 输出: (x=0.465, y=0.180, yaw=0.0), size=0.08×0.08
校验失败: 与 box_4(0.455, 0.180) 重叠

修正过程:
  overlap_x = (0.10+0.08)/2 - 0.010 = 0.080
  overlap_y = (0.10+0.08)/2 - 0.000 = 0.090
  overlap_x < overlap_y → 优先沿 X 轴推开
  x_pos = 0.455 + 0.090 + 0.004 = 0.549  ✓
  x_neg = 0.455 - 0.090 - 0.004 = 0.361  ✓
  选最小修正: x_pos → x=0.549 (推开 84mm)

修正结果: (0.549, 0.180), source="vlm_corrected"
```

#### 实例 3：box_1（第 4 块）

```
VLM 输出: (x=0.421, y=0.180, yaw=0.0), size=0.10×0.06
校验失败: 与 box_4(0.455, 0.180) 重叠

修正过程:
  overlap_x = 0.026, overlap_y = 0.080
  overlap_x < overlap_y → 优先沿 X 轴推开
  x_pos = 0.455 + 0.080 + 0.004 = 0.539  ✓
  x_neg = 0.455 - 0.080 - 0.004 = 0.371  ✓
  选最小: x_neg → x=0.421... 
  但修正后 y=0.180 仍在下边界之上 120mm，孤岛检测失败
  → 进一步贴边吸附: y → 0.096 (贴 box_1 自身尺寸 + 现有垛体)
  
修正结果: (0.421, 0.096), source="vlm_corrected" (推开 84mm)
```

**关键观察**：三次修正的推开量分别为 94mm、84mm、84mm，远超"修正测量或取整误差"的合理范围（通常 <10mm）。这说明 VLM 输出的坐标本质上是不正确的，修正器只是把错误的坐标"推"到了最近的不重叠位置，而非规划出紧凑布局。

---

## 六、Fallback 前瞻搜索详解

### 6.1 五层 Fallback 触发链

```
VLM 输出坐标
  │
  ├── _validate_single_step()          ← Layer 1: 校验通过？
  │     └── 失败 ↓
  ├── _corrective_supervise()          ← Layer 2: 可修正？
  │     └── 失败（返回 None）↓
  ├── _lookahead_fallback_action()     ← Layer 3: 全局前瞻 DFS
  │     └── 无解或超限 ↓
  ├── _single_step_fallback()          ← Layer 4: 贴边优先+紧凑度贪心
  │     └── 失败 ↓
  └── 网格扫描 / 区域中心兜底          ← Layer 5: 终极兜底
```

**触发条件总结**：

| 场景 | 进入层级 | source 标记 |
|------|---------|------------|
| VLM 返回 None（API 异常） | 直接 Layer 3 | `fallback` |
| VLM 返回"pick_id 不在 remaining" | Layer 1 直接拒绝 | `fallback` |
| VLM 返回"yaw 不合法" | Layer 1 直接拒绝 | `fallback` |
| VLM 返回"越界"但可 clamp | Layer 2 修正 | `vlm_corrected` |
| VLM 返回"重叠"但可推开 | Layer 2 修正 | `vlm_corrected` |
| 修正时两个推开方向都越界 | Layer 2 返回 None → Layer 3 | `fallback` |
| 修正时出现振荡死循环 | Layer 2 返回 None → Layer 3 | `fallback` |
| Layer 3 DFS 无解 | → Layer 4 | `fallback` |
| `force_fallback=True`（机器人拒绝前次动作） | 跳过 VLM，直接 Layer 3 | `geometry_recovery` |

### 6.2 Layer 3: 全局前瞻 DFS (`_lookahead_fallback_action`)

这是整个 fallback 体系中最关键的算法——**在全量剩余物料上做确定性穷举搜索，确保每一步都导向全局最优的最终布局**。

#### 6.2.1 问题形式化

```
输入:
  - placed: 已放置的矩形集合 [{id, x_lo, x_hi, y_lo, y_hi}, ...]
  - remaining: 剩余待放置 SKU 列表 [{id, length, width}, ...]
  - place_area: 区域边界 (x_min, x_max, y_min, y_max), safe_gap=0.004

目标:
  - 为所有 remaining 找到一个完整放置顺序和位置
  - 使最终垛堆包围盒面积 (x_hi - x_lo) × (y_hi - y_lo) 最小

输出:
  - 最优完整序列的⾸步动作 (pick_id, x, y, yaw)
```

#### 6.2.2 候选位置锚点生成

算法使用"BL 稳定位置"（Bottom-Left stable positions）策略，候选锚点只取**紧贴已有矩形或边界**的位置：

```python
# 候选 x 锚点：区域左边界 + 每个已放置矩形的右边(+gap)
xs = {x_min}
for rect in placed_rectangles:
    xs.add(rect['x_hi'] + safe_gap)   # 本块左边贴前块右边

# 候选 y 锚点：区域下边界 + 每个已放置矩形的上边(+gap)  
ys = {y_min}
for rect in placed_rectangles:
    ys.add(rect['y_hi'] + safe_gap)   # 本块下边贴前块上边
```

**这意味着新物料总是紧贴已有布局的右下或右上方向延伸，确保无孤岛、无内部空洞（在锚点粒度下）。**

#### 6.2.3 DFS 搜索算法

```python
def dfs(rectangles, left, sequence):
    # 剪枝：当前包围盒面积 > 已知最优解 → 回溯
    if best_score and current_bbox_area > best_score[0] + 1e-12:
        return
    
    # 终止：所有 SKU 已放置
    if not left:
        bbox_area = bbox_width * bbox_height
        score = (bbox_area, max(bw,bh), bw+bh, -first_block_area, id_tuple)
        if score < best_score:
            best_score = score
            best_sequence = sequence
        return
    
    # 分支：遍历剩余 SKU（大面积优先）× 朝向 × 候选位置
    for item in sorted(left, key=area_desc):
        for (yaw, eff_l, eff_w) in [(0°, L×W), (90°, W×L)]:  # L≠W 时两个朝向
            for x_lo in xs:
                for y_lo in ys:
                    if 不越界 and 不重叠:
                        dfs(rectangles + [item], left\{item}, sequence + [item])
```

**搜索规模**（6 SKU 场景）：
| 参数 | 值 |
|------|-----|
| SKU 排列数 | 6! = 720 |
| 每 SKU 朝向 | ≤2（仅 L≠W 时有两种） |
| 第 i 步候选锚点数 | ≤(i+1) × (i+1)（已放 i 个矩形 + 边界） |
| 搜索上限 | 1,500,000 节点 |
| 实际典型节点数 | 300,000～800,000（剪枝后） |

#### 6.2.4 评分函数

```python
score = (
    round(bbox_area, 12),          # 主目标: 最小最终包围盒面积
    round(max(bw, bh), 12),        # 次目标: 长边更短（近方形优于长条）
    round(bw + bh, 12),            # 第三: 周长更小
    -round(first_area, 12),        # 第四: 首块面积大（大块做基础更稳定）
    tuple(item['id'] for item),    # 决平: 确定性字典序
)
```

**紧凑率** = `所有物料总面积 / 最终包围盒面积`。6 SKU 总面积 = 0.0428 m²。

### 6.3 已放物料情况下的前瞻搜索实例（2026-07-19 测试）

#### 实例 1：box_2（第 5 块，前 4 块已放）

**已放置状态**：
```
box_4: (0.455, 0.180), 0.10×0.10 → 占据 [0.405,0.505]×[0.130,0.230]
box_5: (0.455, 0.274), 0.12×0.08 → 占据 [0.395,0.515]×[0.234,0.314]
box_3: (0.549, 0.180), 0.08×0.08 → 占据 [0.509,0.589]×[0.140,0.220]
box_1: (0.421, 0.096), 0.10×0.06 → 占据 [0.371,0.471]×[0.066,0.126]
```

**锚点生成**：
```
xs = {0.310}                          ← x_min（区域左边界）
   ∪ {0.505+0.004=0.509}             ← box_4 右边
   ∪ {0.515+0.004=0.519}             ← box_5 右边
   ∪ {0.589+0.004=0.593}             ← box_3 右边
   ∪ {0.471+0.004=0.475}             ← box_1 右边

ys = {0.060}                          ← y_min（区域下边界）
   ∪ {0.230+0.004=0.234}             ← box_4 上边
   ∪ {0.314+0.004=0.318}             ← box_5 上边
   ∪ {0.220+0.004=0.224}             ← box_3 上边
   ∪ {0.126+0.004=0.130}             ← box_1 上边
```

**剩余物料**：box_2 (0.12×0.06), box_0 (0.06×0.06)

**DFS 搜索**：2! × 2² × 5 × 5 ≈ 400 种组合（实际剪枝后远小于此）

**搜索结果**：
```
最优序列: box_2 → box_0
box_2: x=0.549, y=0.284, yaw=π/2
  → x_lo=0.519(=box_5.x_hi+gap), x_hi=0.579
  → y_lo=0.224(=box_3.y_hi+gap), y_hi=0.344
  → 贴 box_5 右边 + 贴 box_3 上边

最终包围盒: x∈[0.371,0.589], y∈[0.066,0.344]
  → bbox_area = 0.218 × 0.278 = 0.060604 m²
  → 紧凑率 = 0.0428 / 0.060604 = 70.6%（含剩余 box_0 的预估）
  
日志输出:
  fallback 全局前瞻: nodes=..., order=box_2→box_0,
  最终bbox=0.060604m², 紧凑度=0.647; next=box_2@(0.5490,0.2840), yaw=1.5708
```

**为什么 VLM 修正无解**：VLM 输出 `(0.549, 0.096)`——这个位置与 box_1 重叠（box_1 占据 y 范围 [0.066, 0.126]，box_2 的 y 范围 [0.066, 0.126] 与其完全重叠），且与 box_4/box_5 也存在 x 方向重叠。修正器尝试沿两个方向推开，但：
- 沿 x 推开：x_neg=0.549-0.110-0.004=0.435，但此处被 box_1/box_4 占据
- 沿 y 推开：y_pos=0.096+0.080+0.004=0.180，仍与 box_4 重叠
- 多个方向均越界或无解 → `_corrective_supervise()` 返回 None

#### 实例 2：box_0（第 6 块，前 5 块已放）

**已放置状态**：5 个矩形（含刚放入的 box_2）

**锚点生成**：在 5 个已放矩形基础上新增 box_2 的右/上边线

**剩余物料**：仅 box_0 (0.06×0.06)

**DFS 搜索**：1! × 1 × |xs| × |ys| ≈ 几十种组合

**搜索结果**：
```
box_0: x=0.505, y=0.090, yaw=0
  → x_lo=0.475(=box_1.x_hi+gap), x_hi=0.535
  → y_lo=0.060(=y_min),           y_hi=0.120
  → 贴 box_1 右边 + 贴区域下边界

最终包围盒: x∈[0.371,0.589], y∈[0.060,0.344]
  → bbox_area = 0.218 × 0.284 = 0.061912 m²
  → 紧凑率 = 0.0428 / 0.061912 = 69.13%

日志输出:
  fallback 全局前瞻: nodes=..., order=box_0,
  最终bbox=0.061912m², 紧凑度=0.691; next=box_0@(0.5050,0.0900), yaw=0.0000
```

**为什么 VLM 修正无解**：VLM 输出 `(0.455, 0.234)`：
- 孤岛检测：此位置周围是 box_4(左下)、box_5(左上)、box_2(右上)，但被包围在中心空洞中，不与任何已放物料接触（6mm 容差内）
- 重叠检测：与 box_4(0.405-0.505, 0.130-0.230) 存在 y 方向重叠
- 修正器尝试推开无解 → 进入 fallback

**前瞻搜索将 box_0 放在了 `(0.505, 0.090)`**——紧贴 box_1 右侧和下边界，填充了布局左下角的最后一个空位。

---

## 七、2026-07-19 测试结果完整分析

### 7.1 测试概况

| 项目 | 详情 |
|------|------|
| 日期 | 2026-07-19 |
| 场景 | 6 SKU 多规格物料，seed=42 |
| VLM 模型 | GLM-4.6V（智谱 BigModel API） |
| 模式 | Legacy 单步自由坐标 |
| 机械臂 | 遨博 i5（Gazebo 仿真） |

### 7.2 逐块执行记录

| # | 物料 | 尺寸 | VLM 原始坐标 | 最终坐标 | 来源 | 修正量 | VLM 耗时 |
|---|------|------|-------------|---------|------|--------|---------|
| 1 | box_4 | 0.10×0.10 | (0.455, 0.180) | (0.455, 0.180) | `vlm` | 0mm | 3.5s |
| 2 | box_5 | 0.12×0.08 | (0.455, 0.180) | (0.455, 0.274) | `vlm_corrected` | **+94mm** (Y) | 3.6s |
| 3 | box_3 | 0.08×0.08 | (0.465, 0.180) | (0.549, 0.180) | `vlm_corrected` | **+84mm** (X) | 8.1s |
| 4 | box_1 | 0.10×0.06 | (0.421, 0.180) | (0.421, 0.096) | `vlm_corrected` | **-84mm** (Y) | 7.4s |
| 5 | box_2 | 0.12×0.06 | (0.549, 0.096) | (0.549, 0.284) | `fallback` | N/A（修正无解） | 9.9s |
| 6 | box_0 | 0.06×0.06 | (0.455, 0.234) | (0.505, 0.090) | `fallback` | N/A（修正无解） | 3.8s |

### 7.3 动作来源统计

```
vlm:              1/6 (16.7%)  ← 仅首块直接采用
vlm_corrected:    3/6 (50.0%)  ← 大幅推开 84-94mm，本质是 VLM 失败
fallback:          2/6 (33.3%)  ← 修正无解，完全绕过 VLM
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
VLM 实际有效贡献:  1/6 (16.7%)  ← 且首块的坐标还放在区域中心，未贴边界
```

### 7.4 最终布局几何指标

```
最终物料包围盒: x∈[0.371, 0.589], y∈[0.060, 0.344]
包围盒尺寸:     0.218m × 0.284m = 0.061912 m²
物料总面积:     0.0428 m²
包围盒紧凑率:   0.0428 / 0.061912 = 69.13%

几何参考（纯 fallback 可达）:
包围盒尺寸:     0.184m × 0.248m = 0.045632 m²
紧凑率:         93.79%

VLM 链 vs 几何参考: 包围盒面积增加 35.68%
                    紧凑率下降 24.66 个百分点
```

```
边界利用情况:
  - 左边界 (x=0.310): 空带 61mm（首块放在 x=0.405 而非 x=0.310）
  - 下边界 (y=0.060): 仅 box_0 的约 60mm 连续覆盖（21.4%）
  - 左边界连续覆盖: 0%
```

```
最终物料位置:
  box_4: (0.455, 0.180) — 首块，在区域中⼼（应贴左下⻆约 (0.360, 0.110)）
  box_5: (0.455, 0.274) — 修正推开，在 box_4 正上方
  box_3: (0.549, 0.180) — 修正推开，在 box_4 右侧
  box_1: (0.421, 0.096) — 修正推开，在 box_4 下侧
  box_2: (0.549, 0.284) — fallback，在 box_3 上方+box_5 右侧（yaw=π/2）
  box_0: (0.505, 0.090) — fallback，贴下边界+box_1 右侧
```

**视觉特征**：布局呈现"以 box_4 为中心的十字扩散"形状，而非左下角锚定的紧凑矩形。

### 7.5 根因分析

#### 根因 1：首块错误成为整个布局的中心锚点

首轮 VLM 的 `reason` 声称"下边贴 y=0.060、左边贴 x=0.310"，但对 `0.10×0.10m` 的 box_4，左下角锚定的正确中心应为 `(0.310+0.05, 0.060+0.05) = (0.360, 0.110)`。VLM 却输出了 `(0.455, 0.180)`。`_validate_single_step()` 对首块不检查贴边/贴角，导致这个与语义意图矛盾的动作被直接接受。

**正确的首块锚定**：
```
区域左下角: (0.310, 0.060)
box_4 (0.10×0.10): 中心应 ≈ (0.360, 0.110)
  → x_lo = 0.360 - 0.05 = 0.310 = x_min ✓（贴左边界）
  → y_lo = 0.110 - 0.05 = 0.060 = y_min ✓（贴下边界）
  
VLM 实际: (0.455, 0.180)
  → x_lo = 0.405, 距左边界 95mm
  → y_lo = 0.130, 距下边界 70mm
```

#### 根因 2：fill_state 与校验逻辑的矛盾

由于首块未贴下边界，`_compute_fill_state()` 每一轮都返回 `stage=A_bottom, bottom_free=[0.31,0.59]`。但 `_validate_single_step()` 要求后续物料紧贴已有垛体——而已有垛体在区域中心，物料无法同时满足"填下边界"和"贴已有垛体"。

#### 根因 3：修正器是碰撞消解器，不是紧凑优化器

`_corrective_supervise()` 的目标是在最小位移下消解碰撞，它不评估全局包围盒、边界覆盖或剩余物料的可放性。结果是将重叠物料推向最近的空闲方向（上、右、下），形成围绕中心块扩散的十字形布局。

#### 根因 4：VLM 不擅长毫米级连续坐标

VLM 能正确描述语义（"贴下边界、填阶段A"），但不能执行 `center = boundary + effective_size/2` 的精确算术。Prompt 中虽然给出了精确坐标公式，但 VLM 未遵循。将需要最高确定性的连续几何计算交给概率模型，是架构层面的根本问题。

#### 根因 5：多轮上下文累积错误

几何修正后的完整 action（含 `reason/source/timestamp`）被提交到多轮历史。后续轮中 VLM 开始模仿历史中的坐标模式（多个 box 输出相同的 y=0.180），加剧了重叠问题。动态 `placed` 才是事实源，历史动作不应让模型把旧坐标当作模板。

---

## 八、VLM_TopK 候选选择模式改进

### 8.1 核心架构变更

基于 2026-07-19 测试的根因分析，架构做了根本性调整：

```
BEFORE（Legacy 自由坐标）:
  VLM 接收: 决策规则文本 + RGB-D 图
  VLM 输出: (pick_id, x, y, yaw, reason)  ← 自由连续坐标
  问题: VLM 不擅长毫米级几何计算

AFTER（Top-K 候选选择）:
  几何层: 枚举所有合法候选 → 生成 Top-K 不可变候选表
  VLM 接收: 候选指标 JSON + RGB-D 图 + 候选俯视图叠加
  VLM 输出: {candidate_id: "c03", confidence: 0.9, visual_assessment: {...}}
  几何层: 按 candidate_id 从候选表回填 (x, y, yaw)
  优势: VLM 只做选择，不做坐标生成
```

**核心原则**：
1. **几何层拥有所有连续坐标**：`SingleLayerCandidatePlanner` 通过 Beam Search 联合搜索抓取顺序和放置位置
2. **VLM 是候选策略选择器**：只输出 `candidate_id`，禁止生成或修改 `x/y/z/yaw`
3. **候选表不可变**：VLM 返回的 `candidate_id` 必须在候选表中等价回填坐标，杜绝模型自由发挥

### 8.2 几何 Top-K 候选生成（`SingleLayerCandidatePlanner.plan()`）

**输入**：
```python
placed:     [{"id":"box_4","x":0.360,"y":0.110,"yaw":0.0,"length":0.10,"width":0.10}, ...]
remaining:  [{"id":"box_1","length":0.10,"width":0.06}, ...]
place_area: {"center":[0.45,0.21],"size":[0.28,0.30],"z":0.03}
selected_pick_id: "box_1"  # 可选，None 时几何层自动选择最优抓取目标
```

**算法流程**：
```
1. 将 placed 转为 Rect 对象，计算区域边界
2. 过滤 remaining 中超出工作半径的物料
3. 对每个 eligible 物料，枚举候选放置位置：
   - 锚点: x_min, x_max-eff_l, 每个已放矩形的 x_lo/x_hi±gap±eff_l
   - 朝向: yaw=0 和 yaw=π/2（若 L≠W）
   - 过滤: 不越界、不重叠、有接触（非孤岛）
   - 每物料最多 28 个候选
4. 对每个根候选，Beam Search 完成剩余排列：
   - Beam Width: 160
   - 每步扩展: 枚举剩余物料 × 锚点 × 朝向
   - 去重: 相同 (所有物料位置, 剩余ID集合) 只保留最优
   - 上限: 350,000 搜索节点
5. 评估每个完整序列:
   score = (bbox_area, anchor_gap, unused, max(bw,bh), bw+bh,
            -coverage, -contact_length, motion_cost, pick_id, yaw, x, y)
6. 选择 pick（自动或使用 selected_pick_id）:
   在所有 pick_id 的最优解中，选包围盒面积≤全局最优×1.01 的
   再从中选最大面积物料（大块优先）
7. 对选中 pick 的前 K 个候选做 diversity filter（1cm 内去重）
8. 返回 Top-K 候选集
```

**输出（CandidateSet）**：
```json
{
  "schema_version": "topk_candidate_v1",
  "request_id": "step_02_a1b2c3d4e5f6g7h8",
  "plan_revision": 2,
  "state_hash": "a1b2c3d4e5f6g7h8",
  "selected_pick_id": "box_1",
  "geometry_best_candidate_id": "c01",
  "search_nodes": 187234,
  "search_truncated": false,
  "candidate_count": 8,
  "candidates": [
    {
      "candidate_id": "c01",
      "request_id": "step_02_a1b2c3d4e5f6g7h8",
      "state_hash": "a1b2c3d4e5f6g7h8",
      "pick_id": "box_1",
      "x": 0.360,
      "y": 0.110,
      "z": 0.03,
      "yaw": 0.0,
      "contact_edges": ["area:left", "area:bottom"],
      "contact_length_mm": 160.0,
      "predicted_final_bbox_area": 0.045632,
      "predicted_final_bbox_size": [0.184, 0.248],
      "predicted_final_compactness": 0.9379,
      "anchor_gap_mm": 0.0,
      "anchored_boundary_coverage_mm": 184.0,
      "bbox_unused_area": 0.002832,
      "motion_cost": 0.512,
      "predicted_pick_order": ["box_1","box_3","box_5","box_2","box_0"],
      "completion_plan": [...]
    },
    {"candidate_id": "c02", ...},
    ...
  ]
}
```

每个候选包含**预测的完整布局指标**：最终包围盒面积、紧凑率、边界覆盖、空隙面积、接触长度、预测抓取顺序、运动代价。这些指标让 VLM 可以在不接触坐标的情况下做出有信息量的选择。

### 8.3 VLM 候选选择输入

**多模态输入**：

1. **Place RGB-D 图**：左侧 RGB + 右侧深度世界高度伪彩色图

2. **候选俯视图叠加层**（`_render_candidate_overlay()` 生成）：
   - 640×640 世界坐标 XY 俯视图
   - 已放物料：灰色填充矩形 + ID 标签
   - Top-K 候选：彩色半透明矩形 + `candidate_id:pick_id` 标签
   - 码放区域边界框 + 坐标轴指示

3. **文本 Prompt**：
```
系统已经联合优化抓取顺序，并锁定 selected_pick_id；几何层已经生成全部满足
边界、碰撞、连通性和完整可放性的近优候选。请结合本轮 PLACE_AREA RGB-D 和
候选俯视图，选择视觉上最合理的 candidate_id。禁止更换 pick_id，禁止生成或
修改 x/y/z/yaw。若图像未显示明显漂移、倾斜或未知障碍，优先选择预测最终紧凑
率高、空洞小、接触充分的候选。只输出严格 JSON。

动态状态：{
  "schema_version":"topk_candidate_v1",
  "request_id":"step_02_...",
  "plan_revision":2,
  "state_hash":"...",
  "selected_pick_id":"box_1",
  "geometry_best_candidate_id":"c01",
  "placed_actual":[{"id":"box_4","x":0.360,"y":0.110,"yaw":0.0,...}],
  "remaining":[{"id":"box_1","length":0.10,"width":0.06},...],
  "place_area":{"center":[0.45,0.21],"size":[0.28,0.30],"z":0.03},
  "candidates":[
    {"candidate_id":"c01","pick_id":"box_1","x":0.360,"y":0.110,"yaw":0.0,
     "predicted_final_bbox_area":0.045632,
     "predicted_final_compactness":0.9379,
     "contact_length_mm":160.0,
     "contact_edges":["area:left","area:bottom"],...},
    {"candidate_id":"c02",...},
    ...
  ],
  "recent_executed_results":[...]
}

输出格式：
{"schema_version":"topk_candidate_v1","request_id":"...","plan_revision":1,
 "state_hash":"...","candidate_id":"c01","confidence":0.9,
 "visual_assessment":{"scene_consistent":true,"placed_drift":false,
 "tilt_or_stack_anomaly":false,"unknown_obstacle":false},"reason":"..."}
```

### 8.4 VLM 候选选择输出

```json
{
  "schema_version": "topk_candidate_v1",
  "request_id": "step_02_a1b2c3d4e5f6g7h8",
  "plan_revision": 2,
  "state_hash": "a1b2c3d4e5f6g7h8",
  "candidate_id": "c03",
  "confidence": 0.9,
  "visual_assessment": {
    "scene_consistent": true,
    "placed_drift": false,
    "tilt_or_stack_anomaly": false,
    "unknown_obstacle": false
  },
  "reason": "c03 在保持紧凑度的同时接触面更大，视觉上物料对齐良好"
}
```

### 8.5 安全保护机制

```
VLM 选择候选后，几何层执行以下校验：

1. request_id 一致性检查  ← 防止串扰
2. state_hash 一致性检查   ← 防止状态过期
3. plan_revision 一致性检查 ← 防止版本错配
4. candidate_id 有效性检查  ← 防止 VLM 虚构 ID
5. 禁止字段检查：           ← 防止 VLM 试图覆盖几何坐标
   pick_id / x / y / z / yaw 任一出现在输出 → 直接拒绝
6. visual_assessment 检查:
   scene_consistent=false 或 anomaly=true → geometry_override_visual
```

**VLM 在任何环节失败时的降级路径**：

| 失败场景 | 降级动作 | source 标记 |
|---------|---------|------------|
| VLM API 异常 | 执行几何 c01 | `api_fallback` |
| VLM 返回不合规 JSON | 执行几何 c01 | `api_fallback` |
| request_id/state_hash/revision 不匹配 | 执行几何 c01 | `api_fallback` |
| VLM 报告视觉异常 | 执行几何 c01 | `geometry_override_visual` |
| candidate_id 不在候选表中 | 执行几何 c01 | `api_fallback` |
| `force_fallback=True`（机器人侧拒绝） | 跳过 VLM，直接 c01 | `geometry_recovery` |
| `planning_mode="geometry_best"` | 不调 VLM | `geometry_best` |

**关键保证**：无论 VLM 返回什么（或什么都不返回），系统始终能通过几何 c01 产生一个合法、紧凑的码放动作。c01 是几何层 Beam Search 评分最高的候选，其质量不依赖 VLM。

### 8.6 改进效果对比

| 指标 | Legacy 自由坐标 (07-19) | Top-K 候选选择 (07-21) | 改进 |
|------|------------------------|----------------------|------|
| 最终包围盒面积 | 0.061912 m² | 0.045632 m² | **-26.3%** |
| 包围盒紧凑率 | 69.13% | 93.79% | **+24.66pp** |
| VLM 自由坐标使用率 | 16.7% (1/6) | 0%（不生成坐标） | N/A（角色的根本改变） |
| 大幅修正量 (>10mm) | 3/6 次，84-94mm | 0 次 | **完全消除** |
| 左边界空带 | 61mm | ≤5mm | **-92%** |
| API 失败时行为 | fallback 搜索 | 执行几何 c01 | 同等兜底 |
| Gazebo 放置误差 | ≤0.5mm | ≤2mm | 均在容差内 |

---

## 九、演进总结

### 9.1 Legacy 自由坐标模式的教训

1. **VLM 不能承担毫米级连续坐标生成**：VLM 能理解语义（"贴下边界"），但不能执行精确算术（`center = boundary + size/2`）
2. **首块锚定是布局质量的基石**：首块偏离边界 → 整个布局漂移 → 不可恢复
3. **修正器只能消解碰撞，不能优化紧凑**：84-94mm 的修正量不是"修正"，是"VLM 失败"的信号
4. **几何层必须掌握坐标话语权**：在确定性几何计算面前，概率模型只能做选择题，不能做计算题

### 9.2 Top-K 候选选择的核心创新

1. **职责分离**：几何层做搜索和计算，VLM 做感知和选择
2. **坐标不可变**：VLM 输出 `candidate_id`，坐标从候选表回填，彻底消除 VLM 产生错误坐标的可能性
3. **Beam Search 全局优化**：每个候选都预测完整布局的最终包围盒面积和紧凑率
4. **硬安全底线**：无论 VLM 如何响应，几何 c01 始终可用

### 9.3 当前架构位置

```
                          ┌──────────────────────┐
                          │   VLM (GLM-4.6V)     │
                          │   视觉理解 + 策略选择  │
                          │   输出: candidate_id   │
                          └──────────┬───────────┘
                                     │ 选择
                          ┌──────────▼───────────┐
                          │  几何确定性规划层      │
                          │  ┌─────────────────┐  │
                          │  │ Beam Search      │  │
                          │  │ 联合搜索抓取顺序  │  │
                          │  │ + 放置位置       │  │
                          │  │ 输出: Top-K候选表 │  │
                          │  └────────┬────────┘  │
                          │           │           │
                          │  ┌────────▼────────┐  │
                          │  │ 坐标回填+校验    │  │
                          │  │ x/y/yaw 从候选表 │  │
                          │  │ 回填，禁止VLM生成│  │
                          │  └────────┬────────┘  │
                          │           │           │
                          │  ┌────────▼────────┐  │
                          │  │ 五层 Fallback    │  │
                          │  │ 任意环节失败均有 │  │
                          │  │ 兜底路径         │  │
                          │  └─────────────────┘  │
                          └──────────────────────┘
```

**紧凑率从 69.13% 提升至 93.79%，VLM 从"不可靠的坐标来源"变为"可靠的视觉策略选择器"。**
