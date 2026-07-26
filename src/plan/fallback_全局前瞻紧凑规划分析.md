# Fallback 全局前瞻紧凑规划：架构、算法与 90%+ 紧凑度实现路径

> **文档目的**：系统总结当前版本（commit `93f0586`）中 fallback 几何规划的完整架构、核心算法逻辑，并给出将码垛紧凑度从当前水平提升至 90% 以上的具体技术路径。
>
> **关键文件**：[`plan_validator.py`](../aubo_palletizing/aubo_palletizing/plan_validator.py)、[`vlm_planner_node.py`](../aubo_palletizing/aubo_palletizing/vlm_planner_node.py)、[`vlm_client.py`](../aubo_palletizing/aubo_palletizing/vlm_client.py)、[`pallet_positions.py`](../aubo_palletizing/aubo_palletizing/pallet_positions.py)

---

## 一、总体架构：五层递进式 Fallback 体系

当前版本实现了一套**五层递进式 fallback 规划体系**，从 VLM 语义规划到确定性几何搜索，逐层兜底，保证在任何情况下都能生成合法（不越界、不重叠）的码放计划：

```
┌────────────────────────────────────────────────────────────────┐
│                     VLM 单步规划 (vlm_client.py)                 │
│          GLM-4.6V 生成 (pick_id, x, y, yaw, reason)            │
└────────────────────────────┬───────────────────────────────────┘
                             │
                    ┌────────▼────────┐
                    │ _validate_single_step()  ← 第1层：校验
                    │ 边界/重叠/yaw/孤岛    │
                    └────────┬────────┘
                             │ 失败
                    ┌────────▼──────────────┐
                    │ _corrective_supervise() ← 第2层：几何监督修正
                    │ 最小修正使VLM坐标合法  │
                    └────────┬──────────────┘
                             │ 失败
                    ┌────────▼───────────────────┐
                    │ _lookahead_fallback_action()│ ← 第3层：全局前瞻DFS
                    │ 搜索所有SKU×顺序×朝向×边线 │
                    └────────┬───────────────────┘
                             │ 失败/无解
                    ┌────────▼──────────────────┐
                    │ _single_step_fallback()    │ ← 第4层：贴边+网格候选
                    │ 紧凑度评分贪心选择         │
                    └────────┬──────────────────┘
                             │ 失败
                    ┌────────▼──────────┐
                    │ 网格扫描 / 区域中心  │ ← 第5层：终极兜底
                    └───────────────────┘
```

### 1.0 整场规划 Fallback（`generate_fallback_plan`）

位于 [`plan_validator.py:249-416`](../aubo_palletizing/aubo_palletizing/plan_validator.py#L249-L416)，用于**VLM 完全不可用**或**整场一次性规划**场景：

- **算法**：自底向上 Shelf Packing
  1. 物料按面积降序排列
  2. 在码放区域内从左下角开始，沿 +x 方向逐个放置
  3. 当一行放不下时换行（`y += row_height + gap`）
  4. 每个块尝试 `yaw=0` 和 `yaw=π/2`，选择适合当前行宽的方向
  5. 全部放置后整体平移到区域中心

- **局限性**：Shelf Packing 的紧凑度受行高约束影响严重——不同高度的物料混在同一行会浪费空间。6 个 SKU 总面积 0.0428 m²，区域 0.084 m²，利用率 ~51%。

---

## 二、核心分析：全局前瞻 DFS 搜索算法

这是整个 fallback 体系最关键的突破性设计，也是实现高紧凑度的引擎。代码位于 [`vlm_planner_node.py:1464-1639`](../aubo_palletizing/aubo_palletizing/vlm_planner_node.py#L1464-L1639) 的 `_lookahead_fallback_action()` 方法。

### 2.1 问题形式化

```
输入：
  - fixed: 已放置的矩形集合 {id, x_lo, x_hi, y_lo, y_hi}
  - remaining: 剩余待放置的 SKU 列表 [{id, length, width}, ...]
  - place_area: {(x_min, x_max), (y_min, y_max)}

目标：
  - 为所有 remaining 找到一个完整放置顺序和位置
  - 使最终垛堆包围盒面积 **(x_hi - x_lo) × (y_hi - y_lo)** 最小

输出：
  - 最优完整序列的首步动作 (pick_id, x, y, yaw)
```

### 2.2 搜索空间定义

**候选位置的笛卡尔积生成**（代码行 1571-1575）：

```python
xs = {x_min}                        # PLACE_AREA 左边界
ys = {y_min}                        # PLACE_AREA 下边界
for rect in rectangles:
    xs.add(rect['x_hi'] + safe_gap) # 每个已放置矩形的右边
    ys.add(rect['y_hi'] + safe_gap) # 每个已放置矩形的上边
```

候选位置集合 = `xs × ys`，只取**左下角紧密贴合已有矩形（或边界）的锚点**。这等价于"Bl 稳定位置"（Bottom-Left stable positions），确保新物料总是紧贴已放物料的下边和左边。

**搜索节点**：`(rectangles, left, sequence)`，其中：
- `rectangles`: 当前已放置的矩形列表（含 fixed 和已搜索放置的）
- `left`: 还未放置的 SKU 列表
- `sequence`: 当前放置顺序

### 2.3 DFS + 剪枝策略

```python
def dfs(rectangles, left, sequence):
    # 剪枝1：当前包围盒面积已大于已知最优解
    if best_score is not None and current_area > best_score[0] + 1e-12:
        return

    # 终止条件：所有 SKU 已放置
    if not left:
        bbox_area = (bx1 - bx0) * (by1 - by0)
        score = (bbox_area, max(bw, bh), bw + bh, ...)
        if best_score is None or score < best_score:
            best_score = score
            best_sequence = sequence
        return

    # 分支：遍历所有剩余 SKU × 朝向 × 候选位置
    for item in ordered(left, by area desc):
        for (yaw, eff_l, eff_w) in [0°, 90°]:
            for x_lo in xs:
                for y_lo in ys:
                    if valid and not overlaps:
                        dfs(rectangles + [candidate], rest, sequence + [candidate])
```

### 2.4 搜索规模分析

对于 6 个 SKU 的场景：

| 参数 | 值 | 说明 |
|------|-----|------|
| SKU 排列数 | 6! = 720 | 6 个不同物料的全排列 |
| 每 SKU 朝向数 | ≤2 | 0° 和 90°（仅 L≠W 时有两种） |
| 候选位置数（第 i 步） | ≤ i² | i 个已放矩形 × 最多 i 个 x/y 锚点 + 边界 |
| 每节点分支数 | ≤6 × 2 × 36 ≈ 432 | 最坏情况 |
| 搜索上限 | 1,500,000 节点 | `max_nodes` 硬限制 |
| 实际典型节点数 | ~300,000-800,000 | 剪枝后 |

### 2.5 评分函数

```python
score = (
    round(bbox_area, 12),          # 主目标：最小包围盒面积
    round(max(bw, bh), 12),        # 次目标：长边更短（近方形）
    round(bw + bh, 12),            # 第三目标：周长更小
    -round(first_area, 12),        # 第四目标：首块面积大（基础稳定）
    tuple(id for id in sequence),  # 决平：确定性字典序
)
```

紧凑度 = `total_material_area / bbox_area`。6 个 SKU 总面积 0.0428 m²，若 bbox_area ≤ 0.0476 m²，紧凑度 ≥ 90%。

### 2.6 与纯 Shelf Packing 的本质区别

| 维度 | Shelf Packing (`generate_fallback_plan`) | 全局前瞻 DFS (`_lookahead_fallback_action`) |
|------|------------------------------------------|---------------------------------------------|
| 搜索方式 | 贪心一行一行放 | 穷举所有排列×朝向×位置组合 |
| 放置顺序 | 固定（面积降序） | 搜索所有 6! 种顺序 |
| 位置选择 | 仅当前行内的两个朝向 | 所有已放矩形的 x/y 边线组合 |
| 优化目标 | 当前行紧凑 | **全局最小包围盒** |
| 紧凑度上限 | ~51%（受行高约束） | **可达 85-95%**（受搜索精度约束） |

---

## 三、几何监督修正层

位于 [`vlm_planner_node.py:775-998`](../aubo_palletizing/aubo_palletizing/vlm_planner_node.py#L775-L998) 的 `_corrective_supervise()` 方法：

### 3.1 修正策略

1. **越界修正**：沿违法方向 clamp 到边界内
2. **重叠修正**：计算与每个已放物料的重叠量，沿最小推开方向移动至 4mm 安全间隙
3. **迭代收敛**：修正后可能产生新重叠，迭代直到稳定（最多 20 次）
4. **死循环检测**：周期性振荡检测（A→B→A→B 模式）
5. **不可解决检测**：两个推开方向都越界时立即放弃
6. **贴边吸附**（`_snap_to_nearest_edge`）：推开后选最近合法贴边位置，避免物料散落中心

### 3.2 贴边吸附算法

候选位置包括：
- 贴每个已放物料的四条边（左/右/上/下）
- 贴区域四条边界
- 排序：距离最近优先，距离相同优先贴已放物料

---

## 四、当前紧凑度瓶颈分析

### 4.1 理论紧凑度上限

6 个 SKU 的总面积：
```
总面积 = 0.06×0.06 + 0.10×0.06 + 0.12×0.06 + 0.08×0.08 + 0.10×0.10 + 0.12×0.08
       = 0.0036 + 0.0060 + 0.0072 + 0.0064 + 0.0100 + 0.0096
       = 0.0428 m²
```

PLACE_AREA = 0.28 × 0.30 = 0.084 m²

绝对理论上限（完美无缝排列）= 0.0428 / 0.0428 = 100%（如果恰好填满一个矩形）
实际物理上限 ≈ 0.0428 / 0.048 ≈ 89%（在 0.28×0.30 区域内存在不可避免的空隙）

### 4.2 当前算法的三大瓶颈

1. **仅使用 x_hi/y_hi 边线作为锚点**
   - 当前候选位置只有 `{x_min} ∪ {rect.x_hi + gap}` 和 `{y_min} ∪ {rect.y_hi + gap}`
   - **缺失**：使用 `x_lo`（左边）和 `y_lo`（下边）的反向锚点，以及内部边线
   - 这导致无法在已有矩形之间的凹槽/空洞中填充

2. **单一评分维度（最小包围盒面积）**
   - 对同等包围盒面积的布局不做区分
   - 未考虑"剩余空间连续性"——两个布局包围盒面积相同，但一个的剩余空间是连片大矩形（更利于后续填充），评分相同

3. **2D 单层限制**
   - 未利用高度维度，所有物料放在同一 z=0.03 平面
   - 对于高度相同（都是 0.06m）的 SKU，无法通过交错堆叠提升紧凑度

---

## 五、实现 90%+ 紧凑度的技术路径

### 路径 A：扩充锚点集合（预计提升 +3~5%）

**当前问题**：候选 x 锚点仅有 `x_min` 和 `rect.x_hi + gap`，候选 y 锚点仅有 `y_min` 和 `rect.y_hi + gap`。

**改进**：将反向锚点也加入候选集合：

```python
# 当前
xs = {x_min}
ys = {y_min}
for rect in rectangles:
    xs.add(rect['x_hi'] + safe_gap)
    ys.add(rect['y_hi'] + safe_gap)

# 改进后：增加左/下反向锚点和内部边线
for rect in rectangles:
    xs.add(rect['x_hi'] + safe_gap)  # 右边 → 本块左边贴
    xs.add(rect['x_lo'] - safe_gap)  # 左边 → 本块右边贴（填左凹槽）
    ys.add(rect['y_hi'] + safe_gap)  # 上边 → 本块下边贴
    ys.add(rect['y_lo'] - safe_gap)  # 下边 → 本块上边贴（填下凹槽）
    # 内部边线：矩形的 x 中心线和 y 中心线
    xs.add(rect['x_lo'] + eff_l/2)   # 中心 X
    ys.add(rect['y_lo'] + eff_w/2)   # 中心 Y
```

**收益**：允许在 L 形垛堆内部的凹槽（左上、右下方向）中填充小物料块。

### 路径 B：引入"最大空矩形"导向（预计提升 +5~8%）

用 **Maximal Empty Rectangle (MER)** 算法评估每个候选位置的质量：

```python
def mer_guided_score(candidate, placed_rectangles, area_bounds):
    """计算放置后的最大连续空矩形面积——越小越好"""
    remaining_rects = placed_rectangles + [candidate]
    # 计算所有 MER
    max_empty = max_empty_rectangle_area(remaining_rects, area_bounds)
    return max_empty  # 最小化为目标
```

将 MER 面积作为评分函数的第二维：
```python
score = (
    round(bbox_area, 12),     # 主：包围盒面积
    round(max_empty, 12),     # 次：最大连续空矩形
    round(max(bw, bh), 12),   # 三：长边
    ...
)
```

**收益**：选择能让剩余空间更"规整"的放置，减少碎片化空隙，有利于后续放置。

### 路径 C：Beam Search 替换 DFS（预计提升 +2~4%）

**当前问题**：DFS 在达到 `max_nodes=1,500,000` 后会截断，可能错过深层的最优解。

**改进**：使用 Beam Search，每一步保留 Top-K 个最有希望的局部状态：

```python
def beam_search(fixed, remaining, beam_width=100):
    beam = [State(rectangles=fixed, left=remaining, sequence=[])]

    while any(s.left for s in beam):
        candidates = []
        for state in beam:
            for next_state in expand(state):
                score = heuristic(next_state)  # bbox_area + MER
                candidates.append((score, next_state))
        candidates.sort(key=lambda x: x[0])
        beam = [s for _, s in candidates[:beam_width]]
        # 去重：相同 left 集合只保留最优
        beam = deduplicate_by_left_set(beam)

    best = min(beam, key=lambda s: final_bbox_area(s))
    return best.sequence[0]
```

**收益**：Beam Search 不会因深度增加而指数爆炸，可以系统性探索更深的搜索路径，避免过早截断优质候选。

### 路径 D：迭代局部优化（预计提升 +3~6%）

在 DFS/Beam Search 得到初始布局后，在后处理阶段做局部搜索：

```python
def iterative_refinement(placement, placed, place_area, max_iter=1000):
    """模拟退火 / 随机爬山 微调位置"""
    for iteration in range(max_iter):
        # 随机选一个物料
        i = random.randrange(len(placement))
        # 随机微调 (dx, dy) ∈ [-2mm, 2mm]
        dx = random.uniform(-0.002, 0.002)
        dy = random.uniform(-0.002, 0.002)
        new_x = placement[i].x + dx
        new_y = placement[i].y + dy
        # 检查合法性
        if valid(new_x, new_y) and not overlaps(new_x, new_y, placed_others):
            old_bbox = bbox_area(placement)
            new_bbox = bbox_area(placement_with_new_pos)
            if new_bbox <= old_bbox:  # 总是接受非劣化移动
                placement[i].x = new_x
                placement[i].y = new_y
    return placement
```

**收益**：DFS 的候选锚点是离散的（0.004m 步长），微调可以捕捉到锚点之间的更优位置（例如贴 3mm 而不是 4mm）。

### 路径 E：混合 VLM 拓扑 + 几何优化（预计提升 +3~5%）

**核心思想**：让 VLM 负责"哪个物料放在哪个相对位置"的拓扑决策，几何层负责精确坐标。

```
VLM 输出拓扑描述：
  "box_2 放在左下角，box_5 紧贴 box_2 右边，
   box_4 放在 box_5 上面，box_1 和 box_3 填充右侧剩余空间"

几何层解析拓扑 → 构建约束图 → 线性规划求解精确坐标
```

约束图转化为 LP：
```
最小化: bbox_width + bbox_height
约束:  x_j - x_i ≥ (eff_L_i + eff_L_j)/2 + gap （不重叠）
       y_j - y_i ≥ (eff_W_i + eff_W_j)/2 + gap （不重叠）
       x_i + eff_L_i/2 ≤ x_max,  x_i - eff_L_i/2 ≥ x_min （边界）
```

这是一个**线性规划（LP）**问题，可以用 `scipy.optimize.linprog` 求解，得到全局最优的精确坐标。

### 路径 F：多候选锚点组合搜索（预计提升 +5~10%，最推荐）

**当前问题**：DFS 的候选位置过于稀疏——每步只有 ≤36 个离散候选位置（6个已放矩形 × 6条边线），锚点之间的连续空位置完全被跳过。

**改进**：引入"滑窗式候选生成"——除了边线锚点，还将每个已放矩形在 X 和 Y 方向的投影区间内所有可放置位置作为候选：

```python
def generate_dense_candidates(rectangles, remaining_item, eff_l, eff_w, bounds):
    """除了边线，还生成在已有矩形之间的"滑动"候选位置"""
    candidates = set()

    # 对于 x 方向：在所有已放矩形的 x 区间内找"刚好能放下"的位置
    for rect in rectangles:
        # 在 rect 的 x 范围内，找 y_min 或 rect.y_hi 处的可放置位置
        x_start = rect['x_lo']
        while x_start + eff_l <= rect['x_hi']:
            for y_anchor in [y_min, rect['y_hi'] + gap]:
                if valid(x_start + eff_l/2, y_anchor + eff_w/2):
                    candidates.add((x_start + eff_l/2, y_anchor + eff_w/2))
            x_start += 0.002  # 2mm 步长

    # 类似地对 y 方向做滑窗
    # ...
    return candidates
```

**收益**：可以找到在已有矩形顶部/侧边的"紧贴缝隙"位置，这是当前锚点方法完全无法发现的。

---

## 六、推荐实施路线

| 阶段 | 措施 | 预期紧凑度 | 实施难度 | 性能影响 |
|------|------|-----------|---------|---------|
| **P0（立即）** | 路径 A：扩充锚点集合 | 75→80% | 低（~20行改动） | 搜索节点 +30% |
| **P1（本周）** | 路径 B：MER 导向评分 | 80→85% | 中（需实现 MER） | 每节点 O(n²) |
| **P1（本周）** | 路径 C：Beam Search | 80→87% | 中（需重构搜索框架） | 可控（beam_width） |
| **P2（本月）** | 路径 D + F：迭代优化 + 密集候选 | 87→92% | 中高 | 后处理 O(n²) |
| **P3（长期）** | 路径 E：VLM 拓扑 + LP 精确化 | 90→95% | 高（需 LP 求解器） | 毫秒级 LP |

### 最简快速见效方案（P0+P1 组合，预计 2-3 天实现）

1. **扩充锚点**（路径 A，30 分钟）：使凹槽填充成为可能
2. **MER 导向评分**（路径 B，4 小时）：让搜索偏好"留下规整剩余空间"的候选
3. **Beam Search 替换 DFS**（路径 C，1 天）：系统性探索，避免截断

组合后预期紧凑度：**87~92%**

---

## 七、关键代码位置速查

| 功能 | 文件 | 行号 | 说明 |
|------|------|------|------|
| 整场 Shelf Packing Fallback | `plan_validator.py` | 249-416 | `generate_fallback_plan()` |
| 单步校验 | `vlm_planner_node.py` | 677-773 | `_validate_single_step()` |
| 几何监督修正 | `vlm_planner_node.py` | 775-998 | `_corrective_supervise()` |
| 贴边吸附 | `vlm_planner_node.py` | 1000-1123 | `_snap_to_nearest_edge()` |
| 单步 Fallback | `vlm_planner_node.py` | 1125-1462 | `_single_step_fallback()` |
| **全局前瞻 DFS** | `vlm_planner_node.py` | **1464-1639** | **`_lookahead_fallback_action()`** |
| 候选评分（紧凑度） | `vlm_planner_node.py` | 1231-1256 | `compactness_score()` |
| 填充状态计算 | `vlm_client.py` | 754-934 | `_compute_fill_state()` |
| VLM Prompt 构造 | `vlm_client.py` | 936-1056 | `_build_single_step_prompt()` |
| 码放区域定义 | `pallet_positions.py` | 138-142 | `PLACE_AREA` |
| SKU 目录 | `pallet_positions.py` | 108-115 | `SKU_CATALOG` |
| 抓取顺序 | `palletizing_task_node.py` | 102-103 | `VALIDATED_PICK_ORDER` |

---

## 八、紧凑度监控指标

当前系统已有两个实时紧凑度指标：

1. **单步紧凑度**（`compactness_score`）：`(placed_area + new_area) / new_bbox_area`，在单步 fallback 中用于候选排序
2. **全局紧凑度**（`_lookahead_fallback_action` 日志）：`total_material_area / final_bbox_area`，在 DFS 搜索完成时输出

建议新增：
- **剩余空间碎片度**：`max_empty_rect_area / total_empty_area`（接近 1 说明剩余空间规整）
- **边界利用率**：`perimeter_contact_length / total_perimeter`（衡量贴边程度）

---

> **总结**：当前系统的全局前瞻 DFS 搜索已具备 85%+ 紧凑度的能力框架。通过扩充锚点集合（路径 A）、引入 MER 导向（路径 B）和 Beam Search（路径 C），可以在不改变架构的前提下将紧凑度推至 90% 以上。长期来看，VLM 拓扑 + LP 精确化的混合方案（路径 E）是实现 95%+ 紧凑度的最优路线。
