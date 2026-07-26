# VLM + Top-K 全局近优候选码垛实施方案

> 文档状态：已审核；单层阶段 A–D 已实施，多层与数值高度栅格未实施  
> 适用工程：`aubo_palletizing`  
> 第一阶段范围：任意数量/尺寸的已知 SKU、单层、算法动态决定抓取顺序  
> 最终目标：扩展为指定空间内的多 SKU、多层紧凑码垛

> 2026-07-21 修订：删除将当前 6 块回归顺序固化为规划约束的设计，改为系统联合搜索 `pick_id + place_pose`。已验证顺序只保留为旧场景回归基线，不参与新场景决策。

## 1. 方案结论

将当前流程：

```text
placed/remaining/RGB-D
        ↓
VLM 自由生成 pick_id/x/y/yaw
        ↓
合法性校验 → 局部推开修正 → fallback
```

改为：

```text
Gazebo 实测 placed + remaining + PLACE_AREA + RGB-D
        ↓
顺序规划器枚举所有可抓取 SKU 及其合法放置根候选
        ↓
联合搜索后续抓取顺序与放置位置，计算最终布局指标
        ↓
系统选择全局最优的下一 pick_id，并保留该物料的 Top-K 近优放置候选
        ↓
机械臂到达所选物料 PRE_GRASP，采集最新 RGB-D
        ↓
候选表 + RGB-D + 候选俯视图发送给 VLM
        ↓
VLM 只返回 candidate_id 和视觉判断
        ↓
校验 candidate_id/state_hash/plan_revision
        ↓
几何层从只读候选表回填精确 x/y/z/yaw
        ↓
/palletizing/next_action → 现有机械状态机执行
```

核心原则：VLM负责近优方案中的语义和视觉选择，几何层负责精确坐标、安全约束及空间利用率下限。VLM不再直接生成或修改毫米级连续坐标。

## 2. 执行链保持项与抓取顺序调整边界

以下经过回归验证的机械执行逻辑保持不变；抓取顺序生成方式明确改为动态算法：

- 状态链仍为 `GO_HOME（仅首次）→ PRE_GRASP → GRASP → ATTACH → LIFT → PRE_PLACE → PLACE → DETACH → RETREAT → PRE_GRASP（下一块）/ RETURN_HOME → WAIT_FINAL_CAPTURE → DONE`。
- 仅第一块 `PRE_GRASP` 使用 OMPL，后续运动继续使用 Cartesian 安全走廊。
- 不再固定 `box_4→box_5→box_3→box_1→box_2→box_0`。每轮由几何全局规划器根据剩余 SKU、当前垛形、物料实际抓取位姿和轨迹可达性联合决定下一 `pick_id`；到达该物料 PRE_GRASP 后，本轮 pick 才锁定，VLM只选择它的放置候选。
- 每轮在 PRE_GRASP 到位、机械臂不遮挡码放区时采集 RGB-D。
- 放置后继续以 Gazebo `/model_states` 的稳定实测位姿更新 `placed` 和 MoveIt 碰撞场景。
- 箱间保留当前 `4mm` 物理安全间隙；漂移告警、最终回 Home 拍图逻辑保持不变。

因此本方案主要修改规划层和视觉派生数据，不重写机械状态名称；但 `_prepare_next_pick()` 必须由固定表查询改为动态顺序规划。

## 3. 优化目标的严格定义

### 3.1 “尽可能填满边界”的含义

当前物料总面积只有 PLACE_AREA 面积的 50.95%。如果要求同时接触四条区域边界，必然把物料摊开并降低紧凑率。本文将目标定义为：

1. 垛堆锚定一个指定角，默认左下角。
2. 优先连续覆盖该角对应的左、下两条边界。
3. 在锚定条件下最小化最终垛堆包围盒面积和内部空洞。
4. 只有当前层无法继续合法放置时，才进入上层。

### 3.2 硬约束

任一候选不满足以下条件即删除，不进入 Top-K：

- `pick_id` 必须属于当前 remaining，视觉中仍存在，并且对应 PRE_GRASP、GRASP、LIFT 和到 PLACE 安全走廊均可达。
- `yaw∈{0, π/2}`；第一阶段 `z=PLACE_AREA.z`。
- 物料有效包围盒完全位于 PLACE_AREA 内。
- 与所有实际 `placed` 保持至少 `safe_gap=4mm` 的非重叠关系。
- 首块必须左下角锚定：`left_gap≤5mm && bottom_gap≤5mm`。
- 非首块必须与现有垛体相连，接触误差容差建议 `6mm`。
- 从该候选出发，所有剩余 SKU 仍存在完整可行布局。
- 候选对应的 PRE_PLACE/PLACE 位姿满足执行层的可达性要求；第一阶段可先使用已验证的 PLACE_AREA 可达范围，第二阶段接入轻量 IK/Cartesian 预检。
- 多层阶段还须满足支撑率、重心和高度约束，见第 13 节。

### 3.3 动态抓取顺序的决策原则

抓取顺序不是单独按“大块优先”或“距离最近”排序，而是与放置位置联合搜索。每个搜索分支的动作都是：

```text
(pick_id, pick_pose, place_candidate)
```

系统对 remaining 中每个当前可抓取 SKU 都生成放置根候选，再继续搜索其余 SKU 的顺序和位置。空间利用率是首要优化目标，机器人代价只在几何质量近似时用于打破平局：

1. 首先排除当前不可见、抓取 IK 不可解、Cartesian 通道不可达或已被遮挡的物料。
2. 在所有可达物料中，优先选择能产生最小最终包围盒、最小空洞的完整序列。
3. 若多个序列的最终包围盒面积差不超过建议阈值 `1%`，再比较抓取运动距离、关节变化、奇异性裕度和预计执行时间。
4. 每放完一块后读取实际位姿并重新求解，不把上轮 completion plan 当作不可修改的静态抓取表。

这样，当前 6 块场景仍可能自动得到与已验证顺序相同或相近的结果，但换一组 SKU、换 spawn 位置或出现抓取不可达时，顺序会随状态改变。

### 3.4 词典序优化目标

候选排序不使用难以解释的单一加权总分，而使用以下词典序，前一项优先级高于后一项：

```text
score = (
  incomplete_count,              # 未能安排的剩余物料数，必须为 0
  predicted_final_bbox_area,     # 最终包围盒面积，越小越好
  predicted_anchor_gap,          # 最终包围盒到左/下边界总间隙
  largest_internal_void_area,    # 最大内部空洞
  free_space_fragment_count,     # 被切碎的剩余自由矩形数量
  -anchored_boundary_coverage,   # 左/下边界连续覆盖长度，越大越好
  predicted_bbox_perimeter,      # 同面积时优先更规整的近方形布局
  -shared_contact_length,        # 当前物料与垛体共享边长度
  -pick_reachability_margin,     # 裕度越大越好，取负后按升序排列
  motion_cost                    # 几何质量近似时才考虑抓取和搬运代价
)
```

由于物料总面积固定，最小化最终包围盒面积等价于最大化包围盒紧凑率：

```text
compactness = total_material_area / final_bbox_area
```

## 4. 核心数据结构

建议新增 `aubo_palletizing/geometry_candidate_planner.py`，避免继续扩大 `vlm_planner_node.py`。核心对象可先使用 dataclass，ROS接口继续采用 JSON，避免本轮引入自定义消息编译成本。

### 4.1 PlanningSnapshot

```python
@dataclass(frozen=True)
class PlanningSnapshot:
    request_id: str
    step_index: int
    placed: tuple[PlacedBox, ...]       # Gazebo 实测位姿
    remaining: tuple[SkuBox, ...]
    pick_poses: tuple[PickPose, ...]    # 视觉实测抓取位姿
    place_area: PlaceArea
    image_stamp: float
    state_hash: str
    selected_pick_id: str | None = None # 顺序规划后、VLM选择前锁定
```

`state_hash` 使用排序后的 `placed/remaining/pick_poses/place_area/selected_pick_id` 规范 JSON 计算 SHA-256，截取前 12–16 位。它用于防止 VLM 延迟响应选择了旧场景候选。

### 4.2 PlacementCandidate

```python
@dataclass(frozen=True)
class PlacementCandidate:
    candidate_id: str
    request_id: str
    state_hash: str
    pick_id: str
    x: float
    y: float
    z: float
    yaw: float
    eff_length: float
    eff_width: float
    contact_edges: tuple[str, ...]
    contact_length: float
    pick_reachable: bool
    pick_motion_cost: float
    reachability_margin: float
    predicted_final_bbox_area: float
    predicted_final_compactness: float
    anchor_gap: float
    boundary_coverage: float
    largest_void_area: float
    fragment_count: int
    motion_cost: float
    score: tuple
    completion_plan: tuple[PlannedPlacement, ...]
```

`completion_plan` 同时包含预测的后续 `pick_id` 顺序和放置位姿，只用于评分、日志和诊断；每轮只执行候选中的当前物料，放置后必须根据实际状态重新规划，不能直接执行缓存序列。

### 4.3 CandidateSet

```json
{
  "schema_version": "topk_candidate_v1",
  "request_id": "task42_step03",
  "plan_revision": 3,
  "state_hash": "8c12d40c91af",
  "selected_pick_id": "box_1",
  "order_decision_source": "joint_geometry_search",
  "geometry_best_candidate_id": "c01",
  "candidates": []
}
```

候选编号仅在当前 `request_id + state_hash` 内有效。推荐按几何排序生成稳定编号 `c01…c10`，不要让 VLM复用跨步骤编号。

## 5. 几何候选生成逻辑

### 5.1 状态归一化

对每个 placed box：

1. 使用 Gazebo 实测中心 `x/y/z` 和已执行 yaw。
2. 根据 yaw 计算 `eff_L/eff_W`。
3. 转换为世界坐标 AABB：`x_lo/x_hi/y_lo/y_hi`。
4. 将小于几何容差的漂移做数值归一化，不改变真实位置。
5. 计算当前包围盒、左/下边界覆盖区间和占用面积。

第一阶段只允许轴对齐的 `0/90°` 旋转，因此 AABB 是精确几何，不是近似。

### 5.2 所有可抓取物料的根候选

先对 remaining 中每个物料执行抓取可达性预检；对每个通过预检的 `pick_id` 分别枚举两种有效放置朝向。使用“边线坐标集合的笛卡尔组合”，避免只与某个物料中心对齐而错过角点填缝。根候选因此是 `(pick_id, x, y, yaw)`，而不再只是固定物料的 `(x,y,yaw)`。

抓取可达性预检至少包括：

- 当前视觉是否有该 ID 的新鲜抓取位姿，尺寸识别是否与 SKU 目录一致。
- PRE_GRASP 和 GRASP 目标是否存在 IK 解，关节是否越限。
- 首个物料允许使用一次 OMPL；后续物料必须满足现有 Cartesian 取料通道约束。
- 从该物料 LIFT 位姿到 PLACE 安全走廊入口是否可达。
- 与其他待抓物料、地面和已知障碍物是否存在碰撞风险。

预检只计算可行性和代价，不实际移动机械臂。可以先采用 IK + 关键 waypoint 检查，后续再加入完整 Cartesian fraction 预测和可达性缓存。

以候选左下角 `(x_lo,y_lo)` 表示：

```text
X = {
  area.x_min,
  area.x_max - eff_L,
  each placed.x_lo,
  each placed.x_hi - eff_L,
  each placed.x_hi + safe_gap,
  each placed.x_lo - eff_L - safe_gap
}

Y = {
  area.y_min,
  area.y_max - eff_W,
  each placed.y_lo,
  each placed.y_hi - eff_W,
  each placed.y_hi + safe_gap,
  each placed.y_lo - eff_W - safe_gap
}
```

对每个可达 `pick_id` 枚举 `X×Y` 后依次：去重、边界检查、碰撞检查、首块锚定检查、连通性检查。中心坐标由几何层计算：

```text
x = x_lo + eff_L/2
y = y_lo + eff_W/2
```

不得从 VLM reason 或连续输出推导中心坐标。

### 5.3 候选接触和边界覆盖

- 共享边接触只在另一轴投影有正长度交集时成立，角点相碰不算稳定接触。
- 箱间预期间隙为 4mm，判断接触时使用 6mm 容差吸收物理漂移。
- 左/下边界区间分别合并，间隔不超过 6mm 时视为连续覆盖。
- 记录共享接触长度，而不只记录“贴边数量”；长边充分接触优于很短的擦边接触。

### 5.4 候选去重与多样性

- 坐标差小于 `1mm` 且 yaw 相同的候选合并。
- Top-K 中若两个候选中心小于 `10mm`、yaw 相同且 completion 指标近似，只保留更优者。
- 至少保留不同朝向或不同填缝策略的候选，避免给 VLM十个几乎相同的选择。

## 6. “全局近优”的计算方法

### 6.1 不能复用当前受限 fallback 的调用方式

当前执行恢复会先把 `remaining` 缩减成一个预定 `required_pick_id`，再调用 `_single_step_fallback()`。这种方式既无法比较其他 SKU 先放的结果，得到的也只是“放完当前一块后的局部包围盒”，不是所有剩余 SKU 放完后的全局质量。

新接口应为：

```python
generate_topk_candidates(
    placed=all_actual_placed,
    remaining=all_remaining,
    pick_poses=all_actual_pick_poses,
    robot_state=current_robot_state,
    optimize_pick_order=True,
    place_area=place_area,
    top_k=8,
) -> CandidateSet
```

### 6.2 联合搜索抓取顺序与放置位置

对每个 `(pick_id, place_candidate)` 根候选：

1. 将根候选加入 placed 临时副本。
2. 从剩余集合中再次枚举所有预测可达的下一 `pick_id`，而不是读取固定顺序表。
3. 为每个下一 `pick_id` 使用相同边线组合方法生成合法放置候选。
4. 深度优先搜索所有“顺序×朝向×位置”组合，直到所有 SKU 都已安排。
5. 对完整布局计算词典序几何分数，并累积抓取/运动代价。
6. 保存每个根动作能达到的最佳 completion plan、预测抓取顺序和最终指标。
7. 如果某根动作导致后续无解或轨迹不可达，直接删除。

未来步骤的可达性不能只使用当前关节状态：搜索节点还要保存“上一物料完成 RETREAT 后的预测机器人状态/安全走廊出口”，并以它评估下一 pick。第一阶段可用经过回归的标准 RETREAT/走廊出口姿态近似；后续接入 MoveIt IK/Cartesian 预检得到更准确的分支可达性。

当前最多 6 块，可使用分支定界精确搜索。剪枝条件包括：

- 当前包围盒面积已大于该根候选已有最佳完整解。
- 当前锚定间隙不可能改善。
- 剩余总面积大于可用自由空间。
- 最大自由矩形无法容纳任何下一 SKU 朝向。
- 节点达到 `max_search_nodes`。

如果以后 SKU 数量增加，切换为 beam search 或 A*：每一深度只保留评分最好的 `beam_width` 个部分布局，并对“剩余面积可达到的最小包围盒”使用乐观下界。根候选仍分别评分，避免搜索过早只保留一种抓取顺序。

### 6.3 从联合结果确定下一抓取物料

联合搜索完成后，先按 `pick_id` 对根候选分组。每组最优候选代表“该 SKU 先抓时能够达到的最佳最终布局”。系统按以下规则确定本轮 `selected_pick_id`：

1. 选择完整布局词典序分数最优的分组。
2. 若多个 pick 分组的最终 bbox 面积相差不超过 `pick_order_geometry_tie_ratio=1.01`，优先抓取可达裕度更大、运动成本更低者。
3. 如果某物料仅能在首轮 OMPL 下可达，只有尚未使用首轮 OMPL 时才能参与。
4. 选定后将 `selected_pick_id` 锁定到本轮结束；VLM只看到该物料的近优放置候选，不能改变抓取对象。

这一设计避免了“机械臂已经到 box_A 的 PRE_GRASP，VLM却临时选择 box_B”导致的额外运动、重复规划和状态混乱。

### 6.4 近优过滤

先得到所选 `selected_pick_id` 分组内的最优根候选 `best`，再保留：

```text
candidate.predicted_final_bbox_area
    <= best.predicted_final_bbox_area × 1.03
```

即 VLM 只能在包围盒面积距几何最优不超过 3% 的候选中选择。若不足 K 个就少发，不为了凑数加入明显差的候选。

默认 `K=8`，建议允许配置为 5–10。这里的 Top-K 都属于系统已经选定的同一 `pick_id`，但放置位置/朝向/后续 completion 顺序可以不同。几何最优候选 `c01` 永远保留，作为 API失败和无效输出时的确定性结果。

### 6.5 搜索伪代码

```python
def generate_topk(snapshot):
    roots = []
    for item in snapshot.remaining:
        reachability = evaluate_pick_reachability(item, snapshot)
        if not reachability.feasible:
            continue
        roots += enumerate_candidates(
            item.id,
            snapshot.placed,
            anchor_required=(len(snapshot.placed) == 0),
            reachability=reachability,
        )

    evaluated = []
    for root in roots:
        layout = snapshot.placed + (root,)
        future = remaining_excluding(snapshot, root.pick_id)
        completion = search_best_order_and_placement(layout, future)
        if completion is None:
            continue
        metrics = evaluate_complete_layout(completion)
        evaluated.append(root.with_completion(metrics, completion))

    evaluated.sort(key=lambda c: c.score)
    selected_pick_id = select_next_pick_group(evaluated)
    same_pick = [c for c in evaluated if c.pick_id == selected_pick_id]
    best_area = same_pick[0].predicted_final_bbox_area
    near_optimal = [
        c for c in same_pick
        if c.predicted_final_bbox_area <= best_area * 1.03
    ]
    return CandidateSet(
        selected_pick_id=selected_pick_id,
        candidates=diversify(near_optimal)[:TOP_K],
    )
```

## 7. RGB-D 与几何派生信息

### 7.1 VLM视觉输入

每轮给 VLM 两张图：

1. 当前已有的 PLACE_AREA RGB + 世界高度伪彩图，帮助判断实际码放、漂移、倾斜、遮挡和异常占用。
2. 几何层生成的正交俯视候选图：绘制 PLACE_AREA、实际 placed 轮廓、坐标轴、系统选定下一物料的各 `candidate_id` 半透明轮廓和方向箭头。

第二张图由世界坐标直接绘制，不依赖相机投影，因此候选标注不会出现透视误差。VLM根据候选编号选择，不需要从 RGB-D 中测量世界坐标。

### 7.2 数值高度图

当前 `/palletizing/place_rgbd_image` 是供人和 VLM查看的拼接伪彩图，不能再恢复准确深度。建议 `vision_node.py` 同步新增：

- `/palletizing/place_height_grid`：`sensor_msgs/Image`，编码 `32FC1`，每格保存 world z，建议世界分辨率 `2mm/cell`。
- `/palletizing/place_height_grid_info`：JSON，包含 `capture_id/stamp/origin_xy/resolution/width/height/valid_ratio`。

视觉节点把 crop 深度反投影到 PLACE_AREA 世界 XY 栅格，每格取可靠的最高表面，并过滤离群点。规划节点用它计算：

- 实际占用轮廓和顶面高度。
- 计划矩形与视觉轮廓的 IoU、中心偏差和 yaw 偏差。
- 最大空洞和自由空间连通域。
- 多层候选的支撑高度、支撑率和局部平面度。

第一实施阶段可先用 Gazebo 实测矩形完成 Top-K，并把现有 RGB-D 交给 VLM；数值高度栅格作为第二实施阶段接入，不阻塞单层方案上线。

### 7.3 状态冲突处理

- `/model_states` 与高度图一致：正常生成候选。
- 中心偏差 `>3mm`：以实际状态更新 placed 后重新生成候选。
- 视觉显示倾斜、未知障碍或高度异常：VLM只能返回异常标志；系统不得自行生成新坐标，应选择 `c01`、重新采图或进入安全暂停策略。
- 图像时间戳早于本轮 capture ready，或 state_hash 已改变：不调用/不采纳 VLM，使用最新状态重新规划。

## 8. VLM 输入输出协议

### 8.1 输入

固定 system prompt 只定义角色、选择规则和 JSON schema。每轮动态输入只发送权威事实：

```json
{
  "schema_version": "topk_candidate_v1",
  "request_id": "task42_step03",
  "plan_revision": 3,
  "state_hash": "8c12d40c91af",
  "selected_pick_id": "box_1",
  "pick_order_reason": {
    "predicted_best_compactness": 0.9379,
    "next_best_pick_area_ratio": 1.018,
    "reachability_margin": 0.72
  },
  "placed_actual": [],
  "remaining": [],
  "place_area": {},
  "fill_metrics": {
    "anchor": "left_bottom",
    "bbox_compactness": 0.91,
    "left_coverage": 0.10,
    "bottom_coverage": 0.22,
    "largest_void_area": 0.0004
  },
  "candidates": [
    {
      "candidate_id": "c01",
      "yaw": 0.0,
      "strategy": "fill_bottom_gap",
      "predicted_final_compactness": 0.9379,
      "bbox_area_ratio_to_best": 1.0,
      "contact_length_mm": 96,
      "anchor_gap_mm": 0,
      "largest_void_area": 0.0004,
      "visual_region": "overlay c01"
    }
  ]
}
```

`selected_pick_id` 是系统联合搜索的结果，不是固定表，也不是 VLM可修改字段。VLM不需要看到精确 `x/y` 也能选择候选；为了便于审计可以提供只读坐标，但输出 schema 中禁止坐标和 pick_id 字段，执行层也绝不能使用模型回显值。

### 8.2 输出

```json
{
  "schema_version": "topk_candidate_v1",
  "request_id": "task42_step03",
  "plan_revision": 3,
  "state_hash": "8c12d40c91af",
  "candidate_id": "c03",
  "confidence": 0.86,
  "visual_assessment": {
    "scene_consistent": true,
    "placed_drift": false,
    "tilt_or_stack_anomaly": false,
    "unknown_obstacle": false
  },
  "reason": "c03与当前实际轮廓接触充分，未扩大内部空洞。"
}
```

严格拒绝以下输出：

- 返回不在当前 CandidateSet 中的 ID。
- `request_id/state_hash/plan_revision` 不一致。
- 返回 `pick_id/x/y/z/yaw` 并试图更换系统选定物料或覆盖候选表。
- scene 不一致却仍声称可安全执行。
- JSON 无法解析或缺少必需字段。

### 8.3 上下文管理

- 首轮发送固定 system 规则；后续保留 system 和最多 2 个最近结果，避免上下文无限增长。
- 历史只记录 `{step,candidate_id,executed_actual_pose,outcome,visual_assessment}`。
- 不把 `source/timestamp`、完整旧 prompt、旧候选表和几何修正 reason 作为 assistant 模板反复传入。
- 每轮动态 snapshot 是唯一权威状态，历史与 snapshot 冲突时必须服从 snapshot。
- Chat Completions 类 API 通常没有自动永久会话记忆；客户端仍需在每次请求中携带必要 system 和有限历史。上下文优化的目标是减少重复动态内容和错误模板，不是假设服务端保存了未发送的规则。

## 9. 几何回填与最终仲裁

### 9.1 正常路径

```python
selection = vlm_client.select_candidate(candidate_set, images)
candidate = candidate_set.by_id(selection.candidate_id)

assert selection.state_hash == current_state_hash
assert candidate.pick_id == candidate_set.selected_pick_id
assert validate_candidate_against_current_state(candidate)

action = {
    "pick_id": candidate.pick_id,
    "x": candidate.x,
    "y": candidate.y,
    "yaw": candidate.yaw,
    "candidate_id": candidate.candidate_id,
    "source": "vlm_candidate",
    "geometry_metrics": candidate.metrics,
    "reason": selection.reason,
}
```

回填后必须针对最新 placed 再做一次几何校验，防止 VLM等待期间物料发生漂移。

### 9.2 降级路径

| 情况 | 执行动作 | source |
|---|---|---|
| VLM正确选择当前候选 | 回填所选候选 | `vlm_candidate` |
| VLM输出无效 ID/格式 | 执行 c01 | `geometry_override_invalid_vlm` |
| API过载、超时或网络失败 | 执行 c01 | `api_fallback` |
| RGB-D 缺失或过期 | 执行 c01，可配置是否暂停 | `geometry_no_fresh_rgbd` |
| state_hash 在等待中变化 | 丢弃响应并重新生成候选 | `stale_replan` |
| 所选候选因实际漂移失效 | 重生成 CandidateSet，不做局部推开 | `geometry_replan` |
| 无任何完整可行布局 | 不发布危险坐标，进入明确失败/暂停 | `no_feasible_plan` |

新主链不再调用 `_corrective_supervise()` 对 VLM坐标做 84–94mm 式平移。若保留兼容模式，只允许 `≤10mm` 的小范围吸附，并标记 `geometry_snap`；超过阈值直接选择 c01。

## 10. ROS 数据流和时序

```text
palletizing_task_node
  1. GO_HOME/上一块 RETREAT 完成，刷新 placed_actual 和所有待抓物料位姿
  2. 调用共享 SingleLayerCandidatePlanner
  3. 对所有可达 pick_id 联合搜索抓取顺序和放置位置
  4. 锁定 selected_pick_id，按原状态链进入该物料 PRE_GRASP
  5. PRE_GRASP 到位后请求并等待 fresh PLACE RGB-D
  6. 发布 /palletizing/next_action_request
       {request_id,state_hash,selected_pick_id,placed,remaining,place_area}
                         ↓
vision_node ── place_rgbd_image/place_height_grid ──→ vlm_planner_node
                         ↓
vlm_planner_node
  7. 用同一共享规划器复核并重算所选 pick 的 Top-K 放置候选
  8. 生成候选俯视图，调用 PalletVLMClient.select_candidate()
  9. 校验响应并从候选表回填精确位姿
 10. 发布 /palletizing/next_action
       {request_id,state_hash,candidate_id,x,y,yaw,source,metrics}
                         ↓
palletizing_task_node
 11. 检查 request_id、selected_pick_id
 12. 沿现有机械状态链从 GRASP 继续执行
 13. 稳定后用 Gazebo/RGB-D 更新 actual placed
 14. 下一轮重新联合规划抓取顺序与放置位置
```

实际实现采用任务节点和 VLM节点共同导入无 ROS 状态的共享规划模块，而没有新增 order topic；这样减少异步握手和串轮风险。顺序规划仍发生在进入 PRE_GRASP 前，因此不会出现已经到 A 上方又改抓 B 的问题。最新 RGB-D 在所选物料 PRE_GRASP 到位后采集。请求和响应均带 `request_id`。

## 11. 文件级实施清单

| 文件 | 改动 |
|---|---|
| `aubo_palletizing/geometry_candidate_planner.py` | 新增候选 dataclass、全部 remaining 的抓取顺序×放置联合搜索、边线组合、碰撞/接触、指标、近优过滤和候选俯视图。 |
| `aubo_palletizing/vlm_planner_node.py` | 新增顺序规划请求/响应；将 `_generate_single_step_worker()` 改为“锁定动态 selected_pick→Top-K→VLM选ID→几何回填”；输出候选审计信息。 |
| `aubo_palletizing/vlm_client.py` | 新增 `select_candidate()`、新 system/dynamic prompt 和严格响应 schema；精简历史；不再接受连续放置坐标。 |
| `aubo_palletizing/vision_node.py` | 第二阶段新增 world XY 数值高度栅格及 metadata；继续发布现有 RGB-D 组合图。 |
| `aubo_palletizing/palletizing_task_node.py` | `_prepare_next_pick()` 从固定表改为请求动态顺序；请求/响应增加 `request_id`；到达所选 PRE_GRASP 后再请求 VLM放置选择；状态名称不改。 |
| `config/palletizing_params.yaml` | 新增 planning mode、Top-K、搜索、阈值、RGB-D 新鲜度和多层参数。 |
| `launch/vision_palletizing.launch.py` | 暴露新参数并保持旧模式可回滚。 |
| `test/test_geometry_candidate_planner.py` | 候选生成、碰撞、锚定、全局评分、确定性和无解测试。 |
| `test/test_vlm_candidate_protocol.py` | JSON schema、过期响应、非法 ID、API fallback 和回填不可篡改测试。 |
| `plan/test_results/capture_vlm_test_artifacts.py` | 保存每步 CandidateSet、候选俯视图、脱敏 VLM输入输出、最终指标。 |

建议新旧模式并存：

```yaml
planning_mode: topk_vlm       # raw_vlm / topk_vlm / geometry_best
pick_order_mode: joint_search # joint_search / legacy_fixed（仅回归）
top_k: 8
near_optimal_area_ratio: 1.03
pick_order_geometry_tie_ratio: 1.01
safe_gap: 0.004
contact_tolerance: 0.006
first_anchor_max_gap: 0.005
max_geometry_snap: 0.010
height_grid_resolution: 0.002
rgbd_max_age: 2.0
max_search_nodes: 1500000
beam_width: 200
```

`geometry_best` 使用同一候选生成器但直接执行 c01，可用于无 API基线和回归；`raw_vlm` 只用于对照，不作为默认生产模式。

## 12. 分阶段实施步骤

### 阶段 A：冻结基线和指标

1. 将当前 `2026-07-19_vlm_main_chain` 作为坏布局回放样本。
2. 将 fallback 的 `0.045632m² / 93.79%` 作为当前单层几何参考。
3. 增加统一指标函数，确保离线 JSON 和运行时日志计算完全一致。

交付：指标单元测试和基线报告，不改变运行行为。

### 阶段 B：抽取几何 Top-K 引擎

1. 新建 `geometry_candidate_planner.py`。
2. 实现快照、候选、完整布局搜索和 score。
3. 对所有可达 remaining 同时枚举下一 pick，未来每层继续枚举顺序。
4. 将最终空间指标作为主目标，可达性作为硬约束，运动成本作为近似几何解的平局项。
5. 首块强制左下锚定。
6. 输出动态 selected_pick、Top-K JSON、预测后续顺序和 completion 指标。

交付：`geometry_best` 模式能够复现或接近 `93.79%`，且不调用 VLM。

### 阶段 C：改造 VLM 为候选选择器

1. 新增 `select_candidate()`，输入 CandidateSet 和两张图。
2. 采用严格 JSON schema，只接受 candidate_id。
3. 实现 ID、request_id、state_hash 和 revision 校验。
4. API/JSON/非法选择全部确定性降级至 c01。
5. 只把精简的已执行结果写入上下文。

交付：mock VLM选择任意 Top-K 时，执行坐标必须与候选表逐位一致。

### 阶段 D：接入现有 ROS 主链

1. 新增 order plan 握手，由 planner 在进入 PRE_GRASP 前动态返回 selected_pick_id。
2. `/next_action_request` 增加 request_id 和 selected_pick_id。
3. planner 在后台线程内复核所选 pick 的候选并完成 VLM调用。
4. `/next_action` 保留现有 `x/y/yaw` 兼容字段，并新增候选审计字段。
5. task node 检查 request_id 和 selected_pick_id 后按原状态机执行。
6. 执行失败重新采集实际状态并重算顺序，不复用旧候选。

交付：六块真实 API完整流程，无重复抓取、瞬移、额外回 Home 或旧响应串轮。

### 阶段 E：数值 RGB-D 几何闭环

1. 发布 world XY `32FC1` 高度栅格和 metadata。
2. 计算计划矩形与实际轮廓差异、空洞和高度层。
3. 候选生成使用融合后的实际占用状态。
4. VLM输入增加候选俯视图和数值派生摘要。

交付：手工移动/旋转一个已放物料后，下一轮候选自动随实际占用更新。

### 阶段 F：多层扩展

按第 13 节加入支撑面、z/layer 和三维目标，单层测试全部保持通过后再启用。

## 13. 多层扩展逻辑

多层时每个候选扩展为 `(x,y,z,yaw,layer)`：

1. 从高度栅格和 placed 顶面生成离散支撑平面。
2. 候选底面必须落在同一高度平面，`z=support_z+box_height/2`。
3. 候选底面与支撑区域相交面积比例建议 `support_ratio≥0.95`。
4. 候选重心投影必须位于支撑多边形内，并保留边缘裕度。
5. 禁止跨越明显不同高度的物料顶面，除非存在经过验证的桥接规则。
6. 增加 SKU 重量、承重、允许朝向和易碎属性。
7. 完成布局的首要目标改为最小占用体积/层数，其次最大化每层紧凑率、交错接缝和稳定性。

多层 score 建议：

```text
(
  incomplete_count,
  final_stack_height,
  final_bbox_volume,
  -minimum_support_ratio,
  stability_penalty,
  internal_void_volume,
  boundary_and_contact_metrics,
)
```

VLM仍只在几何验证后的候选中选择，不获得绕过支撑约束的权限。

## 14. 日志与可追溯性

每一步保存：

```text
step_01/
  snapshot.json
  height_grid.npy                 # 接入阶段 E 后
  place_rgbd.png
  candidate_overlay.png
  candidates_all.json
  candidates_topk.json
  vlm_request_sanitized.json
  vlm_response.json
  selected_action.json
  executed_actual_pose.json
  metrics_after_place.json
```

终端至少输出：

- 候选总数、合法数、完整可行根候选数、搜索节点和耗时。
- c01 与所选候选的最终 bbox、紧凑率、边界覆盖、空洞和面积比。
- VLM选中的 candidate_id、置信度、视觉异常标志。
- 最终 action 的 `source/request_id/state_hash/candidate_id`。
- 规划位姿、执行位姿、漂移量和是否触发重规划。

API Key、Authorization header 和原始敏感信息不得写入工件。

## 15. 测试方案

### 15.1 单元测试

- 首块对所有可达 SKU 生成左下锚定候选；在当前回归场景中，若算法选择 box_4，其中心应接近 `(0.360,0.110)`，但测试不得强制首抓必须是 box_4。
- 改变 SKU 尺寸、spawn 位置或某个 pick 的可达性后，selected_pick_id 应按全局结果改变，而不是继续返回静态顺序。
- 对小规模场景穷举验证，联合搜索给出的抓取顺序和最终 bbox 必须等于暴力搜索最优解。
- 0/90°有效尺寸、区域边界、4mm 间隙和共享边长度正确。
- 同一 snapshot 多次运行得到完全相同的候选 ID 和排序。
- 无后续完整解的根候选不会进入 Top-K。
- Top-K 每个候选的最终 bbox 不超过 c01 的 103%。
- VLM无法通过输出 x/y 或伪造 candidate_id 改变执行位姿。
- state_hash/request_id 不匹配时响应被丢弃。

### 15.2 离线回放

使用 `2026-07-19_vlm_main_chain` 的每步 placed 状态回放：

- 首步不得再出现区域中心候选。
- 对错误中心布局，系统应给出当前状态下最优的修复候选，而不是局部推开。
- 保存候选俯视图供人工审核。
- 不调用真实 API即可测试 c01 和 mock VLM选择。

### 15.3 仿真集成测试

依次运行：

1. `planning_mode=geometry_best`：验证候选引擎和执行链。
2. `planning_mode=topk_vlm` + mock 固定选 c01：结果应与 geometry_best 一致。
3. mock 选择 Top-K 中最差合法项：仍须满足 103% 质量下限。
4. 模拟 API 429、超时、非法 JSON、错误 ID：均应执行 c01，不停机。
5. 真实 VLM API：检查选择、图像、上下文和执行结果。
6. 多个 spawn seed 重复运行，避免只适配一个场景。
7. 更换 SKU 数量、尺寸组合和初始位置，确认抓取顺序动态变化且仍以最终紧凑性为主目标。
8. 人为令当前几何最优首选物料不可达，确认算法选择次优可达物料而不是任务停滞。

## 16. 第一阶段验收标准

必须同时满足：

- 6/6 物料完成，最终状态为 DONE。
- 机械链没有新增中间 Home、重复抓取或 Gazebo 瞬移。
- 首块左、下边界间隙均 `≤5mm`。
- 最终包围盒面积 `≤0.0470m²`，即几何参考 `0.045632m²` 的约 103%。
- 最终包围盒紧凑率 `≥90%`，目标接近 `93.79%`。
- 所有被执行动作均能反查到当轮不可变 CandidateSet。
- 抓取顺序中每个 pick 都能反查到当轮联合搜索结果和可达性报告，不得读取固定 box ID 表。
- VLM直接坐标覆盖次数为 0。
- API失败或非法响应时确定性执行 c01。
- 水平放置误差 `≤2mm`，稳定后漂移 `≤3mm`。
- 至少 5 个不同 spawn seed 全流程通过，并汇总均值、最差值和失败率。

## 17. 性能预算

建议第一阶段预算：

- 候选生成与全局搜索：目标 `<1s`，上限 `3s`。
- 候选俯视图生成：`<100ms`。
- VLM API：沿用当前约 `3–10s`，超时后执行 c01。
- 整个规划等待不能阻塞 ROS订阅和状态反馈，继续使用后台 worker。
- 达到 `max_search_nodes` 时输出 `search_truncated=true`；即使截断，也只能发布已有完整解，不能发布部分布局。

## 18. 风险与控制

| 风险 | 控制措施 |
|---|---|
| 联合搜索顺序使分支数快速增长 | 小规模使用分支定界；SKU 增多时使用状态缓存、beam search/A* 和面积乐观下界。 |
| 几何最优顺序包含轨迹不可达 pick | 将可见性、IK和 Cartesian 通道作为根候选硬约束，运动成本作为平局项。 |
| PRE_GRASP 后最新图像使已选 pick 失效 | 不让 VLM换 pick；安全退出当前预抓取并以最新状态重新做顺序规划。 |
| VLM偏爱视觉上好看但几何略差的方案 | 只暴露 103% 内的近优候选，几何质量底线不可越过。 |
| RGB-D透视/无效深度 | 使用世界 XY 高度栅格，VLM图像只作为辅助。 |
| VLM响应串轮 | request_id + state_hash + plan_revision 三重绑定。 |
| 物料在 API等待期间漂移 | 回填前刷新实际状态并再次校验，变化则重规划。 |
| 新逻辑影响已验证执行链 | `planning_mode` 特性开关，geometry_best 和旧 raw_vlm 可独立回归/回滚。 |

## 19. 审核时需要确认的默认决策

实施前建议确认以下默认值；若无异议，按推荐值执行：

1. 第一阶段即启用系统联合搜索抓取顺序与放置位置；VLM不直接选择 SKU。
2. 空间布局为主目标；不同首抓物料的最终 bbox 面积在 `1%` 内时，再用可达裕度和运动成本决定顺序。
3. 锚定角固定为 PLACE_AREA 左下角。
4. `K=8`，且 Top-K 属于系统已选定的同一个下一物料。
5. 近优阈值为该 pick 几何最优最终 bbox 面积的 `103%`。
6. 首块边界间隙阈值 `5mm`，箱间安全间隙 `4mm`，接触容差 `6mm`。
7. 几何小吸附上限 `10mm`；正式 topk 模式原则上无需坐标吸附。
8. VLM/API异常时自动执行所选 pick 的 c01，而不是暂停任务或更换物料。
9. 单层动态顺序 Top-K 通过验收后再接入数值高度栅格和多层候选。

## 20. 推荐实施顺序总结

```text
统一指标与基线
  → 抽取 ReachabilityEvaluator + GeometryCandidatePlanner
  → 联合搜索动态 selected_pick_id 与放置位置
  → geometry_best 复现 ≥90% 紧凑率
  → VLM 改为 candidate_id 选择
  → request_id/state_hash 防串轮
  → 接入现有机械主链
  → 保存逐步候选和选择工件
  → 真实 API 多 seed 验收
  → 数值 RGB-D 占用/高度闭环
  → 多层支撑与三维优化
```

该顺序能把“几何质量是否正确”和“VLM是否正确选择”分开验证。即使 VLM过载、断网或选择失败，系统仍执行同一候选集合中的几何最优 c01，空间利用率不会退化到本次 69.13% 的中心扩散布局。

## 21. 单层实现结果（2026-07-21）

已完成：

- 新增 `geometry_candidate_planner.py`，联合搜索动态抓取顺序、0/90°朝向和单层放置位置。
- `_prepare_next_pick()` 已删除固定 box ID 表，改为每轮从全部 remaining 动态选择 `selected_pick_id`。
- VLM改为只能返回 `candidate_id`；连续坐标从 CandidateSet 回填。
- `request_id/state_hash/plan_revision` 已用于 VLM响应校验。
- API失败、非法 ID、坐标篡改和视觉异常均确定性回退 c01。
- 发布 `/palletizing/candidate_set` 和 `/palletizing/candidate_overlay`，采集器同步保存每步候选、叠加图和最终动作。
- 当前 6 SKU 离线逐轮闭环得到 `0.184×0.248=0.045632m²`、紧凑率 `93.79%`。
- 新增 6 个几何/协议自动测试并全部通过。

本轮明确未实现：

- 多层 `z/layer`、支撑率、重心和承重规划。
- 世界 XY `32FC1` 数值高度栅格；当前仍使用 PLACE RGB-D 组合图作为 VLM视觉输入，几何事实来自 Gazebo实测 placed。
- MoveIt 离线 IK/Cartesian dry-run 可达性评分。目前顺序规划使用视觉有效性、工作半径和运动距离预检，实际轨迹仍由现有状态机验证；PRE_GRASP 连续失败时会排除该物料作为当前根并重算顺序。
