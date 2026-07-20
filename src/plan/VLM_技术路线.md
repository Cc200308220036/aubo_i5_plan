# VLM 码垛技术路线（汇报版）

> 本文档总结当前阶段（多 SKU 单层码垛）基于 VLM 的逐块闭环规划实现方式，
> 包括系统架构、关键算法、优化历程与下一步计划。
> 对应代码位于 `src/aubo_palletizing/aubo_palletizing/`。

---

## 一、总体目标

在 Gazebo 仿真环境中，让 Aubo i5 机械臂把 Pick 区随机摆放的 **6 个不同尺寸物料块**
逐个搬运到指定 Place 区，完成**紧凑、无重叠、中心实心**的单层码垛，
由视觉感知 + VLM 决策 + 几何监督 + 运动规划闭环执行。

| 项目 | 配置 |
|------|------|
| 机械臂 | Aubo i5（6 自由度，工作半径 0.88 m） |
| 末端执行器 | 吸盘（IFRA LinkAttacher 物理绑定） |
| 视觉 | Pick 区 RGB-D 相机 + 深度几何视觉（非颜色分割） |
| VLM | 智谱 GLM-4.6V（视觉语言模型，单步决策） |
| 物料块 | 6 种 SKU，尺寸 0.06×0.06 ~ 0.12×0.10，高度统一 0.06 m |
| 码放区域 | 中心 (0.45, 0.21)，尺寸 0.28×0.30 m，利用率上限 ~51% |

---

## 二、系统架构

### 2.1 节点拓扑

```
┌──────────────┐   RGB-D    ┌──────────────┐   scene_info   ┌──────────────────┐
|  Gazebo      |───────────▶| vision_node  |───────────────▶| vlm_planner_node |
| (pick_camera)|            | (RGB-D 几何  |   SoM 标注图   | (VLM + 监督 +    |
└──────────────┘            |  视觉定位)   |───────────────▶|  fallback)       |
                            └──────────────┘                └──────┬───────────┘
                                                                  | next_action
                                                                  ▼
┌──────────────────────────────────┐   next_action_request   ┌──────────────────┐
| palletizing_task_node            |◀────────────────────────| (话题双向闭环)   |
| (11 步状态机：GO_HOME→ASK_VLM→   |────────────────────────▶|                  |
|  PRE_GRASP→GRASP→...→RETREAT)    |                         └──────────────────┘
└──────┬───────────────────────────┘
       | MoveGroup / ExecuteTrajectory
       ▼
┌──────────────────┐
| MoveIt2 + Gazebo |
| (OMPL + 控制器)  |
└──────────────────┘
```

### 2.2 核心节点职责

| 节点 | 文件 | 职责 |
|------|------|------|
| `vision_node` | `vision_node.py` | RGB-D 深度→heightmap→几何分割→尺寸估计→SKU 匹配→生成 SoM 标注图 + scene_info |
| `vlm_planner_node` | `vlm_planner_node.py` | 接收单步请求→调用 VLM→几何校验→修正监督→贴边吸附→fallback→发布 next_action |
| `palletizing_task_node` | `palletizing_task_node.py` | 11 步状态机，逐块闭环，每放完一块回到 ASK_VLM |
| `spawn_boxes_node` | `spawn_boxes_node.py` | 在 Pick 区随机生成 6 个物料块 |
| `suction_controller_node` | `suction_controller_node.py` | 吸盘 attach/detach 控制 |

### 2.3 逐块闭环通信

```
task_node ──next_action_request──▶ planner_node
   ▲                                  │
   │                                  ▼
   └────────next_action──────────── VLM + 监督
```

- **请求 JSON**：`{placed: [...], remaining: [...], place_area: {...}}`
- **响应 JSON**：`{pick_id, x, y, yaw, source, reason}`
- 每放完一块，task_node 把已放物料追加到 `placed`，从 `remaining` 移除，再次请求

---

## 三、关键技术模块

### 3.1 视觉感知（`vision_node.py`）

**特点**：纯几何深度视觉，不依赖颜色。

1. 订阅 `/pick_camera/depth/image_raw` + camera_info
2. 投影为俯视 heightmap（分辨率 2 mm/px）
3. 基于高度阈值分割出每个物料块 mask
4. `minAreaRect` 估计物理长宽
5. 与 `SKU_CATALOG` 匹配（容差 ±15 mm）获取 SKU ID 和精确尺寸
6. 反投影到 RGB 空间生成 SoM（Set-of-Mark）标注图
7. 发布 `scene_info`（含每个 box 的 id/尺寸/位姿）+ 标注图

### 3.2 VLM 单步决策（`vlm_client.py`）

**核心思想**：不让 VLM 一次规划全部位置，而是**逐块决策**——每步只选 1 个物料 + 给出 1 个坐标。

#### 3.2.1 边界填充优先策略（`_compute_fill_state`）

把码放过程分三个阶段，强制 VLM 按阶段填充：

| 阶段 | 触发条件 | 目标 |
|------|----------|------|
| **A：下边界行** | 下边界行存在可放物料的 free interval | 沿 y=y_min 从左到右填满整行 |
| **B：左边界列** | 下边界行已满，左边界列存在 free interval | 沿 x=x_min 从下到上填满整列 |
| **C：中间剩余** | 两边都满 | 贴已放物料填充中央空隙 |

`_compute_fill_state` 输出：
- `stage`: A/B/C
- `bottom_free` / `left_free`: 当前阶段的可填 interval 列表
- `bottom_row_top`: 下边界行顶 y 坐标（阶段 B 起点）
- `compactness`: 全局紧凑度（已放面积 / 包围盒面积）

#### 3.2.2 free interval 过滤（2 mm 紧贴容差）

```python
TOLERANCE = 0.002  # 2mm 紧贴容差
return [[a, b] for a, b in intervals
        if (b - a) >= min_dim - TOLERANCE]
```

避免 58 mm 的空位被 60 mm 物料错过，导致误判阶段跳转。

#### 3.2.3 精确坐标计算公式（写入 prompt）

prompt 中给出 8 个贴边坐标公式，杜绝 VLM 凭感觉估坐标：

```
贴区域下边界:  y = y_min + eff_W/2
贴区域左边界:  x = x_min + eff_L/2
贴前块右边:    x = x_right + eff_L/2
贴前块上边:    y = y_top + eff_W/2
...（共 8 条）
```

#### 3.2.4 紧凑度反馈

```python
compactness = 已放物料总面积 / 已放物料最小包围盒面积
```

当 `compactness < 0.7` 且已放 ≥2 块时，prompt 插入警告：
> ⚠ 当前布局稀疏（紧凑度=0.45），本步必须贴已放物料填充空隙，禁止孤立放置。

### 3.3 几何监督修正（`vlm_planner_node.py`）

VLM 输出后必须通过 `_validate_single_step` 校验，失败则进入修正式监督。

#### 3.3.1 校验项（`_validate_single_step`）

- 边界：物料不得越出 place_area（2 mm 裕度）
- 重叠：与已放物料 IoU ≤ 1 mm 容差
- 可达性：坐标在工作空间内

#### 3.3.2 修正式监督（`_corrective_supervise`）

不直接废弃 VLM 坐标，而是迭代最小修正：

1. 检测重叠方向和量
2. 沿冲突轴推开（重叠量 + 2 mm 裕度）
3. **周期性振荡检测**：记录历史位置，发现 A↔B 来回跳则放弃（避免死循环）
4. **贴边吸附**（`_snap_to_nearest_edge`）：推开后扫描所有贴已放物料/区域边界的合法候选，选距离最近的吸附

```python
# 贴边吸附候选生成
candidates = []
for p in placed:
    # 贴 p 的左/右/上/下四条边
    candidates += [贴 p 右边, 贴 p 左边, 贴 p 上边, 贴 p 下边]
# 贴区域四条边界
candidates += [贴下边界, 贴左边界, 贴右边界, 贴上边界]
# 选距离最近 + 合法 + 优先贴已放物料
candidates.sort(key=lambda c: (c.dist, 0 if c.is_to_box else 1))
```

#### 3.3.3 Fallback 几何规划（`_single_step_fallback`）

VLM + 修正都失败时启用，**贴边优先三级候选**：

1. **候选1**：贴每个已放物料四条边（按贴边数降序）
2. **候选2**：贴区域四条边界关键点
3. **候选3**：网格扫描兜底

`count_adjacent` 函数统计候选位置贴住几个已放物料或边界，贴边数越多越优先。

### 3.4 运动规划（`palletizing_task_node.py`）

11 步状态机：

```
IDLE → GO_HOME → ASK_VLM → PRE_GRASP → GRASP → ATTACH
     → LIFT → PRE_PLACE → PLACE → DETACH → RETREAT → ASK_VLM（循环）
```

- **OMPL 规划**：长距离关节空间运动（GO_HOME/PRE_GRASP/PRE_PLACE/RETREAT）
- **笛卡尔直线规划**：短距离 z 轴上下（GRASP/PLACE 上下 5 mm 精确接触）
- **Planning Scene**：动态添加/移除物料块碰撞体，attach/detach 同步 IFRA LinkAttacher

---

## 四、优化历程

### 4.1 第一轮：边界填充优先策略

**问题**：VLM 一次性输出全部位置，坐标估算误差累积，垛堆散乱。

**解决**：
- 改为逐块闭环（每步 1 块）
- 引入 stage A/B/C 阶段化填充
- `_compute_fill_state` 计算 free interval 指导 VLM
- prompt 强化"禁止孤岛放置"

**遗留问题**：下边界行有间隙、小物料放中央导致大空隙。

### 4.2 第二轮：贴边优先 + 紧凑性优化

**实测问题**（来自 `/tmp/palletizing.log`）：

| 步骤 | VLM 输出 | 修正后 | 问题 |
|------|----------|--------|------|
| 4 | (0.35, 0.28) | (0.432, 0.28) | 修正推 82 mm，远离左边界 |
| 5 | (0.35, 0.30) | (0.524, 0.30) | 修正推 174 mm，飞到右侧 |

**五项优化**：

1. **free interval 2 mm 容差**：58 mm 空位能放 60 mm 物料，避免阶段误跳转
2. **贴边吸附**（核心）：修正推开后调用 `_snap_to_nearest_edge`，吸附到最近的贴已放物料/边界位置
3. **fallback 贴边优先**：重写 `_single_step_fallback`，三级候选按贴边数排序
4. **精确坐标公式**：prompt 给出 8 条贴边公式，杜绝 VLM 估算
5. **紧凑度反馈**：`compactness < 0.7` 时警告 VLM 稀疏

**预期效果**：
- 修正后吸附贴边而非飞向空旷处
- 下边界行 58 mm 空隙能被继续填充
- VLM 按公式算坐标，减少 20 mm 误差
- 稀疏布局时 VLM 主动贴边填充

### 4.3 第三轮：贴边但不紧凑问题 + 输出约束层

#### 4.3.1 实测结果（`/tmp/palletizing.log` 2026-07-14）

| 步骤 | pick_id | SKU 尺寸 | VLM 原始 | 最终坐标 | source | 修正量 |
|------|---------|----------|----------|----------|--------|--------|
| 1 | box_2 | 0.12×0.06 | (0.34, 0.09) | (0.37, 0.09) | vlm_corrected | dx=30mm |
| 2 | box_1 | 0.10×0.06 | (0.49, 0.09) | (0.49, 0.09) | vlm ✓ | — |
| 3 | box_3 | 0.08×0.08 | (0.34, 0.16) | (0.35, 0.162) | vlm_corrected | dx=10mm dy=2mm |
| 4 | box_5 | 0.12×0.08 | (0.35, 0.242) | (0.37, 0.244) | vlm_corrected | dx=20mm dy=2mm |
| 5 | box_0 | 0.06×0.06 | — | (0.34, 0.33) | **fallback** | 振荡→左上角 |
| 6 | box_4 | 0.10×0.10 | (0.41, 0.21) | (0.54, 0.31) | **fallback** | 振荡→右上角 |

#### 4.3.2 坐标来源链路（回答"从何而来"）

所有 6 个物料块的放置坐标 **全部来自 `/palletizing/next_action` 话题的 x/y 字段**，该话题由 `vlm_planner_node` 发布。每步坐标经过以下链路生成：

```
task_node 发送 next_action_request
        ↓
vlm_planner_node 接收
        ↓
   ┌─ VLM 单步规划 (plan_next_action)
   │     ↓
   │   校验 (_validate_single_step)
   │     ↓ 通过 → 直接发布
   │     ↓ 失败
   │   几何监督修正 (_corrective_supervise)
   │     ↓ 通过 → 发布 (source=vlm_corrected)
   │     ↓ 失败（振荡/无解）
   └─ fallback 贴边扫描 (_single_step_fallback)
         ↓ 找到合法位置 → 发布 (source=fallback)
         ↓
task_node 接收 next_action → 执行 PRE_GRASP→...→PLACE
```

本次测试 6 步的 source 分布：
- vlm ✓：1 步（box_1）
- vlm_corrected：3 步（box_2, box_3, box_5）
- fallback：2 步（box_0, box_4）— **这两步导致散落**

#### 4.3.3 问题分析：贴边但不紧凑

**现象**：box_0 飞到左上角 (0.34, 0.33)，box_4 飞到右上角 (0.54, 0.31)，中心区域（x≈0.40-0.50, y≈0.15-0.25）空了一大块。

**根因 1：fallback 贴边数统计把"贴区域边界"和"贴已放物料"等同对待**

`count_adjacent` 函数中，贴区域边界 +1，贴已放物料 +1，导致：
- 贴区域左上角（贴左边界+上边界 = 2）> 贴 box_5 右边（贴 box_5 = 1）
- fallback 选了贴角落而非贴已放物料

**根因 2：大物料 box_4 (0.10×0.10) 修正振荡**

VLM 两次想放 box_4 到中心，但中心已被 box_3/box_5 占据，修正时在 box_5 和 box_2 之间周期振荡（A↔B），触发振荡检测放弃，走 fallback。fallback 又选了贴区域右边界角落。

**根因 3：缺少全局紧凑性约束层**

当前流程：VLM → 校验 → 修正 → fallback → **直接发布**
每步只看当前物料是否合法 + 贴边数，不看**放置后整体紧凑度**。导致 fallback 选了贴角落（局部贴边数高）但整体散落（全局紧凑度低）的位置。

#### 4.3.4 理想布局 vs 实际布局

**理想布局**（2-3 条边贴满，中心实心）：
```
区域 0.28×0.30 (x:[0.31,0.59], y:[0.06,0.36])

理想排列（6 SKU 总面积 0.0428 m²，利用率 51%）：
  下边界行(y=0.09): box_2(0.12) + box_1(0.10) + box_0(0.06) = 0.28m 贴满
  第二行(y=0.17):   box_3(0.08) + box_5(0.12) = 0.20m
  中心填充：box_4(0.10×0.10) 放第二行右侧紧贴 box_5
  → 下边界贴满，左边界贴满，中心实心，右上角空 0.08×0.18
```

**实际布局**（贴了 4 条边但中心空）：
```
box_2(0.37,0.09)  box_1(0.49,0.09)          ← 下边界行（只贴 2 块，右空 0.10m）
box_3(0.35,0.162)                           ← 左边界列
box_5(0.37,0.244)                           ← 左边界列
box_0(0.34,0.33)                box_4(0.54,0.31)  ← 飞到左上角+右上角
           ↑ 中心空了一大块 ↑
```

#### 4.3.5 优化方案：增加输出约束层

**回答用户问题**：**是，需要在最后输出坐标部分加一个约束层。**

当前流程改为：
```
VLM → 校验 → 修正 → fallback → 【紧凑性约束层】→ 发布
```

**约束层设计**（`_compactness_constraint` 方法）：

1. **收集所有候选位置**：VLM 原始、修正后、fallback 候选列表中的全部合法位置
2. **对每个候选计算放置后紧凑度**：
   ```python
   def post_compactness(candidate, placed):
       # 模拟放置后的已放列表
       sim_placed = placed + [candidate]
       # 计算包围盒
       bbox_w = max(x_hi) - min(x_lo)
       bbox_h = max(y_hi) - min(y_lo)
       # 紧凑度 = 物料总面积 / 包围盒面积
       total_area = sum(L * W for each placed)
       return total_area / (bbox_w * bbox_h)
   ```
3. **选紧凑度最高的候选**：
   ```python
   candidates.sort(key=lambda c: -post_compactness(c, placed))
   best = candidates[0]
   ```
4. **贴边数加权修正**：`count_adjacent` 中"贴已放物料"权重为 2，"贴区域边界"权重为 1，避免角落优先
5. **紧凑度阈值卡控**：若最佳候选紧凑度 < 0.6，强制从"贴已放物料"候选中选（排除贴区域边界角落）

**fallback 排序策略调整**：
```python
# 旧：按贴边数降序（贴区域角落=2 优先于贴已放物料=1）
candidates.sort(key=lambda c: -c[5])

# 新：综合评分 = 贴已放物料数 * 2 + 贴区域边界数 * 1 + 紧凑度增益
def score(c):
    box_adj, boundary_adj = split_adjacent(c)  # 拆分贴边类型
    post_comp = post_compactness(c, placed)
    return box_adj * 2 + boundary_adj * 1 + post_comp * 3
candidates.sort(key=lambda c: -score(c))
```

#### 4.3.6 预期效果

| 场景 | 优化前 | 优化后 |
|------|--------|--------|
| box_0 第5步 | 贴左上角角落 (0.34,0.33) | 贴 box_5 右边 (0.49,0.244) 填中心 |
| box_4 第6步 | 贴右上角角落 (0.54,0.31) | 贴 box_1 上边 (0.49,0.15) 填中心 |
| 最终紧凑度 | ~0.45（中心空） | ≥0.7（中心实心） |
| 贴边策略 | 贴区域边界优先 | 贴已放物料优先 + 紧凑度卡控 |

---

## 五、当前状态与下一步

### 5.1 当前阶段成果

- ✅ 6 SKU 单层码垛完整闭环
- ✅ RGB-D 几何视觉定位 + 尺寸估计
- ✅ VLM 逐块决策 + 边界填充阶段化
- ✅ 几何监督修正 + 贴边吸附
- ✅ fallback 贴边优先兜底
- ✅ 紧凑度反馈防稀疏
- ✅ 周期性振荡检测防死循环
- ⚠️ **待解决**：fallback 贴角落导致中心空（第三轮优化目标）

### 5.2 待实施（第三轮优化）

- [ ] 实现 `_compactness_constraint` 输出约束层
- [ ] 调整 `count_adjacent` 权重：贴已放物料=2，贴区域边界=1
- [ ] fallback 排序改为综合评分（贴边类型 + 紧凑度）
- [ ] 重新测试验证中心实心、紧凑度 ≥0.7

### 5.3 下一步：多层码垛

| 议题 | 说明 |
|------|------|
| 层间支撑 | 上层物料必须跨接在下层两块物料之上，不得悬空 |
| 层间高度对齐 | 同层物料顶面 z 一致 |
| 重心稳定 | 上层重心投影在下层支撑面内 |
| 层间旋转交错 | 上下层方向交错（类似砌砖墙） |

---

## 六、关键文件清单

| 文件 | 模块 | 行数 | 作用 |
|------|------|------|------|
| `vlm_client.py` | VLM 客户端 | ~850 | GLM-4.6V 调用、prompt 构建、fill state 计算 |
| `vlm_planner_node.py` | 规划节点 | ~1300 | 单步规划主流程、校验、修正、贴边吸附、fallback |
| `vision_node.py` | 视觉节点 | ~800 | RGB-D heightmap 分割、尺寸估计、SoM 标注 |
| `palletizing_task_node.py` | 任务状态机 | ~1900 | 11 步状态机、MoveIt 调用、attach/detach |
| `plan_validator.py` | 计划校验 | ~250 | 边界/重叠校验、fallback 全量规划 |
| `pallet_positions.py` | 配置 | ~200 | SKU 目录、PLACE_AREA、初始位姿 |
| `size_estimator.py` | 尺寸估计 | ~120 | heightmap mask → 物理尺寸 → SKU 匹配 |
| `spawn_boxes_node.py` | 场景生成 | ~150 | Pick 区随机生成 6 物料块 |
