# GOPT 移植分析与 VLM 融合方案

> 本文档分析 `/home/cyw/桌面/GOPT-main` 项目（3D 装箱 DRL）能否移植到
> 当前aubo_ros2_ws码垛任务，并设计 VLM 与 GOPT 融合的架构方案。

---

## 一、GOPT 项目概述

### 1.1 项目定位

GOPT（Generalizable Online 3D Bin Packing via Transformer-based DRL）是
RA-L 2024 论文开源实现，用 **Transformer + PPO 强化学习** 解决**在线 3D 装箱
问题（Online 3D-BPP）**：
- 在线：物料逐个到达，到达后才知道尺寸，必须立即决定放哪
- 3D：箱子是 3D 容器（默认 10×10×10），物料可堆叠多层
- 目标：最大化空间利用率（volume ratio）

### 1.2 核心模块

| 模块 | 文件 | 作用 |
|---|---|---|
| PackingEnv | [env.py](file:///home/cyw/桌面/GOPT-main/envs/Packing/env.py) | Gym 环境，封装装箱状态机 |
| Container | [container.py](file:///home/cyw/桌面/GOPT-main/envs/Packing/container.py) | 容器，维护 heightmap、候选位置 |
| EMS | [ems.py](file:///home/cyw/桌面/GOPT-main/envs/Packing/ems.py) | Empty Max Space 候选位置生成 |
| ShareNet | [model.py](file:///home/cyw/桌面/GOPT-main/model.py) | Transformer 编码器 + Actor/Critic |
| MaskedPPO | masked_ppo.py | 带 action mask 的 PPO 策略 |
| ts_train / ts_test | | 训练 / 评估入口 |

### 1.3 状态/动作/观测设计

**观测** `obs`（拼接向量）：
```
[ heightmap (L×W) , next_box_size (l,w,h,w,l,h), candidates (k×6) ]
```
- heightmap：L×W 网格，每格记录当前最高 z
- next_box_size：下一个待装物料尺寸（含旋转枚举 [l,w,h] 和 [w,l,h]）
- candidates：k_placement（默认 80）个候选放置位置，
  每个位置 6 维 (x1,y1,z1,x2,y2,H)

**动作**：Discrete(k_placement)，即从 k 个候选中选一个。
若 enable_rotation，动作空间 ×2（k 个位置 × 2 朝向）。

**mask**：标记哪些候选位置合法（不越界、不悬空、不重叠）。

### 1.4 EMS（Empty Max Space）算法

GOPT 的核心创新之一是 **Placement Generator**：
- 通过 heightmap 梯度找"角点"（corners）
- 从角点向四周扩展，找最大可用空空间（EMS）
- 每个 EMS 表示一个 `[x1,y1,z1, x2,y2,H]` 长方体空区域
- 只在 EMS 角点处生成候选放置位置，避免全空间搜索

这样把"连续空间放置"离散化为"k 个候选位置选择"，
让 RL 策略只需做分类决策。

### 1.5 Transformer 架构（ShareNet）

```
item_encoder(3→32→embed)    placement_encoder(6→32→embed)
        ↓                           ↓
   ┌─ EncoderBlock × N 层 ─────────────┐
   │  item self-attn                   │
   │  ems self-attn (带 mask)           │
   │  cross-attn: ems attends to item  │
   │  cross-attn: item attends to ems  │
   └───────────────────────────────────┘
        ↓                           ↓
   ActorHead: bmm(item, ems) → logits (k 个候选的评分)
   CriticHead: concat(sum(item), sum(ems)) → V(s)
```

关键：**cross-attention 让 item 和 ems 互相注意**，
学习"这个物料适合放在哪个空空间"。

### 1.6 训练/推理流程

```
训练: ts_train.py
  - 128 个并行环境随机生成装箱序列
  - PPO 收集 trajectory，更新 ShareNet
  - 1000 epoch，每 epoch 40000 step

推理: ts_test.py
  - 加载 policy_step_final.pth
  - 逐个 box：env 给出 candidates+mask → policy 选一个 → env.step
  - 输出平均空间利用率
```

---

## 二、码垛任务 vs GOPT 装箱任务对比

| 维度 | GOPT 3D-BPP | 当前 aubo 码垛 |
|---|---|---|
| **容器** | 3D 箱子 10×10×10（离散网格） | 2D 码放区域 0.28×0.30m（连续坐标） |
| **维度** | 3D（可堆叠多层） | 当前单层（PLACE_Z 固定 0.03） |
| **物料** | 随机生成，逐个到达 | 视觉一次性识别 6 个，全部已知 |
| **在线性** | 在线（下一个未知） | 离线（全部已知，可全局规划） |
| **坐标** | 离散整数网格 (0~9) | 连续浮点米制 (0.31~0.59) |
| **旋转** | 6 种朝向（含 3 轴翻转） | 仅 yaw=0 或 π/2（绕 Z 轴） |
| **决策** | 选 k 个候选位置之一 | 输出 (x, y, yaw) 精确坐标 |
| **目标** | 最大化体积利用率 | 紧凑码放 + 不重叠 + 不越界 |
| **执行** | 纯仿真 step | ROS2 + MoveIt2 + 真实机械臂 |
| **规划方式** | RL 策略网络 | 当前用 VLM（精度不足） |

### 2.1 关键差异点

1. **2D vs 3D**：GOPT 是 3D 堆叠，码垛当前是 2D 单层。
   GOPT 的 heightmap/EMS 在 2D 下退化为更简单的形式。
2. **离线 vs 在线**：GOPT 物料逐个到达，码垛是 6 个全已知。
   码垛可做全局规划，GOPT 只能贪心。
3. **连续 vs 离散**：GOPT 网格化（10×10），码垛连续坐标。
   需要网格化适配或改造 EMS。
4. **执行接口**：GOPT 是 Gym env.step，码垛要发布 ROS2 topic
   驱动机械臂。

---

## 三、移植可行性分析

### 3.1 可直接复用的部分

| GOPT 组件 | 移植价值 | 复用方式 |
|---|---|---|
| **EMS 候选位置生成** | ⭐⭐⭐⭐⭐ | 直接用于码垛的"合法放置点"生成，替代当前 VLM 凭空给坐标 |
| **heightmap 角点检测** | ⭐⭐⭐⭐ | 2D 退化版即可，找已放 box 的角点作为候选 |
| **action mask 思想** | ⭐⭐⭐⭐ | 候选位置合法性过滤（不越界/不重叠） |
| **Container 数据结构** | ⭐⭐⭐ | 维护已放 box 列表 + heightmap，2D 简化 |
| **Transformer 架构** | ⭐⭐ | 码垛规模小（6 box），RL 训练成本高，性价比低 |

### 3.2 难以直接移植的部分

| 项 | 难点 | 解决 |
|---|---|---|
| **RL 策略训练** | 需要 128 并行环境 + 1000 epoch，码垛场景规模小不值得 | 不移植 RL，只移植 EMS + 候选生成 |
| **3D heightmap** | 码垛是 2D 单层，3D 退化 | 简化为 2D 占据图 |
| **离散网格** | 码垛连续坐标 | EMS 用连续坐标输出，或细网格化（如 1cm 一格） |
| **Gym 接口** | ROS2 是异步消息 | 包一层 ROS2 节点适配 |

### 3.3 移植结论

**部分移植，不做全量 RL**：
- ✅ 移植 **EMS 候选位置生成算法**（核心价值）
- ✅ 移植 **heightmap/角点检测**思想
- ✅ 移植 **action mask 合法性过滤**
- ❌ 不移植 **Transformer 网络**（规模不匹配）
- ❌ 不做 **PPO 训练**（成本过高）

**核心收益**：用 EMS 替代当前"VLM 直接给坐标"的模式，
解决 [VLM_test.md 第十三节](file:///home/cyw/aubo_ros2_ws/src/plan/VLM_test.md)
指出的"VLM 不能给精确点"的痛点。

---

## 四、VLM + GOPT 融合架构设计

### 4.1 设计理念

结合两个项目的优势：
- **GOPT 优势**：EMS 算法能生成**合法且紧凑**的候选放置位置
- **VLM 优势**：能理解**语义意图**（选哪个 box、什么策略、放哪个区域）

**分工**：
```
VLM 层（语义决策）        GOPT 层（几何落地）
─────────────            ─────────────
输入: 场景状态             输入: VLM 意图 + 场景状态
输出: 语义意图             输出: 精确合法坐标
  - pick_id                 - EMS 生成候选位置
  - 区域偏好                 - 按 VLM 意图筛选/排序候选
  - 朝向偏好                 - 返回最优候选的精确坐标
  - 策略(紧凑/稳定)
```

这正是 [VLM_test.md 13.4 节](file:///home/cyw/aubo_ros2_ws/src/plan/VLM_test.md)
提出的"VLM 粗规划 + 几何精落地"方向的**具体实现方案**。

### 4.2 整体架构

```
┌─────────────────────────────────────────────────────────┐
│  palletizing_task_node                                  │
│   ASK_VLM 状态 → 发布 next_action_request               │
│        (placed_list, remaining_boxes, place_area)       │
└──────────────┬──────────────────────────────────────────┘
               │
               ▼
┌─────────────────────────────────────────────────────────┐
│  vlm_planner_node (融合层)                              │
│                                                         │
│  ┌─────────────────────────────────────────────────┐   │
│  │ 1. GOPT-EMS 候选生成                             │   │
│  │    输入: placed_list + next_box + place_area     │   │
│  │    输出: candidates[] = [(x,y,yaw,score), ...]   │   │
│  │    算法: 2D EMS 角点检测 + 合法性过滤            │   │
│  └────────────────┬────────────────────────────────┘   │
│                   │                                     │
│  ┌────────────────▼────────────────────────────────┐   │
│  │ 2. VLM 语义决策                                  │   │
│  │    输入: placed + remaining + candidates 摘要    │   │
│  │    输出: {pick_id, region_pref, yaw_pref, ...}   │   │
│  │    方式: GLM-4.6V 思考关闭，纯文本 prompt         │   │
│  └────────────────┬────────────────────────────────┘   │
│                   │                                     │
│  ┌────────────────▼────────────────────────────────┐   │
│  │ 3. 融合选择                                      │   │
│  │    - 按 pick_id 锁定物料                         │   │
│  │    - 按 region_pref 筛选候选                     │   │
│  │    - 按 yaw_pref 筛选朝向                        │   │
│  │    - 在剩余候选中选 score 最高                   │   │
│  │    输出: (pick_id, x, y, yaw) 100% 合法          │   │
│  └────────────────┬────────────────────────────────┘   │
│                   │                                     │
│                   ▼ 发布 next_action                    │
└─────────────────────────────────────────────────────────┘
```

### 4.3 关键模块设计

#### (1) 2D EMS 候选位置生成器（移植自 GOPT ems.py）

```python
class PalletEMS:
    """2D 码放区域的 EMS 候选位置生成器
    
    移植自 GOPT envs/Packing/ems.py，简化为 2D 单层
    """
    def __init__(self, place_area_center, place_area_size, grid_res=0.01):
        self.cx, self.cy = place_area_center
        self.aw, self.ah = place_area_size
        self.res = grid_res  # 网格分辨率 1cm
        # 网格化尺寸
        self.nx = int(self.aw / grid_res)
        self.ny = int(self.ah / grid_res)
    
    def generate_candidates(
        self,
        placed_list: List[Dict],   # 已放 box
        box_size: Tuple[float, float],  # 待放 box (length, width)
        yaw_options: List[float] = [0.0, math.pi/2],
    ) -> List[Dict]:
        """生成所有合法候选放置位置
        
        Returns:
            candidates: [{x, y, yaw, score}, ...]
            - x, y: 世界坐标（连续）
            - yaw: 0 或 π/2
            - score: 紧凑度评分（越高越好）
        """
        # 1. 构建 2D 占据网格（从 placed_list）
        occupancy = self._build_occupancy(placed_list)
        
        # 2. 找角点（移植 compute_corners）
        corners = self._find_corners(occupancy)
        
        # 3. 从角点扩展 EMS（移植 compute_empty_space）
        ems_list = self._expand_ems(corners, occupancy)
        
        # 4. 对每个 EMS + 每个 yaw，生成候选位置
        candidates = []
        for ems in ems_list:
            for yaw in yaw_options:
                eff_L, eff_W = self._effective_size(box_size, yaw)
                # 在 EMS 内找能放下该 box 的位置（优先左下角）
                pos = self._fit_in_ems(ems, eff_L, eff_W)
                if pos is not None:
                    candidates.append({
                        'x': pos[0], 'y': pos[1], 'yaw': yaw,
                        'score': self._compactness_score(pos, placed_list)
                    })
        
        # 5. 过滤：不越界、不重叠（双保险）
        candidates = [c for c in candidates 
                      if self._is_valid(c, box_size, placed_list)]
        
        return candidates
```

#### (2) VLM 语义决策（改造现有 plan_next_action）

```python
def plan_next_action_v2(
    self,
    placed_list,
    remaining_boxes,
    place_area,
    candidates_per_box,  # 新增: 每个 box 的候选位置（来自 EMS）
):
    """VLM 只做语义决策，不做坐标计算"""
    prompt = self._build_semantic_prompt(
        placed_list, remaining_boxes, candidates_per_box)
    
    content = request_vlm(
        images=[],
        prompt=prompt,
        thinking={'type': 'disabled'},  # 关闭思考
        ...
    )
    
    # VLM 输出语义意图，不含坐标
    return parse_response_json(content)
    # 例: {"pick_id": "box_2", "region": "right", 
    #      "yaw_pref": 0, "strategy": "compact"}
```

**prompt 模板**（关键改变：不再要求 VLM 算坐标）：
```
任务：从剩余物料中选一个，并给出放置偏好。

码放区域：中心(0.45, 0.21)，尺寸 0.28×0.30m
已放置物料：[box_0 中心(0.45,0.21) 占据 x=[0.42,0.48] y=[0.18,0.24], ...]
剩余物料：[box_1(0.1×0.06), box_2(0.12×0.06), ...]

每个剩余物料可放置的候选位置（已由几何算法保证合法）：
  box_1: 3 个候选
    - 右侧紧凑放置 (x≈0.50, y≈0.21, yaw=0)
    - 左下角放置 (x≈0.34, y≈0.09, yaw=0)
    - 旋转放置 (x≈0.45, y≈0.27, yaw=π/2)
  box_2: 2 个候选
    - ...

请决策：
1. pick_id: 选哪个物料（考虑尺寸匹配度、空间利用）
2. region: 放哪个区域（left/center/right/top/bottom）
3. yaw_pref: 朝向偏好（0 或 1.5708）
4. strategy: 策略（compact/spread/stable）
5. reason: 理由

输出 JSON，不要输出坐标。
```

#### (3) 融合选择器

```python
def select_action(
    vlm_intent: Dict,           # VLM 语义意图
    candidates_per_box: Dict,   # EMS 候选
    remaining_boxes: List,
) -> Dict:
    """根据 VLM 意图从 EMS 候选中选最优"""
    pick_id = vlm_intent['pick_id']
    region = vlm_intent.get('region', 'any')
    yaw_pref = vlm_intent.get('yaw_pref')
    
    candidates = candidates_per_box.get(pick_id, [])
    if not candidates:
        # VLM 选的 box 没有合法候选，换 box 重选
        return fallback_select(candidates_per_box)
    
    # 按 region 筛选
    if region != 'any':
        filtered = filter_by_region(candidates, region, place_area_center)
        if filtered:
            candidates = filtered
    
    # 按 yaw_pref 筛选
    if yaw_pref is not None:
        filtered = [c for c in candidates if abs(c['yaw'] - yaw_pref) < 1e-3]
        if filtered:
            candidates = filtered
    
    # 在剩余候选中选 score 最高
    best = max(candidates, key=lambda c: c['score'])
    
    return {
        'pick_id': pick_id,
        'x': best['x'],
        'y': best['y'],
        'yaw': best['yaw'],
        'source': 'vlm+ems',
        'reason': vlm_intent.get('reason', '')
    }
```

### 4.4 数据流对比

**当前方案（VLM 直接给坐标，问题多）**：
```
task_node → vlm_planner → VLM 算坐标 → 校验 → 失败 fallback
                              ↑
                        精度不足，50% 失败
```

**新方案（VLM + GOPT-EMS 融合）**：
```
task_node → vlm_planner 
              ├─ EMS 生成候选（100% 合法）→ candidates_per_box
              ├─ VLM 选 pick_id + 偏好（语义层，不碰坐标）
              └─ 融合选择器 → 从候选中选最优 → 100% 合法
```

### 4.5 优势

1. **100% 合法**：坐标来自 EMS 几何算法，保证不越界不重叠
2. **VLM 发挥优势**：只做语义决策（选 box、选区域、选策略），不做坐标计算
3. **无需校验 fallback**：候选本身合法，VLM 意图只是筛选排序
4. **可解释**：VLM 给理由，EMS 给坐标，各司其职
5. **可扩展**：未来加 3D 堆叠时，EMS 自然支持（GOPT 原生 3D）

---

## 五、移植实施计划

### 5.1 阶段一：移植 EMS 候选生成（核心）

**目标**：实现 `PalletEMS` 类，替代当前 `_single_step_fallback` 的
shelf-packing 算法，生成多候选而非单候选。

**文件**：
- 新增 `aubo_palletizing/pallet_ems.py`（移植 GOPT ems.py 为 2D 版）
- 改造 `vlm_planner_node.py` 的 `_generate_single_step_worker`：
  先调 EMS 生成 candidates_per_box，再调 VLM 决策

**关键改动**：
```python
# vlm_planner_node.py 新增
from aubo_palletizing.pallet_ems import PalletEMS

class VlmPlannerNode:
    def __init__(self):
        ...
        self._ems = PalletEMS(
            place_area_center=PLACE_AREA['center'],
            place_area_size=PLACE_AREA['size'],
            grid_res=0.01,
        )
    
    def _generate_single_step_worker(self, placed, remaining, place_area):
        # 1. EMS 生成每个 box 的候选
        candidates_per_box = {}
        for box in remaining:
            candidates_per_box[box['id']] = self._ems.generate_candidates(
                placed, (box['length'], box['width']))
        
        # 2. VLM 语义决策
        intent = self._vlm_client.plan_next_action_v2(
            placed, remaining, place_area, candidates_per_box)
        
        # 3. 融合选择
        action = select_action(intent, candidates_per_box, remaining)
        
        # 4. 发布
        ...
```

### 5.2 阶段二：VLM prompt 改造

**目标**：VLM 不再输出坐标，只输出语义意图。

**改动文件**：`vlm_client.py`
- 新增 `plan_next_action_v2` 方法（语义决策版）
- 新增 `_build_semantic_prompt`（含候选摘要，不含坐标要求）
- 保留 `plan_next_action` 旧版本作 fallback

### 5.3 阶段三：融合选择器与校验简化

**目标**：实现 `select_action` 融合逻辑，移除刚性校验。

**改动**：
- `vlm_planner_node.py` 新增 `select_action` 方法
- `_validate_single_step` 改为只校验 pick_id 合法性（坐标已由 EMS 保证）
- 失败处理：VLM 意图无法匹配候选时，回退到纯 EMS 最优候选

### 5.4 阶段四：验证与调优

**验证指标**：
- source=vlm+ems 比例应 > 95%（vs 当前 vlm 50%）
- 空间利用率对比（vs 当前 fallback）
- 码放稳定性（视觉检查 Gazebo）

**调优点**：
- EMS 候选数量（k_placement，建议 20-50）
- 紧凑度评分函数（影响候选排序）
- VLM prompt 中候选摘要的详细程度

---

## 六、关键技术问题与对策

### 6.1 连续坐标 vs GOPT 离散网格

**问题**：GOPT EMS 基于离散 heightmap，码垛是连续坐标。

**对策**：
- 网格化：1cm 分辨率，0.28×0.30 区域 → 28×30 网格
- EMS 输出网格坐标 → 转世界坐标（乘以 grid_res + 偏移）
- 已放 box 投影到网格占据图

### 6.2 2D 单层 vs 3D 堆叠

**问题**：GOPT 是 3D，码垛当前是 2D 单层。

**对策**：
- 2D 退化：heightmap 全 0，EMS 只在 z=0 平面
- 未来扩展 3D：恢复 heightmap，EMS 自然支持多层

### 6.3 候选数量爆炸

**问题**：每个 box 可能在多个 EMS 角点都有候选，6 个 box 可能生成 50+ 候选。

**对策**：
- 限制每个 box 最多 k_placement（如 10）个候选
- 按紧凑度 score 预排序，取 top-k
- prompt 中只摘要每个 box 的 top-3 候选

### 6.4 VLM 理解候选摘要

**问题**：VLM 需要理解"候选位置"概念。

**对策**：
- prompt 中用自然语言描述候选："box_1 可放在右侧紧凑位置 / 左下角 / 旋转放置"
- 不暴露精确坐标，只给语义描述
- VLM 选 pick_id + region + yaw_pref，不选具体候选

### 6.5 GOPT 依赖引入

**问题**：GOPT 依赖 torch、gymnasium、tianshou，码垛项目不想引入重依赖。

**对策**：
- 只移植 `ems.py` 的算法逻辑（纯 numpy）
- 不移植 model.py / tianshou / RL 部分
- ems.py 本身只依赖 numpy 和 itertools，无重依赖

---

## 七、预期收益与风险

### 7.1 预期收益

| 指标 | 当前方案 | 融合方案 | 提升 |
|---|---|---|---|
| VLM 决策成功率 | ~50% | >95% | ⭐⭐⭐⭐⭐ |
| 坐标合法性 | 50% | 100% | ⭐⭐⭐⭐⭐ |
| 空间利用率 | fallback 占主导 | VLM+EMS 协同 | ⭐⭐⭐ |
| 可解释性 | VLM 给坐标（碰巧合法） | VLM 给理由 + EMS 给坐标 | ⭐⭐⭐⭐ |
| 架构清晰度 | VLM 越界做几何 | 各司其职 | ⭐⭐⭐⭐ |

### 7.2 风险

| 风险 | 概率 | 影响 | 缓解 |
|---|---|---|---|
| EMS 算法移植 bug | 中 | 候选生成错误 | 单元测试 + 与现有 fallback 对比 |
| VLM 不理解候选摘要 | 低 | 选错 box | 保留 fallback：VLM 失败用纯 EMS |
| 性能下降 | 低 | 每步多算 EMS | EMS 是 O(n²) 小规模，<10ms |
| 网格化精度损失 | 低 | 候选位置偏 1cm | 1cm 分辨率足够，且最终用连续坐标 |

---

## 八、与 VLM_test.md 的关系

本文档是 [VLM_test.md 第十三节](file:///home/cyw/aubo_ros2_ws/src/plan/VLM_test.md)
"架构演进方向：VLM 粗规划 + 几何精落地"的**具体实现方案**：

- VLM_test.md 13.4 节提出方向（双层规划分工）
- 本文档给出具体技术选型（GOPT EMS 算法）
- 本文档设计接口（PalletEMS + plan_next_action_v2 + select_action）
- 本文档规划实施路径（四阶段）

**下一步**：按第五节阶段一启动实施，先移植 `pallet_ems.py`。
