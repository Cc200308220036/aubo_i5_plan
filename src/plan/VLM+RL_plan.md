# 方向2：VLM 场景理解与策略规划 — 详细实现计划

## 一、系统架构

```
┌─────────────────────────────────────────────────────────────────┐
│                        感知层（传统CV）                          │
│  相机RGB-D → 颜色分割/深度聚类 → 每个box的位置+可见度+遮挡关系     │
│  输出: SceneGraph = [{name, position, color, occluded_by, ...}] │
└──────────────────────────┬──────────────────────────────────────┘
                           │ SceneGraph (JSON)
                           ▼
┌─────────────────────────────────────────────────────────────────┐
│                     推理层（Qwen-VLM）                           │
│  SceneGraph + 相机图像 → VLM → 结构化码垛策略                     │
│  输出: PalletPlan = [{pick: box_A, place: (x,y,z), reason}]    │
└──────────────────────────┬──────────────────────────────────────┘
                           │ PalletPlan (JSON)
                           ▼
┌─────────────────────────────────────────────────────────────────┐
│                     执行层（MoveIt2 + RL）                       │
│  PalletPlan → palletizing_task_node → 状态机逐个执行              │
│  粗定位: MoveIt2 Cartesian/OMPL → 精放置: RL微调                 │
└─────────────────────────────────────────────────────────────────┘
```

**核心设计**：传统CV负责"在哪"（精确位置），VLM负责"怎么放"（策略推理），两者通过结构化JSON通信。

---

## 二、遮挡场景的处理

### 2.1 遮挡类型分析

```
场景A: 独立方块（无遮挡）        场景B: 部分遮挡
┌───┐ ┌───┐                     ┌───┐
│ A │ │ B │                     │ A ├───┐
└───┘ └───┘                     └───┤ B │
                                    └───┘

场景C: 严重遮挡                  场景D: 堆叠遮挡
  ┌───┐                         ┌───┐
  │ A ├─┐                       │ C │
  └─┬─┤B│                       ├───┤
    └─┴──┘                      │ B │
                                ├───┤
                                │ A │
                                └───┘
```

### 2.2 遮挡检测方案

**传统CV方式**（推荐，精确可靠）：

```python
# 深度图判断遮挡关系
def detect_occlusion(depth_image, box_masks):
    """
    depth_image: 深度图 (H, W)
    box_masks: {box_name: mask (H, W) bool}
    返回: {box_name: [被哪些box遮挡]}
    """
    occlusion_graph = {}
    for name_a, mask_a in box_masks.items():
        occluders = []
        depth_a = np.median(depth_image[mask_a])  # box_a 的深度
        for name_b, mask_b in box_masks.items():
            if name_a == name_b:
                continue
            # 检查 box_b 是否在 box_a 前方且区域重叠
            overlap = np.logical_and(mask_a, mask_b)
            if overlap.any():
                depth_b = np.median(depth_image[mask_b])
                if depth_b < depth_a - 0.01:  # box_b 更近（前方）
                    occluders.append(name_b)
        occlusion_graph[name_a] = occluders
    return occlusion_graph
```

**VLM辅助方式**（语义理解）：

```
Prompt: "观察这张图片，描述每个方块的遮挡关系，哪个方块挡住了哪个方块？"
Output: "红色方块挡住了蓝色方块的右半部分，绿色方块完全可见"
```

### 2.3 遮挡下的抓取策略

核心原则：**先取遮挡者，再取被遮挡者**（拓扑排序）

```
遮挡图: A遮挡B, B遮挡C
抓取顺序: A → B → C

遮挡图: A遮挡B, A遮挡C, B和C互不遮挡
抓取顺序: A → [B,C任意顺序]
```

算法：

```python
def compute_pick_order(occlusion_graph):
    """
    occlusion_graph: {box_name: [被哪些box遮挡]}
    返回: 抓取顺序列表
    """
    # 反转: 谁遮挡了谁
    occludes = {name: [] for name in occlusion_graph}
    for name, occluded_by in occlusion_graph.items():
        for blocker in occluded_by:
            occludes[blocker].append(name)

    # 拓扑排序: 先取遮挡者(无入度的节点)
    in_degree = {name: len(blockers) for name, blockers in occlusion_graph.items()}
    queue = [name for name, deg in in_degree.items() if deg == 0]
    order = []

    while queue:
        # 优先取遮挡最多的（减少后续遮挡）
        queue.sort(key=lambda n: -len(occludes[n]))
        current = queue.pop(0)
        order.append(current)
        for freed in occludes[current]:
            in_degree[freed] -= 1
            if in_degree[freed] == 0:
                queue.append(freed)

    return order
```

---

## 三、VLM 码垛策略推理

### 3.1 输入设计

VLM 需要两类输入：

**输入1：相机图像**（视觉理解场景）

**输入2：结构化场景描述**（精确数据）

```json
{
  "scene": {
    "boxes": [
      {"name": "box_0", "color": "red",   "position": [0.35, -0.20, 0.03], "size": 0.06, "occluded_by": [], "occludes": ["box_1"]},
      {"name": "box_1", "color": "blue",  "position": [0.38, -0.20, 0.03], "size": 0.06, "occluded_by": ["box_0"], "occludes": []},
      {"name": "box_2", "color": "green", "position": [0.45, -0.15, 0.03], "size": 0.06, "occluded_by": [], "occludes": []},
      {"name": "box_3", "color": "yellow","position": [0.50, -0.20, 0.03], "size": 0.06, "occluded_by": [], "occludes": []}
    ],
    "pallet_area": {
      "center": [0.40, 0.20],
      "size": [0.20, 0.20],
      "existing_boxes": []
    },
    "constraints": {
      "max_layers": 1,
      "box_size": 0.06,
      "gap_tolerance": 0.002
    }
  }
}
```

### 3.2 Prompt 设计

```
你是一个码垛策略规划器。根据场景信息，输出最优码垛方案。

规则：
1. 先抓取遮挡其他方块的方块（避免抓取时碰撞被遮挡的方块）
2. 码放时紧密排列，空间利用率最大化
3. 大方块放底层，小方块放上层（如有不同尺寸）
4. 重心稳定，避免倾倒
5. 输出严格的JSON格式

场景信息：
{scene_json}

请输出码垛策略，格式如下：
{
  "strategy_reasoning": "推理过程描述",
  "pick_order": ["box_name1", "box_name2", ...],
  "place_plan": [
    {"pick": "box_name", "place_position": [x, y, z], "reason": "原因"}
  ]
}
```

### 3.3 VLM 输出示例

```json
{
  "strategy_reasoning": "box_0遮挡了box_1，必须先取box_0。其余方块无遮挡关系，按距离码垛区从近到远排列。码放采用2x2紧密排列，空间利用率最高。",
  "pick_order": ["box_0", "box_2", "box_3", "box_1"],
  "place_plan": [
    {"pick": "box_0", "place_position": [0.35, 0.15, 0.03], "reason": "左下角，作为码垛起始点"},
    {"pick": "box_2", "place_position": [0.41, 0.15, 0.03], "reason": "紧靠box_0右侧"},
    {"pick": "box_3", "place_position": [0.35, 0.21, 0.03], "reason": "紧靠box_0上方"},
    {"pick": "box_1", "place_position": [0.41, 0.21, 0.03], "reason": "填充最后空位，紧靠box_2和box_3"}
  ]
}
```

---

## 四、策略到执行器的传输

### 4.1 通信架构

```
vision_node ──SceneGraph──→ vlm_planner_node ──PalletPlan──→ palletizing_task_node
  (传统CV)     (JSON话题)     (Qwen-VLM推理)   (JSON话题)     (MoveIt2执行)
```

### 4.2 新增 ROS2 话题/服务

| 话题/服务 | 类型 | 方向 | 说明 |
|-----------|------|------|------|
| `/palletizing/scene_graph` | `std_msgs/String` (JSON) | vision → vlm_planner | 场景图（位置+遮挡关系） |
| `/palletizing/pallet_plan` | `std_msgs/String` (JSON) | vlm_planner → task | VLM输出的码垛策略 |
| `/palletizing/request_plan` | `std_srvs/Trigger` | task → vlm_planner | 请求重新规划 |

### 4.3 palletizing_task_node 改造

当前 task_node 的执行流程是硬编码的：

```python
# 当前：固定顺序，固定位置
for block_name in BLOCK_NAMES:          # box_0, box_1, box_2, box_3
    pose = BLOCK_INITIAL_POSES[name]    # 写死的位置
    place = PLACE_POSITIONS[name]       # 写死的码放位置
    self._execute_one_block(name, pose, place)
```

改造后：

```python
# 改造后：VLM策略驱动
def _run_palletizing(self):
    # 1. 请求VLM规划
    plan = self._request_plan()  # 调用 /palletizing/request_plan 服务

    if plan is None:
        # fallback: 使用传统固定策略
        plan = self._default_plan()

    # 2. 按VLM策略执行
    for step in plan['place_plan']:
        block_name = step['pick']
        pick_pose = self._detected_poses.get(block_name)  # 传统CV提供精确位置
        place_pose = step['place_position']                # VLM提供码放位置

        if pick_pose is None:
            self._logger.warn(f'Skip {block_name}: no position detected')
            continue

        success = self._execute_one_block(block_name, pick_pose, place_pose)

        if not success:
            # 3. 执行失败 → 请求VLM重新规划剩余任务
            remaining = [s for s in plan['place_plan']
                        if s['pick'] not in self._completed_blocks]
            plan = self._request_replan(remaining)
```

### 4.4 vlm_planner_node 核心逻辑

```python
class VLMPlannerNode(Node):
    def __init__(self):
        super().__init__('vlm_planner')

        # 订阅场景图
        self._scene_sub = self.create_subscription(
            String, '/palletizing/scene_graph',
            self._scene_callback, 10)

        # 发布码垛策略
        self._plan_pub = self.create_publisher(
            String, '/palletizing/pallet_plan', 10)

        # 规划请求服务
        self._plan_srv = self.create_service(
            Trigger, '/palletizing/request_plan',
            self._plan_callback)

        # VLM 推理接口
        self._vlm_client = QwenVLMClient(
            model="Qwen2.5-VL-7B",
            api_base="http://localhost:8000"  # 本地部署
        )

        self._latest_scene = None
        self._latest_image = None

    def _plan_callback(self, request, response):
        """task_node 请求规划"""
        if self._latest_scene is None:
            response.success = False
            response.message = "No scene data available"
            return response

        # 调用 VLM
        plan = self._vlm_client.plan_palletizing(
            image=self._latest_image,
            scene_json=self._latest_scene)

        # 发布策略
        msg = String()
        msg.data = json.dumps(plan)
        self._plan_pub.publish(msg)

        response.success = True
        response.message = json.dumps(plan)
        return response
```

---

## 五、涉及的相关技术

| 技术 | 用途 | 具体选型 |
|------|------|---------|
| Qwen2.5-VL | 场景理解、策略推理 | 本地部署（vLLM/Ollama）或 API |
| 深度图遮挡检测 | 精确遮挡关系判断 | OpenCV + depth image |
| 拓扑排序 | 遮挡下的抓取顺序 | Kahn 算法 |
| JSON 结构化输出 | VLM→执行器通信 | VLM function calling / constrained decoding |
| vLLM / Ollama | VLM 本地推理服务 | GPU 推理加速 |
| ROS2 Service | 请求-响应式规划触发 | Trigger / 自定义 srv |
| Fallback 机制 | VLM 失败时回退传统策略 | 固定顺序 + 固定位置 |

---

## 六、实施步骤

| 步骤 | 内容 | 产出 |
|------|------|------|
| 3.1 | 部署 Qwen2.5-VL 本地推理服务 | `ollama run qwen2.5vl:7b` |
| 3.2 | 改造 vision_node，输出 SceneGraph（含遮挡关系） | `/palletizing/scene_graph` 话题 |
| 3.3 | 创建 vlm_planner_node，实现 VLM 调用 + 结构化输出 | `/palletizing/pallet_plan` 话题 |
| 3.4 | 改造 palletizing_task_node，支持动态策略执行 | 从 PalletPlan 读取顺序和位置 |
| 3.5 | 添加 Fallback 机制 | VLM 失败 → 传统策略 |
| 3.6 | 遮挡场景测试 | 验证拓扑排序抓取顺序 |

---

## 七、遮挡场景的完整处理流程

```
1. 相机拍摄 → 深度图 + RGB
         ↓
2. 传统CV: 颜色分割 → 每个box的mask和位置
         ↓
3. 深度图分析: box间遮挡关系 → SceneGraph
   SceneGraph = {
     box_0: position=(0.35,-0.20), occludes=[box_1], occluded_by=[]
     box_1: position=(0.38,-0.20), occludes=[], occluded_by=[box_0]
     box_2: position=(0.45,-0.15), occludes=[], occluded_by=[]
     box_3: position=(0.50,-0.20), occludes=[], occluded_by=[]
   }
         ↓
4. VLM推理: SceneGraph + 图像 → 码垛策略
   - 拓扑排序: box_0先取（它遮挡box_1）
   - 码放位置: 2x2紧密排列
         ↓
5. 执行: task_node 按策略逐个执行
   - pick位置: 来自传统CV（精确）
   - place位置: 来自VLM策略（高层规划）
   - 精放置: RL微调（紧密贴合）
         ↓
6. 验证: 放置后相机拍照 → VLM检测质量
   - "box_0和box_2间距约1mm，紧密贴合" → 成功
   - "box_1倾斜" → 触发重试
```

**关键分工**：
- **传统CV**：精确位置（mm级）— "在哪"
- **VLM**：策略推理 — "先取谁、放哪、为什么"
- **RL**：精密操作 — "怎么放得紧密"

---

## 八、RL 精密放置（紧靠码垛）

### 8.1 问题定义

当前 PLACE 阶段用固定坐标，box 之间有间隙。RL 目标：学习精确放置使 box 紧密贴合。

### 8.2 环境设计

**环境**：Gazebo + Gymnasium 接口

**状态空间**：

| 观测量 | 维度 | 说明 |
|--------|------|------|
| 吸盘末端位姿 | 6 | (x, y, z, roll, pitch, yaw) |
| 当前 box 位姿 | 6 | attached box 的位姿 |
| 已放置 box 位姿 | 6×N | 所有已放置 box 的位姿 |
| 力/力矩传感器 | 6 | 末端六维力（如有） |
| 目标放置位置 | 3 | (x, y, z) |

**动作空间**：

| 动作 | 范围 | 说明 |
|------|------|------|
| Δx | [-5mm, +5mm] | x 方向微调 |
| Δy | [-5mm, +5mm] | y 方向微调 |
| Δθ | [-5°, +5°] | 绕 z 轴旋转微调 |

**奖励函数**：

```python
def compute_reward(state, action, info):
    reward = 0.0

    # 1. 与目标位置距离（主要奖励）
    dist_to_target = np.linalg.norm(state.box_pos[:2] - state.target_pos[:2])
    reward += -10.0 * dist_to_target  # 距离越近越好

    # 2. 与相邻 box 间距（紧密贴合奖励）
    for placed_box in state.placed_boxes:
        gap = np.linalg.norm(state.box_pos[:2] - placed_box[:2]) - BOX_SIZE
        if 0 < gap < 0.005:  # 间距 < 5mm
            reward += 5.0     # 紧密贴合奖励
        elif gap < 0:         # 重叠/碰撞
            reward -= 20.0    # 碰撞惩罚

    # 3. 放置稳定性
    if info.get('box_tilted', False):
        reward -= 15.0

    # 4. 成功放置
    if dist_to_target < 0.002 and not info.get('box_tilted', False):
        reward += 50.0  # 大奖励

    return reward
```

### 8.3 训练流程

```
1. MoveIt2 粗定位到目标位置上方
2. 下降到接近放置高度
3. RL Agent 接管，微调 (Δx, Δy, Δθ)
4. 放置 box
5. 检查放置质量 → 计算奖励
6. 重复训练
```

### 8.4 算法选择

| 算法 | 适用性 | 说明 |
|------|--------|------|
| SAC | ★★★ | 连续动作空间首选，样本效率高 |
| PPO | ★★☆ | 稳定但样本效率低 |
| TD3 | ★★☆ | 适合高维连续控制 |

**推荐**：SAC（Soft Actor-Critic），适合低维连续动作空间，样本效率高。

### 8.5 验证标准

- box 间距 < 2mm
- 无碰撞、无翻倒
- 放置成功率 > 90%
- 单次微调步数 < 10 步
