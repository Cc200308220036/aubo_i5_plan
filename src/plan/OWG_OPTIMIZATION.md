# Aubo i5 码垛项目优化方案 — 借鉴 OWG 项目的设计思想

> **文档目的**：基于对 `aubo_i5_plan`（master 分支）项目的详细解读，结合 OWG（Open-World Grasping with Large VLM, CoRL 2024）项目的设计思想，提出可落地的优化方案，重点聚焦于 **VLM 使用思想**、**SAM 应用**、**视觉提示（Visual Prompting）**、**抓取排序** 等方面的移植与改进。
>
> **适用对象**：aubo_i5_plan 项目维护者
> **参考项目**：
> - OWG 仓库：https://github.com/gtziafas/OWG
> - aubo_i5_plan 仓库：https://github.com/Cc200308220036/aubo_i5_plan.git（master 分支）

---

## 目录

1. [项目解读：aubo_i5_plan master 分支](#一项目解读aubo_i5_plan-master-分支)
2. [项目解读：OWG 核心设计思想](#二项目解读owg-核心设计思想)
3. [两者对比分析](#三两者对比分析)
4. [可移植的核心思想](#四可移植的核心思想)
5. [优化方案一：SAM 替代 ArUco 实现真视觉感知](#五优化方案一sam-替代-aruco-实现真视觉感知)
6. [优化方案二：VLM 视觉提示（Set-of-Mark）替代纯文本 Prompt](#六优化方案二vlm-视觉提示set-of-mark替代纯文本-prompt)
7. [优化方案三：三阶段流水线（Grounding → Planning → Ranking）](#七优化方案三三阶段流水线grounding--planning--ranking)
8. [优化方案四：抓取候选排序机制](#八优化方案四抓取候选排序机制)
9. [优化方案五：GLM-4.6V 替代 Qwen2.5-VL 的统一 VLM 接入](#九优化方案五glm-46v-替代-qwen25-vl-的统一-vlm-接入)
10. [优化方案六：闭环重规划与失败恢复](#十优化方案六闭环重规划与失败恢复)
11. [实施路线图](#十一实施路线图)
12. [风险与对策](#十二风险与对策)
13. [预期收益评估](#十三预期收益评估)

---

## 一、项目解读：aubo_i5_plan master 分支

### 1.1 项目定位

基于 **ROS2 Humble + MoveIt2 + Gazebo 11** 仿真环境，使用 **Aubo i5 六轴机械臂 + 吸盘末端执行器**，完成 4 个 6cm 立方体物料块从 Pick 区域到 Place 区域的 **2×2 一层码垛任务**。

### 1.2 系统架构

```
┌─────────────────────────────────────────────────────────────┐
│                    Gazebo 11 仿真环境                        │
│   Aubo i5 + 吸盘 + 4个随机 box + overhead RGB-D 相机         │
│   IFRA LinkAttacher (fixed joint 物理绑定)                   │
└────────────────────────┬────────────────────────────────────┘
                         │
┌────────────────────────▼────────────────────────────────────┐
│                   ROS2 节点层                                │
│  ┌──────────────────┐  ┌──────────────────┐                 │
│  │ palletizing_task │  │ suction_controller│                 │
│  │ (11步状态机)      │  │ (IFRA attach)    │                 │
│  └────────┬─────────┘  └──────────────────┘                 │
│  ┌────────┴─────────┐  ┌──────────────────┐                 │
│  │ spawn_boxes_node │  │ vision_node      │                 │
│  │ (伪视觉)          │  │ (ArUco, 未启用)   │                 │
│  └──────────────────┘  └──────────────────┘                 │
│            │                                                │
│  ┌─────────▼──────────────────────────────────┐             │
│  │      MoveIt2 (OMPL + Cartesian + Scene)    │             │
│  └────────────────────────────────────────────┘             │
└─────────────────────────────────────────────────────────────┘
```

### 1.3 核心模块

| 模块 | 文件 | 职责 |
|------|------|------|
| 状态机主节点 | [palletizing_task_node.py](file:///workspace/aubo_i5_plan/src/aubo_palletizing/aubo_palletizing/palletizing_task_node.py) | 11 步码垛流程（GO_HOME → PRE_GRASP → GRASP → ATTACH → LIFT → PRE_PLACE → PLACE → DETACH → RETREAT） |
| 吸盘控制器 | [suction_controller_node.py](file:///workspace/aubo_i5_plan/src/aubo_palletizing/aubo_palletizing/suction_controller_node.py) | IFRA LinkAttacher 绑定/解绑 |
| 伪视觉 | [spawn_boxes_node.py](file:///workspace/aubo_i5_plan/src/aubo_palletizing/aubo_palletizing/spawn_boxes_node.py) | 随机生成 box 位置并发布为 PoseArray |
| ArUco 视觉 | [vision_node.py](file:///workspace/aubo_i5_plan/src/aubo_palletizing/aubo_palletizing/vision_node.py) | ArUco 检测（DICT_4X4_50），**当前未启用** |
| 位置常量 | [pallet_positions.py](file:///workspace/aubo_i5_plan/src/aubo_palletizing/aubo_palletizing/pallet_positions.py) | BOX_SIZE、各阶段 Z 高度、2×2 码放位置 |

### 1.4 关键设计决策

- **伪视觉方案**：spawn_boxes_node 直接将 spawn 位置发布到 `/palletizing/detected_blocks`，绕过真实视觉检测
- **固定码放策略**：4 个 box 按固定顺序、固定 2×2 位置码放（`PLACE_POSITIONS`）
- **ArUco 未启用**：Gazebo 中 ArUco 标记材质路径未正确配置，标记不可见
- **吸盘绑定**：IFRA LinkAttacher fixed joint，5mm 间隙设计避免物理拉扯
- **碰撞管理**：临时移除碰撞体策略，避免 MoveIt padding 误判
- **状态机优化**：RETREAT 后直接进入下一块 PRE_GRASP，跳过 GO_HOME

### 1.5 已有规划（用户自己的 plan 文档）

用户在 [VLM+RL_plan.md](file:///workspace/aubo_i5_plan/src/plan/VLM+RL_plan.md) 中已规划：
- 三层架构：感知层（传统 CV）→ 推理层（Qwen2.5-VL）→ 执行层（MoveIt2 + RL）
- 遮挡检测：深度图 + 拓扑排序（Kahn 算法）
- VLM 策略：SceneGraph JSON + Prompt → PalletPlan JSON
- RL 精放置：SAC 算法微调末端实现紧密贴合

---

## 二、项目解读：OWG 核心设计思想

### 2.1 项目定位

OWG（Open-World Grasping）是 CoRL 2024 论文的官方实现，基于 **大型视觉-语言模型（VLM）** 实现开放世界机器人抓取。核心解决两个问题：
1. LLM 推理受限于外部视觉 grounding 质量
2. LLM 缺乏低层空间理解，难以应对接触丰富抓取

### 2.2 三阶段流水线

```
用户语言指令（如 "I want to cut some paper"）
        │
        ▼
┌───────────────────────────────────────────────┐
│  阶段1: Grounder（开放指代分割）                │
│  - SAM 自动生成所有物体 mask                    │
│  - Set-of-Mark 视觉提示（mask + ID 标注）       │
│  - VLM 从语言指令定位目标物体                   │
└───────────────────┬───────────────────────────┘
                    ▼
┌───────────────────────────────────────────────┐
│  阶段2: Planner（Grounded 抓取规划）            │
│  - 判断目标是否被遮挡                           │
│  - 规划移除/抓取动作序列                        │
│  - 输出 action: pick / remove / fail           │
└───────────────────┬───────────────────────────┘
                    ▼
┌───────────────────────────────────────────────┐
│  阶段3: Grasp Ranker（抓取排序）                │
│  - GR-ConvNet 生成候选 4-DoF 抓取姿态           │
│  - 2D/3D 视觉提示排序候选抓取                   │
│  - 基于接触推理避免碰撞                         │
└───────────────────────────────────────────────┘
```

### 2.3 核心技术亮点

| 技术 | 实现位置 | 作用 |
|------|---------|------|
| **Set-of-Mark 视觉提示** | [owg/markers/visualizer.py](file:///workspace/OWG/owg/markers/visualizer.py) | 在图像上为每个 mask 标注 ID，让 VLM 通过视觉指代定位物体 |
| **SAM 自动分割** | [owg/markers/segmentor.py](file:///workspace/OWG/owg/markers/segmentor.py) | `SegmentAnythingMarkGenerator`，支持自动 mask 生成和 prompt 引导分割 |
| **Subplot 视觉提示** | [owg/utils/image.py](file:///workspace/OWG/owg/utils/image.py) `create_subplot_image` | 将原图 + 标注图 + 候选抓取图组合成 subplot 送入 VLM |
| **2D/3D 抓取排序** | [owg/visual_prompt.py](file:///workspace/OWG/owg/visual_prompt.py) `VisualPrompterGraspRanking` | 2D 用图像 subplot，3D 用 Open3D 点云渲染图 |
| **结构化 JSON 输出** | [owg/gpt_utils.py](file:///workspace/OWG/owg/gpt_utils.py) | VLM 返回结构化 JSON，便于下游解析 |
| **GR-ConvNet 抓取合成** | [third_party/grconvnet/](file:///workspace/OWG/third_party/grconvnet/) | RGB-D + mask → 候选抓取姿态 |
| **Prompt 模板系统** | [prompts/](file:///workspace/OWG/prompts/) | 分场景（ocid/pyb）的文本 prompt 模板 |

### 2.4 关键代码片段

**SAM 自动 mask 生成**（[segmentor.py](file:///workspace/OWG/owg/markers/segmentor.py)）：

```python
class SegmentAnythingMarkGenerator:
    def __init__(self, device='cpu', model_name="facebook/sam-vit-huge"):
        self.pipeline = pipeline(task="mask-generation", ...)

    def generate(self, image, mask=None):
        if mask is None:
            outputs = self.pipeline(image, points_per_batch=64)
            masks = np.array(outputs['masks'])
            return masks_to_marks(masks=masks)
```

**Set-of-Mark 视觉提示**（policy.py 中调用）：

```python
# 为每个物体 mask 标注 ID
obj_ids = np.unique(seg)[1:]
all_masks = np.stack([seg == objID for objID in obj_ids])
marker_data = {'masks': all_masks, 'labels': obj_ids}

# 构造视觉提示图像（原图 + mask 标注 + ID）
visual_prompt, _ = self.grounder.prepare_image_prompt(image, marker_data)

# VLM 通过视觉指代定位目标
dets, target_mask, target_ids = self.grounder.request(
    text_query=user_query, image=image, data=marker_data)
```

---

## 三、两者对比分析

### 3.1 维度对比

| 维度 | aubo_i5_plan | OWG |
|------|--------------|-----|
| **任务类型** | 码垛（pick & place 固定模式） | 开放世界抓取（任意物体、任意指令） |
| **仿真环境** | Gazebo 11（ROS2 生态） | PyBullet（轻量级） |
| **机器人** | Aubo i5 + 吸盘 | UR5 + Robotiq 2F-85/140 夹爪 |
| **视觉感知** | ArUco（未启用）/ 伪视觉 | SAM 自动分割 + RGB-D |
| **VLM 使用** | 规划中：Qwen2.5-VL 纯文本 Prompt | GPT-4o/GLM-4.6V 视觉提示（SoM） |
| **抓取策略** | 固定吸盘点位（顶部吸附） | GR-ConvNet 候选生成 + VLM 排序 |
| **规划方式** | 11 步硬编码状态机 | 三阶段 VLM 流水线 |
| **遮挡处理** | 规划中：深度图 + 拓扑排序 | VLM 视觉判断 + 动作序列规划 |
| **失败恢复** | 无（失败即停止） | action='fail' 显式返回 |
| **通信** | ROS2 topic/service | Python 函数调用 |

### 3.2 互补性分析

| aubo 的优势 | OWG 的优势 |
|------------|-----------|
| 完整 ROS2 工程化（launch、TF、MoveIt2） | 成熟的 VLM 视觉提示框架 |
| 真实工业机器人（Aubo i5） | 开放世界 grounding 能力 |
| 吸盘码垛场景明确 | SAM 分割 + 抓取排序 |
| 状态机执行可靠 | 结构化 JSON 输出 |
| 碰撞管理精细 | 闭环重规划思想 |

**结论**：两者高度互补。aubo 工程化基础扎实但视觉与智能层薄弱；OWG 智能层成熟但缺乏 ROS2 工程化。将 OWG 的视觉与 VLM 思想移植到 aubo，可显著提升后者的感知与决策能力。

---

## 四、可移植的核心思想

### 4.1 SAM 自动分割替代 ArUco

**OWG 做法**：SAM 自动生成场景中所有物体的 mask，无需预标记。

**aubo 现状**：依赖 ArUco 标记（未启用）或伪视觉（spawn 位置直传）。

**移植价值**：
- 摆脱对 ArUco 标记的依赖（Gazebo 中材质路径问题难解决）
- 支持任意形状物体的分割（未来扩展到非立方体物料）
- 为 VLM 视觉提示提供基础 mask 数据

### 4.2 Set-of-Mark 视觉提示

**OWG 做法**：在图像上为每个 mask 标注 ID，VLM 通过"选 ID"的方式定位物体，而非纯文本描述。

**aubo 现状**：VLM+RL_plan.md 中设计的 Prompt 是纯文本 + JSON SceneGraph，VLM 需要靠文本理解"box_0 在哪"。

**移植价值**：
- VLM 直接"看到"物体位置，减少文本描述歧义
- 视觉指代比文本描述更准确（尤其遮挡场景）
- 可复用 OWG 的 [visualizer.py](file:///workspace/OWG/owg/markers/visualizer.py) 标注逻辑

### 4.3 三阶段流水线架构

**OWG 做法**：Grounding（定位）→ Planning（规划）→ Ranking（排序）三阶段解耦。

**aubo 现状**：状态机直接执行，无显式的"定位-规划-排序"分层。

**移植价值**：
- 将"先取谁、放哪"的决策从硬编码提升为 VLM 推理
- 每阶段可独立调试与替换
- Ranking 阶段可为吸盘提供多个候选吸附点

### 4.4 结构化 JSON 通信

**OWG 做法**：VLM 返回结构化 JSON（如 `{'action': 'pick', 'input': obj_id, 'target_id': ...}`）。

**aubo 现状**：VLM+RL_plan.md 已设计 JSON 通信（PalletPlan），但未实现。

**移植价值**：
- 复用 OWG 的 JSON 解析与校验逻辑
- 通过 ROS2 topic 传递 JSON 字符串，与现有架构兼容

### 4.5 闭环重规划

**OWG 做法**：抓取失败时返回 `action='fail'`，触发重新规划。

**aubo 现状**：失败即停止，无重试机制。

**移植价值**：
- 单个 box 抓取失败后，请求 VLM 重新规划剩余任务
- 提升系统鲁棒性

---

## 五、优化方案一：SAM 替代 ArUco 实现真视觉感知

### 5.1 目标

用 SAM（Segment Anything Model）替代当前未启用的 ArUco 检测，实现真实视觉感知，摆脱对预标记的依赖。

### 5.2 架构设计

```
/camera/rgb/image_raw ──┐
                        ▼
              ┌─────────────────────┐
              │  sam_segmenter_node │  (新增)
              │  - SAM 自动分割      │
              │  - mask → box 位置   │
              │  - 深度图融合 3D     │
              └──────────┬──────────┘
                         │ /palletizing/detected_blocks (PoseArray)
                         ▼
              ┌─────────────────────┐
              │ palletizing_task    │
              └─────────────────────┘
```

### 5.3 实现要点

**新增节点**：`sam_segmenter_node.py`

```python
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PoseArray, Pose
from cv_bridge import CvBridge
import numpy as np
from transformers import pipeline, SamModel, SamProcessor

class SamSegmenterNode(Node):
    def __init__(self):
        super().__init__('sam_segmenter')
        self.bridge = CvBridge()
        
        # 加载 SAM（参考 OWG segmentor.py）
        model_name = "facebook/sam-vit-huge"  # 或更轻量的 sam-vit-base
        self.model = SamModel.from_pretrained(model_name).to('cuda')
        self.processor = SamProcessor.from_pretrained(model_name)
        self.sam_pipeline = pipeline(
            task="mask-generation",
            model=self.model,
            image_processor=SamImageProcessor.from_pretrained(model_name),
            device='cuda')
        
        # 订阅相机
        self.rgb_sub = self.create_subscription(
            Image, '/camera/rgb/image_raw', self.rgb_callback, 10)
        self.depth_sub = self.create_subscription(
            Image, '/camera/depth/image_raw', self.depth_callback, 10)
        
        # 发布检测结果
        self.detection_pub = self.create_publisher(
            PoseArray, '/palletizing/detected_blocks', 10)
        
        self.latest_depth = None
        self.camera_info = None  # 需订阅 camera_info 获取内参

    def rgb_callback(self, msg):
        rgb = self.bridge.imgmsg_to_cv2(msg, 'rgb8')
        
        # SAM 自动分割（参考 OWG segmentor.py generate 方法）
        outputs = self.sam_pipeline(rgb, points_per_batch=64)
        masks = np.array(outputs['masks'])
        
        # 筛选 box 大小的 mask（6cm 立方体）
        box_masks = self._filter_box_masks(masks, expected_size=0.06)
        
        # 融合深度图计算 3D 位置
        poses = self._masks_to_poses(box_masks, self.latest_depth)
        
        # 发布 PoseArray（兼容现有接口）
        pose_array = PoseArray()
        pose_array.header.frame_id = ','.join([f'box_{i}' for i in range(len(poses))])
        pose_array.poses = poses
        self.detection_pub.publish(pose_array)

    def _filter_box_masks(self, masks, expected_size):
        """筛选面积接近 6cm×6cm 的 mask"""
        # 基于像素面积阈值过滤
        ...

    def _masks_to_poses(self, masks, depth):
        """mask + 深度图 → 3D 位置"""
        # 参考 OWG pointcloud.py 的深度图转点云逻辑
        ...
```

### 5.4 与现有架构的兼容性

- **接口兼容**：仍发布 `/palletizing/detected_blocks` (PoseArray)，palletizing_task_node 无需改动
- **可切换**：通过 launch 参数选择 `use_sam:=true` 或 `use_pseudo:=true`
- **Fallback**：SAM 失败时回退到 spawn_boxes_node 伪视觉

### 5.5 性能考量

| 指标 | ArUco | SAM (ViT-H) | SAM (ViT-B) |
|------|-------|-------------|-------------|
| 依赖标记 | 需要 | 不需要 | 不需要 |
| GPU 需求 | 无 | 高（~16GB） | 低（~2GB） |
| 推理速度 | 快（<10ms） | 慢（~2s/帧） | 中（~0.5s/帧） |
| 通用性 | 仅标记物体 | 任意物体 | 任意物体 |

**建议**：仿真阶段用 `sam-vit-base` 平衡速度与精度；真机部署考虑 `sam-vit-huge` 或 MobileSAM。

---

## 六、优化方案二：VLM 视觉提示（Set-of-Mark）替代纯文本 Prompt

### 6.1 目标

将 OWG 的 Set-of-Mark 视觉提示思想移植到 aubo 的 VLM 规划中，替代 VLM+RL_plan.md 中设计的纯文本 Prompt。

### 6.2 对比

**当前设计（纯文本）**：

```
Prompt: "场景中有 box_0(红,0.35,-0.20), box_1(蓝,0.38,-0.20)..."
VLM 需要靠文本理解物体位置关系
```

**优化后（Set-of-Mark）**：

```
1. SAM 生成所有 box 的 mask
2. 在原图上为每个 mask 标注 ID（参考 OWG visualizer.py）
3. 将标注图 + 文本指令一起送 VLM
4. VLM 通过"选 ID"的方式输出策略
```

### 6.3 实现要点

**新增模块**：`owg_palletizing/visual_prompt.py`（移植自 OWG）

```python
import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

class PalletizingVisualPrompter:
    """构造码垛场景的视觉提示图像"""
    
    def __init__(self):
        self.font = ImageFont.truetype("arial.ttf", 20)
    
    def create_marked_image(self, rgb_image, masks, labels):
        """
        为每个 mask 标注 ID（参考 OWG MarkVisualizer）
        
        Args:
            rgb_image: (H, W, 3) RGB
            masks: list of (H, W) bool arrays
            labels: list of int/str IDs
        
        Returns:
            marked_image: (H, W, 3) 带 ID 标注的图像
        """
        marked = rgb_image.copy()
        pil_img = Image.fromarray(marked)
        draw = ImageDraw.Draw(pil_img)
        
        for mask, label in zip(masks, labels):
            # 绘制 mask 轮廓
            contours, _ = cv2.findContours(
                mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            cv2.drawContours(marked, contours, -1, (0, 255, 0), 2)
            
            # 在 mask 中心标注 ID
            M = cv2.moments(mask.astype(np.uint8))
            if M["m00"] != 0:
                cx = int(M["m10"] / M["m00"])
                cy = int(M["m01"] / M["m00"])
                draw.text((cx, cy), str(label), fill=(255, 0, 0), font=self.font)
        
        return np.array(pil_img)
    
    def create_subplot(self, rgb_image, marked_image, depth_colormap=None):
        """
        组合 subplot（参考 OWG create_subplot_image）
        左：原图，中：标注图，右：深度图（可选）
        """
        if depth_colormap is not None:
            subplot = np.hstack([rgb_image, marked_image, depth_colormap])
        else:
            subplot = np.hstack([rgb_image, marked_image])
        return subplot
```

**VLM Prompt 设计**（参考 OWG prompts/pyb/grasp_planning.txt）：

```
你是一个码垛策略规划器。观察这张标注图，图中每个绿色轮廓的方块都标注了红色 ID。

任务：将所有方块码放到 Place 区域（2×2 紧密排列）。

规则：
1. 先抓取遮挡其他方块的方块（通过观察图中遮挡关系判断）
2. 码放时紧密排列，空间利用率最大化
3. 输出严格的 JSON 格式

请输出码垛策略：
{
  "strategy_reasoning": "推理过程",
  "pick_order": [ID1, ID2, ...],
  "place_plan": [
    {"pick_id": ID, "place_position": [x, y, z], "reason": "..."}
  ]
}
```

### 6.4 优势

| 维度 | 纯文本 Prompt | Set-of-Mark |
|------|--------------|-------------|
| 位置理解 | 依赖坐标数值 | 视觉直观 |
| 遮挡判断 | 需文本描述 | VLM 直接看图 |
| 通用性 | 需预定义字段 | 任意场景 |
| Token 消耗 | 高（长 JSON） | 低（图像 + 短文本） |
| 准确性 | 受文本描述质量限制 | VLM 原生视觉能力 |

---

## 七、优化方案三：三阶段流水线（Grounding → Planning → Ranking）

### 7.1 目标

将 OWG 的三阶段流水线思想移植到 aubo，替代当前硬编码的执行流程。

### 7.2 改造后的架构

```
┌─────────────────────────────────────────────────────────────┐
│  阶段1: Grounder（定位）                                     │
│  - SAM 分割所有 box                                          │
│  - Set-of-Mark 视觉提示                                      │
│  - VLM 确认每个 box 的身份（颜色、位置、遮挡关系）            │
│  输出: SceneGraph [{id, mask, position, occluded_by}]       │
└────────────────────────┬────────────────────────────────────┘
                         ▼
┌─────────────────────────────────────────────────────────────┐
│  阶段2: Planner（规划）                                      │
│  - VLM 基于 SceneGraph + 标注图推理码垛策略                  │
│  - 拓扑排序确定抓取顺序                                      │
│  - 输出 PalletPlan [{pick_id, place_position, reason}]      │
└────────────────────────┬────────────────────────────────────┘
                         ▼
┌─────────────────────────────────────────────────────────────┐
│  阶段3: Ranker（吸附点排序）                                  │
│  - 为每个 box 生成多个候选吸附点（顶部 + 偏移）              │
│  - VLM 基于接触推理排序候选点                                │
│  - 输出最优吸附点位姿                                        │
└────────────────────────┬────────────────────────────────────┘
                         ▼
              palletizing_task_node 执行
```

### 7.3 新增 ROS2 节点

**`vlm_planner_node.py`**（整合 Grounder + Planner）：

```python
class VLMPlannerNode(Node):
    def __init__(self):
        super().__init__('vlm_planner')
        
        # 订阅 SAM 分割结果
        self.segment_sub = self.create_subscription(
            String, '/palletizing/scene_graph', self.scene_callback, 10)
        
        # 发布码垛策略
        self.plan_pub = self.create_publisher(
            String, '/palletizing/pallet_plan', 10)
        
        # 规划请求服务
        self.plan_srv = self.create_service(
            Trigger, '/palletizing/request_plan', self.plan_callback)
        
        # VLM 客户端（参考 OWG gpt_utils.py）
        self.vlm_client = VLMClient(
            model="glm-4.6v",  # 或 Qwen2.5-VL
            api_base="https://open.bigmodel.cn/api/paas/v4/chat/completions")
        
        # 视觉提示构造器（参考 OWG visual_prompt.py）
        self.prompter = PalletizingVisualPrompter()
    
    def plan_callback(self, request, response):
        # 1. 构造视觉提示（Set-of-Mark）
        marked_image = self.prompter.create_marked_image(
            self.latest_rgb, self.latest_masks, self.latest_ids)
        
        # 2. 调用 VLM（参考 OWG request_gpt）
        plan = self.vlm_client.request(
            image=marked_image,
            prompt=self._load_prompt('palletizing_planning.txt'),
            scene_json=self.latest_scene)
        
        # 3. 发布策略
        msg = String()
        msg.data = json.dumps(plan)
        self.plan_pub.publish(msg)
        
        response.success = True
        response.message = json.dumps(plan)
        return response
```

### 7.4 palletizing_task_node 改造

```python
# 改造前：硬编码顺序
for block_name in BLOCK_NAMES:
    pose = BLOCK_INITIAL_POSES[name]
    place = PLACE_POSITIONS[name]
    self._execute_one_block(name, pose, place)

# 改造后：VLM 策略驱动
def _run_palletizing(self):
    # 1. 请求 VLM 规划
    plan = self._request_plan()  # 调用 /palletizing/request_plan
    
    if plan is None:
        plan = self._default_plan()  # Fallback
    
    # 2. 按 VLM 策略执行
    for step in plan['place_plan']:
        block_id = step['pick_id']
        pick_pose = self._detected_poses.get(block_id)
        place_pose = step['place_position']
        
        success = self._execute_one_block(block_id, pick_pose, place_pose)
        
        if not success:
            # 3. 失败 → 请求重规划剩余任务
            remaining = [s for s in plan['place_plan']
                        if s['pick_id'] not in self._completed_blocks]
            plan = self._request_replan(remaining)
```

---

## 八、优化方案四：抓取候选排序机制

### 8.1 目标

借鉴 OWG 的 Grasp Ranking 思想，为吸盘码垛引入候选吸附点排序，提升抓取成功率。

### 8.2 背景分析

**OWG 做法**：GR-ConvNet 生成多个候选抓取姿态，VLM 基于接触推理排序。

**aubo 现状**：吸盘固定从 box 顶部中心吸附（`GRASP_Z = 0.065`），无候选点选择。

**问题**：
- box 倾斜时顶部中心可能不是最佳吸附点
- 遮挡场景下顶部可能被部分遮挡
- 相邻 box 间距小时，吸盘下降可能碰撞邻 box

### 8.3 实现方案

**候选吸附点生成**：

```python
def generate_candidate_grasp_points(box_mask, box_position):
    """
    为单个 box 生成多个候选吸附点
    
    Returns:
        list of (x, y, z, score) 候选点
    """
    candidates = []
    
    # 1. 顶部中心（默认）
    candidates.append({
        'position': [box_position[0], box_position[1], GRASP_Z],
        'type': 'top_center',
        'offset': [0, 0]
    })
    
    # 2. 顶部四象限偏移（应对倾斜/遮挡）
    for dx, dy in [(-0.01, -0.01), (0.01, -0.01), (-0.01, 0.01), (0.01, 0.01)]:
        candidates.append({
            'position': [box_position[0]+dx, box_position[1]+dy, GRASP_Z],
            'type': 'top_offset',
            'offset': [dx, dy]
        })
    
    # 3. 基于 mask 几何中心（SAM 提供）
    M = cv2.moments(box_mask.astype(np.uint8))
    if M["m00"] != 0:
        cx = int(M["m10"] / M["m00"])
        cy = int(M["m01"] / M["m00"])
        # 转换为世界坐标
        world_xy = pixel_to_world(cx, cy, depth)
        candidates.append({
            'position': [world_xy[0], world_xy[1], GRASP_Z],
            'type': 'mask_centroid',
            'offset': [0, 0]
        })
    
    return candidates
```

**VLM 排序**（参考 OWG grasp_ranking.txt）：

```
观察这张标注图，吸盘需要从顶部吸附 ID=2 的方块。
图中标注了 6 个候选吸附点（编号 A-F）。

请根据以下因素排序候选点：
1. 与相邻方块的距离（避免碰撞）
2. 吸附面是否平整（避免倾斜）
3. 是否被遮挡

输出排序结果：
{
  "ranking": ["A", "C", "B", "D", "E", "F"],
  "reasoning": "A 点位于顶部中心，无遮挡，距离邻 box 最远..."
}
```

### 8.4 适用场景

- box 倾斜或部分遮挡时
- 相邻 box 间距小于吸盘直径时
- 多层码垛时（下层 box 表面不平）

---

## 九、优化方案五：GLM-4.6V 替代 Qwen2.5-VL 的统一 VLM 接入

### 9.1 目标

复用 OWG 项目中已完成的 GLM-4.6V 迁移工作，统一 aubo 项目的 VLM 接入方式。

### 9.2 背景

- OWG 项目已将 GPT-4o 替换为 GLM-4.6V（修改了 [gpt_utils.py](file:///workspace/OWG/owg/gpt_utils.py)、[visual_prompt.py](file:///workspace/OWG/owg/visual_prompt.py)、config yaml）
- aubo 的 VLM+RL_plan.md 规划使用 Qwen2.5-VL（需本地部署 vLLM/Ollama）
- GLM-4.6V 是智谱 API，无需本地 GPU，部署更简单

### 9.3 统一 VLM 客户端

**新增模块**：`aubo_palletizing/vlm_client.py`（移植自 OWG gpt_utils.py）

```python
import os
import json
import requests
import base64
from PIL import Image
from io import BytesIO

class VLMClient:
    """统一的 VLM 客户端，支持 GLM-4.6V / Qwen2.5-VL / GPT-4o"""
    
    def __init__(self, model="glm-4.6v", api_base=None, api_key=None):
        self.model = model
        
        if model.startswith("glm"):
            self.api_base = api_base or "https://open.bigmodel.cn/api/paas/v4/chat/completions"
            self.api_key = api_key or os.environ.get('ZHIPU_API_KEY')
        elif model.startswith("qwen"):
            self.api_base = api_base or "http://localhost:8000/v1/chat/completions"
            self.api_key = api_key or "EMPTY"
        else:  # GPT-4o
            self.api_base = api_base or "https://api.openai.com/v1/chat/completions"
            self.api_key = api_key or os.environ.get('OPENAI_API_KEY')
    
    def request(self, image, prompt, scene_json=None):
        """
        调用 VLM（参考 OWG request_gpt）
        
        Args:
            image: PIL Image 或 numpy array
            prompt: 文本提示
            scene_json: 可选的结构化场景数据
        
        Returns:
            dict: VLM 返回的 JSON
        """
        # 编码图像为 base64
        if isinstance(image, np.ndarray):
            image = Image.fromarray(image)
        buffered = BytesIO()
        image.save(buffered, format="PNG")
        img_b64 = base64.b64encode(buffered.getvalue()).decode()
        
        # 构造 payload（参考 OWG compose_payload）
        full_prompt = prompt
        if scene_json:
            full_prompt += f"\n\n场景数据：\n{json.dumps(scene_json, ensure_ascii=False)}"
        
        payload = {
            "model": self.model,
            "messages": [
                {"role": "user", "content": [
                    {"type": "image_url", "image_url": {"url": f"data:image/png;base64,{img_b64}"}},
                    {"type": "text", "text": full_prompt}
                ]}
            ],
            "temperature": 0.1,
            "max_tokens": 2000
        }
        
        headers = {
            "Authorization": f"Bearer {self.api_key}",
            "Content-Type": "application/json"
        }
        
        response = requests.post(self.api_base, json=payload, headers=headers)
        result = response.json()
        
        # 解析 JSON 输出
        content = result['choices'][0]['message']['content']
        return self._parse_json_response(content)
    
    def _parse_json_response(self, content):
        """解析 VLM 返回的 JSON（参考 OWG 解析逻辑）"""
        try:
            # 提取 JSON 块
            if '```json' in content:
                json_str = content.split('```json')[1].split('```')[0]
            elif '```' in content:
                json_str = content.split('```')[1].split('```')[0]
            else:
                json_str = content
            return json.loads(json_str.strip())
        except Exception as e:
            return {'error': str(e), 'raw': content}
```

### 9.4 配置文件

**新增**：`config/vlm_params.yaml`

```yaml
vlm:
  model: "glm-4.6v"  # 可选: glm-4.6v / qwen2.5-vl-7b / gpt-4o
  api_base: ""  # 留空使用默认
  api_key_env: "ZHIPU_API_KEY"  # 环境变量名
  temperature: 0.1
  max_tokens: 2000
  timeout: 30

vision:
  use_sam: true
  sam_model: "facebook/sam-vit-base"  # 仿真用 base，真机用 huge
  device: "cuda"
  detection_rate: 1.0  # Hz
```

### 9.5 优势

| 维度 | Qwen2.5-VL（本地） | GLM-4.6V（API） |
|------|-------------------|----------------|
| 部署难度 | 高（需 GPU + vLLM） | 低（API 调用） |
| 推理速度 | 取决于硬件 | 快（云端） |
| 成本 | 硬件一次性投入 | 按 token 计费 |
| 模型质量 | 7B/72B 可选 | 与 GPT-4o 相当 |
| 隐私性 | 数据不出本地 | 数据上云 |

**建议**：开发阶段用 GLM-4.6V（快速验证），生产部署考虑 Qwen2.5-VL（数据隐私）。

---

## 十、优化方案六：闭环重规划与失败恢复

### 10.1 目标

借鉴 OWG 的 `action='fail'` 机制，为 aubo 引入闭环重规划能力。

### 10.2 失败场景分析

| 失败场景 | 当前行为 | 优化后行为 |
|---------|---------|-----------|
| GRASP 到位失败 | 停止 | 重试 1 次，仍失败则跳过 |
| ATTACH 失败 | 停止 | 重新对齐，重试 |
| PLACE 碰撞 | 停止 | 请求 VLM 重新规划位置 |
| box 倾斜 | 无检测 | VLM 视觉检测，触发重放 |
| SAM 分割失败 | N/A | 回退伪视觉 |

### 10.3 实现要点

**palletizing_task_node 改造**：

```python
def _execute_one_block(self, block_id, pick_pose, place_pose):
    """执行单个 box 的码垛，支持失败恢复"""
    max_retries = 2
    
    for attempt in range(max_retries):
        try:
            # 正常执行 11 步状态机
            self._pre_grasp(pick_pose)
            self._grasp(pick_pose)
            self._attach()
            self._lift()
            self._pre_place(place_pose)
            self._place(place_pose)
            self._detach()
            self._retreat()
            
            # 验证放置质量（新增）
            if self._verify_placement(block_id):
                self._completed_blocks.add(block_id)
                return True
            else:
                raise RuntimeError("Placement verification failed")
                
        except Exception as e:
            self.get_logger().warn(f'Attempt {attempt+1} failed: {e}')
            if attempt < max_retries - 1:
                self._safe_retreat()
                continue
    
    # 所有重试失败，请求 VLM 重规划
    self.get_logger().error(f'Block {block_id} failed, requesting replan')
    return False

def _verify_placement(self, block_id):
    """验证放置质量（参考 OWG 闭环思想）"""
    # 1. 拍照
    rgb = self._capture_image()
    
    # 2. VLM 检测放置质量
    result = self.vlm_client.request(
        image=rgb,
        prompt="观察这张图，ID={block_id} 的方块是否放置正确？是否倾斜？是否与邻 box 碰撞？输出 JSON: {\"success\": bool, \"issue\": \"...\"}")
    
    return result.get('success', False)
```

**重规划服务**：

```python
def _request_replan(self, remaining_steps):
    """请求 VLM 重新规划剩余任务"""
    # 拍摄当前场景
    rgb = self._capture_image()
    masks = self._segment(rgb)
    marked = self.prompter.create_marked_image(rgb, masks, ...)
    
    # 构造重规划 prompt
    prompt = f"""
    之前的码垛计划部分失败。已完成: {self._completed_blocks}
    剩余需要码放的方块: {[s['pick_id'] for s in remaining_steps]}
    请重新规划剩余方块的码放位置。
    """
    
    new_plan = self.vlm_client.request(image=marked, prompt=prompt)
    return new_plan
```

---

## 十一、实施路线图

### 11.1 分阶段实施

```
阶段1: 视觉感知层（1-2周）
├── 部署 SAM 分割节点
├── 实现 mask → box 位置转换
├── 集成深度图 3D 定位
└── 测试: 替代伪视觉，发布 PoseArray

阶段2: VLM 接入层（1周）
├── 移植 OWG gpt_utils.py → vlm_client.py
├── 配置 GLM-4.6V API
├── 实现 Set-of-Mark 视觉提示构造器
└── 测试: VLM 能正确识别图中 box

阶段3: 策略规划层（1-2周）
├── 实现 vlm_planner_node
├── 设计码垛策略 Prompt（参考 OWG prompts/）
├── 改造 palletizing_task_node 支持动态策略
├── 实现 Fallback 机制
└── 测试: VLM 输出合理码垛策略

阶段4: 遮挡处理（1周）
├── 实现深度图遮挡检测
├── 集成拓扑排序（Kahn 算法）
├── VLM 验证遮挡关系
└── 测试: 遮挡场景下抓取顺序正确

阶段5: 闭环恢复（1周）
├── 实现放置质量验证
├── 实现失败重试与重规划
├── 集成 action='fail' 机制
└── 测试: 故障注入，验证恢复能力

阶段6: 抓取排序（可选，1周）
├── 实现候选吸附点生成
├── VLM 排序候选点
└── 测试: 倾斜/遮挡场景下吸附成功率提升
```

### 11.2 文件改动清单

| 操作 | 文件 | 说明 |
|------|------|------|
| 新增 | `aubo_palletizing/sam_segmenter_node.py` | SAM 分割节点 |
| 新增 | `aubo_palletizing/vlm_planner_node.py` | VLM 规划节点 |
| 新增 | `aubo_palletizing/vlm_client.py` | 统一 VLM 客户端 |
| 新增 | `aubo_palletizing/visual_prompt.py` | 视觉提示构造器 |
| 新增 | `aubo_palletizing/prompts/palletizing_planning.txt` | 码垛规划 Prompt |
| 新增 | `aubo_palletizing/prompts/palletizing_ranking.txt` | 吸附点排序 Prompt |
| 新增 | `config/vlm_params.yaml` | VLM 配置 |
| 修改 | `aubo_palletizing/palletizing_task_node.py` | 支持动态策略 + 闭环恢复 |
| 修改 | `launch/vision_palletizing.launch.py` | 增加 SAM、VLM 节点 |
| 修改 | `setup.py` | 注册新节点入口 |

---

## 十二、风险与对策

### 12.1 技术风险

| 风险 | 影响 | 对策 |
|------|------|------|
| SAM 在 Gazebo 仿真图像上分割效果差 | box 边界不准 | 1) 调整 Gazebo 光照；2) 用 sam-vit-huge；3) 后处理 refine mask |
| GLM-4.6V API 延迟高（2-5s） | 码垛节拍慢 | 1) 缓存策略；2) 异步规划；3) 本地部署 Qwen2.5-VL |
| VLM 输出 JSON 格式不稳定 | 解析失败 | 1) 用 function calling；2) JSON schema 校验；3) Fallback 固定策略 |
| SAM GPU 显存不足 | 节点崩溃 | 1) 用 sam-vit-base；2) 降低推理频率；3) CPU 模式（慢但可用） |
| MoveIt2 与 VLM 规划位置冲突 | 执行失败 | 1) VLM 输出位置校验；2) 碰撞检测；3) 自动调整 |

### 12.2 工程风险

| 风险 | 影响 | 对策 |
|------|------|------|
| ROS2 与 Python ML 依赖冲突 | 环境搭建难 | 1) 用 conda 隔离；2) SAM/VLM 独立容器；3) ROS2 topic 解耦 |
| 仿真与真机差异 | 迁移困难 | 1) 仿真参数可配置；2) 真机标定流程；3) 分阶段验证 |
| 代码复杂度上升 | 维护困难 | 1) 模块化设计；2) 清晰接口；3) 单元测试 |

---

## 十三、预期收益评估

### 13.1 功能提升

| 功能 | 当前 | 优化后 |
|------|------|--------|
| 视觉感知 | 伪视觉（spawn 位置） | 真视觉（SAM 分割） |
| 码垛策略 | 固定顺序 + 固定位置 | VLM 动态规划 |
| 遮挡处理 | 无 | 深度图 + 拓扑排序 |
| 失败恢复 | 无 | 闭环重规划 |
| 物体通用性 | 仅 ArUco 标记 box | 任意物体（SAM） |
| 多层码垛 | 单层 | 可扩展（VLM 规划层数） |

### 13.2 性能指标预期

| 指标 | 当前 | 优化后目标 |
|------|------|-----------|
| 视觉检测成功率 | N/A（伪视觉） | >95%（SAM） |
| 码垛策略合理性 | 固定 | VLM 推理，适应性强 |
| 遮挡场景成功率 | 0%（无处理） | >80% |
| 失败恢复率 | 0%（停止） | >70% |
| 单次码垛耗时 | ~30s | ~35-40s（含 VLM 延迟） |
| 系统鲁棒性 | 低 | 高（Fallback + 重规划） |

### 13.3 学术与工程价值

- **工程价值**：从"脚本式码垛"升级为"VLM 驱动的智能码垛"，接近工业应用水平
- **学术价值**：验证 OWG 思想在码垛场景的适用性，可发表论文/技术博客
- **复用价值**：VLM 客户端、视觉提示构造器可复用到其他机器人项目

---

## 附录 A：OWG 可复用代码清单

| OWG 文件 | 复用内容 | 移植目标 |
|---------|---------|---------|
| [owg/gpt_utils.py](file:///workspace/OWG/owg/gpt_utils.py) | `request_gpt`、`compose_payload` | `vlm_client.py` |
| [owg/markers/segmentor.py](file:///workspace/OWG/owg/markers/segmentor.py) | `SegmentAnythingMarkGenerator` | `sam_segmenter_node.py` |
| [owg/markers/visualizer.py](file:///workspace/OWG/owg/markers/visualizer.py) | `MarkVisualizer` 标注逻辑 | `visual_prompt.py` |
| [owg/utils/image.py](file:///workspace/OWG/owg/utils/image.py) | `create_subplot_image`、`compute_mask_bounding_box` | `visual_prompt.py` |
| [owg/utils/pointcloud.py](file:///workspace/OWG/owg/utils/pointcloud.py) | 深度图转点云 | `sam_segmenter_node.py` |
| [owg/visual_prompt.py](file:///workspace/OWG/owg/visual_prompt.py) | `VisualPrompter` 基类结构 | `vlm_planner_node.py` |
| [prompts/pyb/grasp_planning.txt](file:///workspace/OWG/prompts/pyb/grasp_planning.txt) | Prompt 模板结构 | `prompts/palletizing_planning.txt` |

## 附录 B：参考资源

- OWG 论文：https://arxiv.org/abs/2406.18722v2
- OWG 项目主页：https://gtziafas.github.io/OWG_project/
- SAM 官方：https://github.com/facebookresearch/segment-anything
- GLM-4.6V API：https://open.bigmodel.cn/
- ROS2 Humble 文档：https://docs.ros.org/en/humble/
- MoveIt2 文档：https://moveit.picknik.ai/main/

---

**文档版本**：v1.0
**编写日期**：2026-06-18
**适用分支**：aubo_i5_plan master
