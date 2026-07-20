# Aubo 码垛任务优化方案 — 多 SKU + VLM 码放位置优化

> **文档目的**：在当前纯视觉码垛（RGB-D 深度图分割）基础上，引入多 SKU（6 种不同长宽、固定高度的物料块），通过 `marked_image` + 物料块长宽高尺寸输入 VLM，由 VLM 给出码放区域最优码放位置并结构化输出。结合 OWG 项目的 Set-of-Mark 视觉提示、结构化 JSON 通信等优势设计落地方案。
>
> **适用项目**：`aubo_i5_plan` master 分支
> **参考项目**：OWG（https://github.com/gtziafas/OWG ）

---

## 目录

1. [任务背景与目标](#一任务背景与目标)
2. [当前系统分析](#二当前系统分析)
3. [OWG 可借鉴的核心优势](#三owg-可借鉴的核心优势)
4. [多 SKU 系统设计](#四多-sku-系统设计)
5. [视觉感知改造：marked_image 生成与尺寸估计](#五视觉感知改造marked_image-生成与尺寸估计)
6. [VLM 码放位置优化](#六vlm-码放位置优化)
7. [执行层改造](#七执行层改造)
8. [通信架构与数据流](#八通信架构与数据流)
9. [实施步骤](#九实施步骤)
10. [文件改动清单](#十文件改动清单)
11. [风险与对策](#十一风险与对策)
12. [预期收益](#十二预期收益)

---

## 一、任务背景与目标

### 1.1 当前状态

- 已实现 RGB-D 深度图分割，可分割出物料块位置，完成纯视觉码垛
- 物料块统一尺寸：`0.06 × 0.06 × 0.06 m`（6cm 立方体）
- 码放策略：固定 2×2 网格，位置写死在 `PLACE_POSITIONS`

### 1.2 下一阶段目标

1. **引入多 SKU**：6 个长宽不同的物料块
2. **固定高度**：高度统一为当前物料块高度（0.06m），仅变换长宽
3. **VLM 码放优化**：将 `marked_image` + 各物料块长宽高尺寸传给 VLM
4. **结构化输出**：VLM 给出码放区域最优码放位置（结构化 JSON）
5. **结合 OWG 优势**：Set-of-Mark 视觉提示、结构化 JSON 通信、VLM 客户端复用

### 1.3 设计原则

- **高度不变 → Z 轴逻辑零改动**：所有阶段高度（PRE_GRASP_Z、GRASP_Z、LIFT_Z 等）均由固定高度推导，无需修改
- **仅 footprint 变化**：长宽变化只影响碰撞体尺寸、SDF 生成、码放位置（x, y）与旋转角
- **VLM 负责"怎么放"**：码放位置与旋转由 VLM 推理，传统 CV 负责"在哪"（精确 pick 位置）

---

## 二、当前系统分析

### 2.1 尺寸硬编码痛点

当前 `BOX_SIZE = 0.06` 在以下位置硬编码，是多 SKU 改造的核心障碍：

| 位置 | 文件 | 硬编码内容 | 影响 |
|------|------|-----------|------|
| 尺寸常量 | [pallet_positions.py](file:///workspace/aubo_i5_plan/src/aubo_palletizing/aubo_palletizing/pallet_positions.py) | `BOX_SIZE=0.06`, `BOX_HALF`, `BOX_TOP_Z` | 单一尺寸 |
| 碰撞体创建 | [palletizing_task_node.py:435](file:///workspace/aubo_i5_plan/src/aubo_palletizing/aubo_palletizing/palletizing_task_node.py) | `box.dimensions=[BOX_SIZE]*3` | 碰撞模型错误 |
| 附着碰撞体 | [palletizing_task_node.py:467](file:///workspace/aubo_i5_plan/src/aubo_palletizing/aubo_palletizing/palletizing_task_node.py) | `box.dimensions=[BOX_SIZE]*3` | attach 尺寸错误 |
| SDF 生成 | [spawn_boxes_node.py:88](file:///workspace/aubo_i5_plan/src/aubo_palletizing/aubo_palletizing/spawn_boxes_node.py) | `<size>{BOX_SIZE} {BOX_SIZE} {BOX_SIZE}</size>` | 生成统一方块 |
| 码放位置 | [pallet_positions.py:74](file:///workspace/aubo_i5_plan/src/aubo_palletizing/aubo_palletizing/pallet_positions.py) | `PLACE_POSITIONS` 固定 2×2 | 无法适应变尺寸 |
| 配置 | [palletizing_params.yaml](file:///workspace/aubo_i5_plan/src/aubo_palletizing/config/palletizing_params.yaml) | `box_size: 0.06` | 单值配置 |

### 2.2 高度固定带来的简化

由于高度固定为 0.06m，以下逻辑**无需改动**：

- `BOX_HALF = 0.03`（Z 轴中心）
- `BOX_TOP_Z = 0.06`（顶面）
- `PRE_GRASP_Z = 0.14`、`GRASP_Z = 0.065`、`LIFT_Z = 0.18`、`PLACE_Z = 0.065`
- 吸盘 attach 的 Z 偏移 `BOX_HALF = 0.03`
- 状态机各阶段 Z 高度逻辑

**仅需改动**：长宽（footprint）相关的碰撞体尺寸、SDF 生成、码放位置（x, y, yaw）。

---

## 三、OWG 可借鉴的核心优势

### 3.1 Set-of-Mark 视觉提示

OWG 在 [owg/markers/visualizer.py](file:///workspace/OWG/owg/markers/visualizer.py) 中为每个物体 mask 标注 ID，VLM 通过"选 ID"定位物体，而非纯文本描述。

**移植到码垛**：在深度图分割的 mask 上标注 ID（box_0~box_5），VLM 通过视觉指代理解每个物料块的位置与遮挡关系，输出"哪个 ID 放在哪"。

### 3.2 结构化 JSON 通信

OWG 的 VLM 返回结构化 JSON（如 `{'action':'pick','input':obj_id}`），下游直接解析。

**移植到码垛**：VLM 返回结构化码放计划：

```json
{
  "placement_plan": [
    {"id": "box_0", "x": 0.35, "y": 0.15, "yaw": 0, "reason": "..."}
  ]
}
```

### 3.3 VLM 客户端复用

OWG 的 [gpt_utils.py](file:///workspace/OWG/owg/gpt_utils.py) 已迁移到 GLM-4.6V（智谱 API），可直接复用为码垛项目的 VLM 客户端，支持图像 + 文本多模态输入。

### 3.4 图像+数据双通道输入

OWG 的视觉提示将"原图 + 标注图"组合为 subplot，同时携带文本场景数据。码垛场景同理：`marked_image`（视觉）+ 尺寸 JSON（精确数据）双通道送入 VLM。

---

## 四、多 SKU 系统设计

### 4.1 SKU 定义（6 种长宽，固定高度）

高度统一 `H = 0.06m`，长宽各不相同，覆盖典型工业料箱尺寸比例：

```python
# pallet_positions.py 新增

# 固定高度（所有 SKU 一致）
BOX_HEIGHT = 0.06          # 固定高度，不变
BOX_HALF_Z = BOX_HEIGHT / 2  # 0.03，Z 轴中心，不变
BOX_TOP_Z = BOX_HEIGHT       # 0.06，顶面，不变

# SKU 目录：6 种长宽组合（单位 m）
# 格式: SKU_ID -> (length, width, height)
SKU_CATALOG = {
    'box_0': (0.06, 0.06, 0.06),  # 正方形基准
    'box_1': (0.08, 0.06, 0.06),  # 长方形
    'box_2': (0.10, 0.06, 0.06),  # 长条形
    'box_3': (0.08, 0.08, 0.06),  # 大正方形
    'box_4': (0.06, 0.10, 0.06),  # 竖长方形（与 box_2 旋转 90°）
    'box_5': (0.12, 0.06, 0.06),  # 超长条形
}

BLOCK_NAMES = list(SKU_CATALOG.keys())  # ['box_0', ..., 'box_5']
NUM_BOXES = 6
```

### 4.2 尺寸查询函数

```python
def get_box_dimensions(box_name):
    """获取物料块尺寸 (length, width, height)"""
    return SKU_CATALOG[box_name]

def get_box_footprint(box_name):
    """获取底面尺寸 (length, width)，用于碰撞体和 SDF"""
    l, w, _ = SKU_CATALOG[box_name]
    return l, w
```

### 4.3 码放区域定义

码放区域需容纳 6 个变尺寸物料块，定义可配置边界：

```python
# 码放区域（Place Area）
PLACE_AREA = {
    'center': (0.40, 0.20),     # 中心点（世界坐标）
    'size': (0.22, 0.22),       # 区域长宽（需容纳所有 SKU）
    'z': BOX_HALF_Z,            # 码放高度 = 物料中心 Z
}
# 区域范围: x ∈ [0.29, 0.51], y ∈ [0.09, 0.31]
```

### 4.4 数据结构：码放计划

```python
from dataclasses import dataclass
from typing import Optional

@dataclass
class PlacementStep:
    """单个物料块的码放计划（VLM 输出）"""
    box_id: str           # 'box_0' ~ 'box_5'
    x: float              # 码放中心 x（世界坐标）
    y: float              # 码放中心 y（世界坐标）
    z: float              # 码放中心 z（= BOX_HALF_Z）
    yaw: float            # 绕 Z 轴旋转角（弧度，0 或 π/2）
    length: float         # 物料长（供执行层校验）
    width: float          # 物料宽
    reason: str           # VLM 给出的理由

@dataclass
class PalletPlan:
    """完整码放计划"""
    strategy: str                  # VLM 策略描述
    placement: list  # 各物料码放步骤
    pick_order: list               # 抓取顺序（含遮挡处理）
```

---

## 五、视觉感知改造：marked_image 生成与尺寸估计

### 5.1 改造目标

当前 RGB-D 深度图分割已能输出物料块位置。本阶段新增：
1. 为每个 mask 标注 ID，生成 `marked_image`（借鉴 OWG Set-of-Mark）
2. 估计各物料块长宽（深度图 + 像素面积 + 相机内参）
3. 匹配到 SKU 目录，输出结构化尺寸信息

### 5.2 marked_image 生成（移植 OWG 思想）

```python
# aubo_palletizing/marked_image.py（新增）
import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

class MarkedImageGenerator:
    """生成带 ID 标注的 marked_image（参考 OWG MarkVisualizer）"""

    def __init__(self):
        try:
            self.font = ImageFont.truetype("DejaVuSans-Bold.ttf", 18)
        except Exception:
            self.font = ImageFont.load_default()

    def generate(self, rgb_image, masks, ids):
        """
        为每个 mask 标注 ID + 轮廓 + 尺寸文字

        Args:
            rgb_image: (H, W, 3) BGR numpy
            masks: list of (H, W) bool/uint8
            ids: list of str/int，与 masks 一一对应

        Returns:
            marked_image: (H, W, 3) BGR
        """
        marked = rgb_image.copy()
        pil = Image.fromarray(cv2.cvtColor(marked, cv2.COLOR_BGR2RGB))
        draw = ImageDraw.Draw(pil)

        colors = [(0,255,0),(255,0,0),(0,0,255),(255,255,0),(255,0,255),(0,255,255)]

        for idx, (mask, bid) in enumerate(zip(masks, ids)):
            color = colors[idx % len(colors)]

            # 1. 绘制 mask 轮廓
            contours, _ = cv2.findContours(
                mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            cv2.drawContours(marked, contours, -1, color, 2)

            # 2. 在 mask 中心标注 ID
            M = cv2.moments(mask.astype(np.uint8))
            if M["m00"] != 0:
                cx = int(M["m10"] / M["m00"])
                cy = int(M["m01"] / M["m00"])
                # ID 圆圈背景
                draw.ellipse([cx-14, cy-14, cx+14, cy+14], fill=color)
                draw.text((cx-6, cy-8), str(bid), fill=(255,255,255), font=self.font)

        return cv2.cvtColor(np.array(pil), cv2.COLOR_RGB2BGR)

    def generate_subplot(self, rgb_image, marked_image, depth_colormap=None):
        """组合 subplot（参考 OWG create_subplot_image）"""
        if depth_colormap is not None:
            return np.hstack([rgb_image, marked_image, depth_colormap])
        return np.hstack([rgb_image, marked_image])
```

### 5.3 尺寸估计（深度图 + 内参）

```python
# aubo_palletizing/size_estimator.py（新增）
import numpy as np

class SizeEstimator:
    """从 mask + 深度图估计物料块长宽"""

    def __init__(self, camera_matrix):
        self.fx = camera_matrix[0, 0]
        self.fy = camera_matrix[1, 1]

    def estimate_footprint(self, mask, depth_image):
        """
        估计物料块底面长宽

        Args:
            mask: (H, W) bool
            depth_image: (H, W) float32，单位 m

        Returns:
            (length_m, width_m)
        """
        # mask 区域深度中位数
        valid_depth = depth_image[mask]
        valid_depth = valid_depth[valid_depth > 0]
        if len(valid_depth) == 0:
            return 0.0, 0.0
        z = np.median(valid_depth)

        # mask 最小外接矩形（考虑旋转）
        contours, _ = cv2.findContours(
            mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if len(contours) == 0:
            return 0.0, 0.0
        rect = cv2.minAreaRect(contours[0])  # ((cx,cy),(w,h),angle)
        w_px, h_px = rect[1]

        # 像素 → 米（针孔模型）
        length_m = max(w_px, h_px) * z / self.fx
        width_m = min(w_px, h_px) * z / self.fx
        return length_m, width_m

    def match_sku(self, length_m, width_m, catalog, tol=0.01):
        """
        将估计尺寸匹配到 SKU 目录

        Args:
            catalog: {id: (L, W, H)}
            tol: 尺寸容差 (m)
        Returns:
            matched_id or None
        """
        for bid, (L, W, H) in catalog.items():
            # 考虑旋转：L/W 顺序可互换
            if (abs(length_m - L) < tol and abs(width_m - W) < tol) or \
               (abs(length_m - W) < tol and abs(width_m - R) < tol):
                return bid
        return None
```

### 5.4 改造后的视觉节点输出

视觉节点在原有 PoseArray 基础上，新增发布 `marked_image` 和 `scene_info`：

```python
# vision_node.py 改造（伪代码，保留原有深度分割逻辑）
from aubo_palletizing.marked_image import MarkedImageGenerator
from aubo_palletizing.size_estimator import SizeEstimator
from aubo_palletizing.pallet_positions import SKU_CATALOG

class VisionNode(Node):
    def __init__(self):
        # ... 原有 RGB-D 订阅 ...

        self.marker = MarkedImageGenerator()
        # 新增发布：marked_image（传感图像）+ scene_info（JSON 字符串）
        self._marked_img_pub = self.create_publisher(
            Image, '/palletizing/marked_image', 1)
        self._scene_info_pub = self.create_publisher(
            String, '/palletizing/scene_info', 1)

    def _on_segmentation_done(self, masks, positions):
        """深度分割完成后调用"""
        # 1. 估计每个 mask 的尺寸并匹配 SKU
        scene_boxes = []
        for i, mask in enumerate(masks):
            L, W = self.estimator.estimate_footprint(mask, self._latest_depth)
            bid = self.estimator.match_sku(L, W, SKU_CATALOG) or f'box_{i}'
            scene_boxes.append({
                'id': bid,
                'pick_position': [positions[i][0], positions[i][1], BOX_HALF_Z],
                'length': round(L, 4),
                'width': round(W, 4),
                'height': BOX_HEIGHT,
            })

        # 2. 生成 marked_image
        ids = [b['id'] for b in scene_boxes]
        marked = self.marker.generate(self._latest_rgb, masks, ids)
        self._marked_img_pub.publish(self.bridge.cv2_to_imgmsg(marked, 'bgr8'))

        # 3. 发布 scene_info JSON
        scene = {'boxes': scene_boxes, 'place_area': PLACE_AREA}
        msg = String(); msg.data = json.dumps(scene, ensure_ascii=False)
        self._scene_info_pub.publish(msg)
```

---

## 六、VLM 码放位置优化

### 6.1 VLM 输入设计（双通道）

| 通道 | 内容 | 作用 |
|------|------|------|
| 视觉通道 | `marked_image`（带 ID 标注） | VLM 直观理解物料块位置、遮挡、形状 |
| 数据通道 | `scene_info` JSON（含各 ID 的长宽高 + 码放区域） | 提供精确尺寸与区域约束 |

### 6.2 VLM 客户端（复用 OWG gpt_utils.py）

```python
# aubo_palletizing/vlm_client.py（新增，移植自 OWG gpt_utils.py）
import os, json, base64, requests
from PIL import Image
from io import BytesIO

class VLMClient:
    """统一 VLM 客户端（参考 OWG request_gpt），默认 GLM-4.6V"""

    def __init__(self, model="glm-4.6v", api_key=None):
        self.model = model
        self.api_base = "https://open.bigmodel.cn/api/paas/v4/chat/completions"
        self.api_key = api_key or os.environ.get('ZHIPU_API_KEY')

    def plan_placement(self, marked_image_bgr, scene_info):
        """
        调用 VLM 规划码放位置

        Args:
            marked_image_bgr: numpy (H,W,3) BGR
            scene_info: dict，含 boxes 与 place_area
        Returns:
            PalletPlan dict
        """
        # 编码图像 base64
        img = Image.fromarray(marked_image_bgr[..., ::-1])  # BGR→RGB
        buf = BytesIO(); img.save(buf, format="PNG")
        img_b64 = base64.b64encode(buf.getvalue()).decode()

        prompt = self._build_prompt(scene_info)

        payload = {
            "model": self.model,
            "messages": [{"role": "user", "content": [
                {"type": "image_url", "image_url": {"url": f"data:image/png;base64,{img_b64}"}},
                {"type": "text", "text": prompt}
            ]}],
            "temperature": 0.1,
            "max_tokens": 2000,
        }
        headers = {"Authorization": f"Bearer {self.api_key}",
                   "Content-Type": "application/json"}
        resp = requests.post(self.api_base, json=payload, headers=headers, timeout=30)
        content = resp.json()['choices'][0]['message']['content']
        return self._parse_json(content)

    def _build_prompt(self, scene_info):
        boxes_str = json.dumps(scene_info['boxes'], ensure_ascii=False, indent=2)
        area = scene_info['place_area']
        return f"""你是一个码垛策略规划器。观察这张标注图，图中每个带颜色轮廓的方块都标注了红色 ID。

任务：将所有物料块码放到指定区域内，单层紧密排列，空间利用率最大化。

码放区域信息：
- 中心: ({area['center'][0]}, {area['center'][1]})
- 区域尺寸: {area['size'][0]}m × {area['size'][1]}m
- 码放高度 z: {area['z']}m

各物料块信息（含长宽高）：
{boxes_str}

规则：
1. 物料块可绕 Z 轴旋转 0° 或 90°（yaw=0 或 1.5708），以更好地填充空间
2. 物料块之间不得重叠，可紧贴（间隙≤2mm）
3. 必须完全在码放区域内
4. 优先大面积物料块先放，小面积填充
5. 输出严格 JSON 格式

请输出码放策略：
{{
  "strategy": "策略说明",
  "placement": [
    {{"id": "box_0", "x": 0.0, "y": 0.0, "z": 0.03, "yaw": 0, "length": 0.06, "width": 0.06, "reason": "..."}}
  ],
  "pick_order": ["box_0", "box_1"]
}}"""

    def _parse_json(self, content):
        """解析 VLM 返回的 JSON（参考 OWG 解析逻辑）"""
        try:
            if '```json' in content:
                s = content.split('```json')[1].split('```')[0]
            elif '```' in content:
                s = content.split('```')[1].split('```')[0]
            else:
                s = content
            return json.loads(s.strip())
        except Exception as e:
            return {"error": str(e), "raw": content}
```

### 6.3 VLM 输出示例

```json
{
  "strategy": "box_5(0.12×0.06)与box_2(0.10×0.06)沿长边贴边放置，box_0(0.06×0.06)填充角落，box_4旋转90°后与box_2并列，最大化空间利用率。",
  "placement": [
    {"id": "box_5", "x": 0.35, "y": 0.12, "z": 0.03, "yaw": 0,      "length": 0.12, "width": 0.06, "reason": "最长块贴区域左侧长边"},
    {"id": "box_2", "x": 0.35, "y": 0.21, "z": 0.03, "yaw": 0,      "length": 0.10, "width": 0.06, "reason": "紧贴box_5上方"},
    {"id": "box_4", "x": 0.43, "y": 0.12, "z": 0.03, "yaw": 1.5708, "length": 0.06, "width": 0.10, "reason": "旋转90°填充右侧"},
    {"id": "box_3", "x": 0.44, "y": 0.22, "z": 0.03, "yaw": 0,      "length": 0.08, "width": 0.08, "reason": "0.08方块填充右上角"},
    {"id": "box_1", "x": 0.49, "y": 0.13, "z": 0.03, "yaw": 0,      "length": 0.08, "width": 0.06, "reason": "0.08×0.06填充剩余空隙"},
    {"id": "box_0", "x": 0.49, "y": 0.20, "z": 0.03, "yaw": 0,      "length": 0.06, "width": 0.06, "reason": "0.06方块填充最后空位"}
  ],
  "pick_order": ["box_5", "box_2", "box_4", "box_3", "box_1", "box_0"]
}
```

### 6.4 码放位置校验（执行前）

VLM 输出需校验合法性，避免重叠/越界：

```python
# aubo_palletizing/plan_validator.py（新增）
import numpy as np

class PlanValidator:
    """校验 VLM 码放计划的合法性"""

    def __init__(self, place_area):
        self.area = place_area

    def validate(self, plan):
        """返回 (ok: bool, issues: list)"""
        issues = []
        placements = plan.get('placement', [])

        # 1. 边界检查
        for p in placements:
            l, w = p['length'], p['width']
            yaw = p['yaw']
            # 旋转后实际占地
            hl, hw = (l/2, w/2) if abs(yaw) < 0.1 else (w/2, l/2)
            x, y = p['x'], p['y']
            ax, ay = self.area['center']
            asx, asy = self.area['size']
            if (x-hl < ax-asx/2 or x+hl > ax+asx/2 or
                y-hw < ay-asy/2 or y+hw > ay+asy/2):
                issues.append(f"{p['id']} 越界")

        # 2. 重叠检查（AABB，保守）
        rects = []
        for p in placements:
            l, w = p['length'], p['width']
            yaw = p['yaw']
            hl, hw = (l/2, w/2) if abs(yaw) < 0.1 else (w/2, l/2)
            rects.append((p['id'], p['x']-hl, p['x']+hl, p['y']-hw, p['y']+hw))
        for i in range(len(rects)):
            for j in range(i+1, len(rects)):
                _, x1a,x1b,y1a,y1b = rects[i]
                _, x2a,x2b,y2a,y2b = rects[j]
                # 允许 2mm 间隙
                overlap = not (x1b < x2a+0.002 or x2b < x1a+0.002 or
                               y1b < y2a+0.002 or y2b < y1a+0.002)
                if overlap:
                    issues.append(f"{rects[i][0]} 与 {rects[j][0]} 重叠")

        return (len(issues) == 0, issues)
```

---

## 七、执行层改造

### 7.1 碰撞体尺寸动态化

当前碰撞体写死 `[BOX_SIZE, BOX_SIZE, BOX_SIZE]`，改为按 SKU 尺寸 + 旋转角生成：

```python
# palletizing_task_node.py 改造

def _box_dims_for_collision(self, box_name, yaw=0.0):
    """根据 SKU + 旋转角返回碰撞体 dimensions [x, y, z]"""
    L, W, H = SKU_CATALOG[box_name]
    # yaw≈0: x=L, y=W；yaw≈90°: x=W, y=L
    if abs(yaw) < 0.1:
        return [L, W, H]
    else:
        return [W, L, H]

def _add_block_as_collision(self, box_name, pose_list, yaw=0.0):
    """将物料块添加为碰撞物体（动态尺寸）"""
    co = CollisionObject()
    co.header.frame_id = 'base_link'
    co.id = box_name
    box = SolidPrimitive()
    box.type = SolidPrimitive.BOX
    box.dimensions = self._box_dims_for_collision(box_name, yaw)  # 改动点
    co.primitives.append(box)
    pose = Pose()
    pose.position.x = pose_list[0]
    pose.position.y = pose_list[1]
    pose.position.z = pose_list[2]
    # 旋转角（绕 Z 轴）
    pose.orientation.z = math.sin(yaw / 2)
    pose.orientation.w = math.cos(yaw / 2)
    co.primitive_poses.append(pose)
    co.operation = CollisionObject.ADD
    self._apply_collision_object(co)

def _attach_block(self, box_name, yaw=0.0):
    """附着碰撞体（动态尺寸）"""
    self._remove_block_collision(box_name)
    aco = AttachedCollisionObject()
    aco.link_name = EE_LINK
    aco.object.id = box_name
    aco.object.header.frame_id = EE_LINK
    box = SolidPrimitive()
    box.type = SolidPrimitive.BOX
    # attached 时物料随吸盘走，尺寸用原始 L,W,H（吸盘朝下）
    L, W, H = SKU_CATALOG[box_name]
    box.dimensions = [L, W, H]  # 改动点
    aco.object.primitives.append(box)
    # Z 偏移仍为 BOX_HALF_Z（高度不变）
    pose = Pose()
    pose.position.z = BOX_HALF_Z  # 0.03，不变
    # 物料相对吸盘的旋转（保留 yaw）
    pose.orientation.z = math.sin(yaw / 2)
    pose.orientation.w = math.cos(yaw / 2)
    aco.object.primitive_poses.append(pose)
    # ... 其余不变 ...
```

### 7.2 码放位置 VLM 驱动

状态机从 `PalletPlan` 读取码放位置与旋转，替代 `PLACE_POSITIONS`：

```python
# palletizing_task_node.py 改造

class PalletizingTask(Node):
    def __init__(self):
        # ... 原有初始化 ...
        # 新增：订阅 VLM 码放计划
        self._plan_sub = self.create_subscription(
            String, '/palletizing/pallet_plan', self._plan_callback, 1)
        self._plan = None  # PalletPlan dict

    def _plan_callback(self, msg):
        self._plan = json.loads(msg.data)
        self.get_logger().info('Received VLM pallet plan')

    def _get_place_pose(self, block_name):
        """从 VLM 计划读取码放位姿（替代 PLACE_POSITIONS）"""
        if self._plan is None:
            # Fallback：固定位置（仅 box_0~box_3，向后兼容）
            return PLACE_POSITIONS.get(block_name), 0.0
        for p in self._plan['placement']:
            if p['id'] == block_name:
                yaw = p.get('yaw', 0.0)
                return [p['x'], p['y'], p['z']], yaw
        return None, 0.0

    def _step(self, state, idx):
        block_name = BLOCK_NAMES[idx]
        block_pose = self._get_block_pose(block_name)
        place_pose, place_yaw = self._get_place_pose(block_name)  # 改动点

        if state == self.PLACE:
            self._temp_remove_placed_blocks()
            # PLACE 目标朝向需含 yaw（绕 Z 轴旋转）
            self._plan_and_execute_cartesian(
                place_pose[0], place_pose[1], PLACE_Z, yaw=place_yaw)  # 改动点
        elif state == self.DETACH:
            self._do_detach(block_name, place_pose, place_yaw)  # 改动点
        elif state == self.RETREAT:
            self._temp_remove_placed_blocks()
            self._go_to_retreat(place_pose, place_yaw)  # 改动点
        # ... 其余状态逻辑不变 ...
```

### 7.3 笛卡尔规划支持旋转

`_plan_and_execute_cartesian` 与 `_go_to_pre_place` 需传入 yaw，构造目标朝向：

```python
def _plan_and_execute_cartesian(self, x, y, z, yaw=0.0):
    """笛卡尔直线规划到目标点（支持绕 Z 旋转）"""
    # 基础朝向 = 吸盘朝下 (1,0,0,0)，叠加绕 Z 轴 yaw
    q_down = Quaternion(x=1.0, y=0.0, z=0.0, w=0.0)
    # 绕世界 Z 轴旋转 yaw
    qz = Quaternion(x=0.0, y=0.0,
                    z=math.sin(yaw/2), w=math.cos(yaw/2))
    target_orient = self._multiply_quaternions(qz, q_down)
    # ... 后续 GetCartesianPath 调用使用 target_orient ...
```

### 7.4 SDF 生成支持变尺寸

```python
# spawn_boxes_node.py 改造

def make_box_sdf(name, x, y, length, width, height, color):
    """生成变尺寸 box SDF"""
    r, g, b = color
    return f'''<?xml version="1.0"?>
<sdf version="1.6">
  <model name="{name}">
    <static>false</static>
    <pose>{x} {y} {height/2} 0 0 0</pose>
    <link name="link">
      <inertial>
        <mass>1.0</mass>
        <inertia>
          <ixx>0.0003</ixx><ixy>0</ixy><ixz>0</ixz>
          <iyy>0.0003</iyy><iyz>0</iyz>
          <izz>0.0003</izz>
        </inertia>
      </inertial>
      <collision name="collision">
        <geometry><box><size>{length} {width} {height}</size></box></geometry>
      </collision>
      <visual name="visual_body">
        <geometry><box><size>{length} {width} {height}</size></box></geometry>
        <material>
          <ambient>{r} {g} {b} 1</ambient>
          <diffuse>{r} {g} {b} 1</diffuse>
        </material>
      </visual>
    </link>
  </model>
</sdf>'''
```

---

## 八、通信架构与数据流

### 8.1 节点与话题

```
┌──────────────┐   RGB-D    ┌──────────────┐
│  Gazebo 相机  │───────────▶│  vision_node │
└──────────────┘            │ (深度分割+    │
                            │  marked_image)│
                            └──────┬───────┘
                                   │
              ┌────────────────────┼────────────────────┐
              │ /palletizing/       │ /palletizing/       │ /palletizing/
              │ detected_blocks     │ marked_image        │ scene_info
              │ (PoseArray)         │ (Image)             │ (String/JSON)
              ▼                    ▼                    ▼
┌──────────────┐            ┌──────────────────────────────┐
│              │            │      vlm_planner_node         │
│              │            │  marked_image + scene_info    │
│              │            │      → VLM → PalletPlan       │
│              │            └──────────────┬───────────────┘
│              │                           │ /palletizing/pallet_plan
│              │                           │ (String/JSON)
│              │                           ▼
│ palletizing_ │            ┌──────────────────────────────┐
│ task_node    │◀───────────│   自身订阅 pallet_plan        │
│ (状态机执行)  │            │   读取 placement + pick_order │
└──────────────┘            └──────────────────────────────┘
```

### 8.2 新增话题/服务

| 话题/服务 | 类型 | 方向 | 说明 |
|-----------|------|------|------|
| `/palletizing/marked_image` | `Image` | vision → vlm_planner | 带 ID 标注的图像 |
| `/palletizing/scene_info` | `String` (JSON) | vision → vlm_planner | 各 box 尺寸 + 码放区域 |
| `/palletizing/pallet_plan` | `String` (JSON) | vlm_planner → task | VLM 码放计划 |
| `/palletizing/request_plan` | `std_srvs/Trigger` | task → vlm_planner | 请求规划（可选） |

### 8.3 完整数据流

```
1. RGB-D → vision_node 深度分割 → masks + positions
2. masks + 深度图 → SizeEstimator → 各 box 长宽 → 匹配 SKU_CATALOG
3. masks + IDs → MarkedImageGenerator → marked_image
4. marked_image + scene_info(JSON) → vlm_planner_node
5. vlm_planner_node → VLMClient.plan_placement() → PalletPlan JSON
6. PalletPlan → PlanValidator 校验 → 合法则发布
7. palletizing_task_node 订阅 PalletPlan
8. 状态机按 pick_order 执行，每个 box 用 placement 中的 (x,y,yaw) 码放
9. 碰撞体尺寸动态从 SKU_CATALOG 读取
```

---

## 九、实施步骤

| 步骤 | 内容 | 产出 |
|------|------|------|
| 1 | `pallet_positions.py` 新增 `SKU_CATALOG`、`BOX_HEIGHT`、`get_box_dimensions` | 尺寸数据结构 |
| 2 | 新增 `marked_image.py`（MarkedImageGenerator） | marked_image 生成 |
| 3 | 新增 `size_estimator.py`（SizeEstimator） | 深度图尺寸估计 + SKU 匹配 |
| 4 | 改造 `vision_node.py`：分割后生成 marked_image + scene_info 并发布 | 视觉双通道输出 |
| 5 | 新增 `vlm_client.py`（移植 OWG，默认 GLM-4.6V） | VLM 调用能力 |
| 6 | 新增 `vlm_planner_node.py`：订阅 marked_image + scene_info，调用 VLM，发布 PalletPlan | VLM 规划节点 |
| 7 | 新增 `plan_validator.py`：边界 + 重叠校验 | 计划合法性检查 |
| 8 | 改造 `spawn_boxes_node.py`：SDF 按变尺寸生成，spawn 6 个不同 SKU | 多 SKU 场景生成 |
| 9 | 改造 `palletizing_task_node.py`：碰撞体动态尺寸 + VLM 驱动码放位置 + yaw 旋转 | 执行层多 SKU 支持 |
| 10 | 改造 `palletizing_params.yaml`、`launch`：6 个 box、新增节点 | 配置与启动 |
| 11 | 端到端测试：6 SKU 码垛，验证 VLM 计划合理性与执行成功率 | 验收 |

---

## 十、文件改动清单

| 操作 | 文件 | 说明 |
|------|------|------|
| 修改 | [pallet_positions.py](file:///workspace/aubo_i5_plan/src/aubo_palletizing/aubo_palletizing/pallet_positions.py) | 新增 `SKU_CATALOG`、`BOX_HEIGHT`、`PLACE_AREA`、尺寸查询函数；保留 Z 高度常量不变 |
| 新增 | `aubo_palletizing/marked_image.py` | MarkedImageGenerator（移植 OWG Set-of-Mark） |
| 新增 | `aubo_palletizing/size_estimator.py` | 深度图尺寸估计 + SKU 匹配 |
| 新增 | `aubo_palletizing/vlm_client.py` | VLM 客户端（移植 OWG gpt_utils.py，默认 GLM-4.6V） |
| 新增 | `aubo_palletizing/vlm_planner_node.py` | VLM 规划节点 |
| 新增 | `aubo_palletizing/plan_validator.py` | 码放计划校验 |
| 修改 | [vision_node.py](file:///workspace/aubo_i5_plan/src/aubo_palletizing/aubo_palletizing/vision_node.py) | 分割后生成 marked_image + scene_info |
| 修改 | [spawn_boxes_node.py](file:///workspace/aubo_i5_plan/src/aubo_palletizing/aubo_palletizing/spawn_boxes_node.py) | SDF 变尺寸生成，6 个 SKU |
| 修改 | [palletizing_task_node.py](file:///workspace/aubo_i5_plan/src/aubo_palletizing/aubo_palletizing/palletizing_task_node.py) | 碰撞体动态尺寸 + VLM 驱动码放 + yaw 旋转 |
| 修改 | [palletizing_params.yaml](file:///workspace/aubo_i5_plan/src/aubo_palletizing/config/palletizing_params.yaml) | num_boxes=6，SKU 列表 |
| 修改 | [vision_palletizing.launch.py](file:///workspace/aubo_i5_plan/src/aubo_palletizing/launch/vision_palletizing.launch.py) | 新增 vlm_planner_node |
| 修改 | `setup.py` | 注册 vlm_planner_node 入口 |
| 新增 | `aubo_palletizing/prompts/palletizing_planning.txt` | 码放规划 Prompt 模板（可选外置） |

---

## 十一、风险与对策

| 风险 | 影响 | 对策 |
|------|------|------|
| VLM 输出位置重叠/越界 | 码放失败 | PlanValidator 校验，不合法则请求重规划或 Fallback 固定布局 |
| 深度图尺寸估计误差（>1cm） | SKU 匹配错误 | 1) 容差 tol=1cm；2) 匹配失败时用估计值；3) spawn 时已知尺寸直传（仿真阶段） |
| GLM-4.6V JSON 格式不稳定 | 解析失败 | 1) Prompt 强调"严格 JSON"；2) `_parse_json` 容错；3) Fallback |
| 长条形物料（0.12m）笛卡尔规划困难 | PLACE 失败 | 1) yaw 仅允许 0/90°；2) 安全高度过渡；3) OMPL fallback |
| 旋转后碰撞 padding 误判 | 规划失败 | 沿用现有"临时移除碰撞体"策略，PLACE 阶段移除邻 box |
| 6 个 box 码放区域不足 | 越界 | 扩大 PLACE_AREA 至 0.22×0.22m，校验时拦截 |
| VLM API 延迟（2-5s） | 节拍变慢 | 仅规划阶段调用一次，执行阶段无 VLM 调用 |

---

## 十二、预期收益

### 12.1 功能提升

| 维度 | 当前 | 优化后 |
|------|------|--------|
| SKU 数量 | 1 种（0.06 立方体） | 6 种（变长宽，固定高） |
| 码放策略 | 固定 2×2 网格 | VLM 智能规划，空间利用率最优 |
| 旋转支持 | 无 | 支持 0°/90° 旋转 |
| 尺寸适应性 | 单一尺寸 | 任意长宽（固定高） |
| 智能决策 | 无 | VLM 基于 marked_image + 尺寸推理 |

### 12.2 与 OWG 思想的结合点

| OWG 优势 | 在本方案的应用 |
|---------|--------------|
| Set-of-Mark 视觉提示 | marked_image 标注 ID，VLM 视觉指代 |
| 结构化 JSON 通信 | PalletPlan JSON，执行层直接解析 |
| VLM 客户端（GLM-4.6V） | 复用 OWG gpt_utils.py 迁移成果 |
| 图像+数据双通道 | marked_image（视觉）+ scene_info（尺寸数据） |
| 视觉提示构造器 | MarkedImageGenerator 移植自 OWG visualizer.py |

### 12.3 性能指标预期

| 指标 | 目标 |
|------|------|
| SKU 尺寸识别准确率 | >90%（仿真已知尺寸直传则 100%） |
| VLM 码放计划合法率 | >85%（经 PlanValidator 校验） |
| 空间利用率 | >80%（相比固定 2×2 显著提升） |
| 单次码垛耗时 | ~45-50s（含一次 VLM 规划 ~3s） |
| 6 box 码放成功率 | >80% |

---

## 附录：SKU 尺寸表

| ID | 长 (m) | 宽 (m) | 高 (m) | 形状描述 |
|----|--------|--------|--------|---------|
| box_0 | 0.06 | 0.06 | 0.06 | 正方形（基准） |
| box_1 | 0.08 | 0.06 | 0.06 | 长方形 |
| box_2 | 0.10 | 0.06 | 0.06 | 长条形 |
| box_3 | 0.08 | 0.08 | 0.06 | 大正方形 |
| box_4 | 0.06 | 0.10 | 0.06 | 竖长方形 |
| box_5 | 0.12 | 0.06 | 0.06 | 超长条形 |

---

**文档版本**：v1.0
**适用分支**：aubo_i5_plan master
**核心思路**：高度固定 → Z 轴零改动；长宽变化 → 碰撞体/SDF/码放位置动态化；VLM + marked_image → 智能码放规划
