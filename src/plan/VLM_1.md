# VLM 多 SKU 码垛 — 阶段三 Step 1~3 实施总结

> **文档目的**：记录 VLM 多 SKU 码垛方案阶段三前三步（视觉感知 + 尺寸估计 + SoM 视觉提示）的完整实施成果，并阐明新增代码的功能、视觉图像的后续使用方式，作为后续 Step 4~6（VLM 规划与执行）的输入接口说明。
>
> **关联文档**：[VLM_AUBO.md](file:///home/cyw/aubo_ros2_ws/src/plan/VLM_AUBO.md)（总体方案）、[plan_3.md](file:///home/cyw/aubo_ros2_ws/src/plan/plan_3.md)（详细设计）
> **测试时间**：2026-06-30
> **测试种子**：`seed=42`，6 个变长宽 SKU 物料块

---

## 目录

1. [阶段三流水线总览](#一阶段三流水线总览)
2. [本次最新更改清单](#二本次最新更改清单)
3. [新增代码模块功能详解](#三新增代码模块功能详解)
4. [视觉图像的产出与后续使用](#四视觉图像的产出与后续使用)
5. [scene_info JSON 接口规范](#五scene_info-json-接口规范)
6. [仿真测试结果](#六仿真测试结果)
7. [已知问题与后续 Step 4~6 衔接](#七已知问题与后续-step-46-衔接)

---

## 一、阶段三流水线总览

```
┌─────────────────────────────────────────────────────────────┐
│  Step 1: RGB-D 几何感知（vision_node.py）                    │
│  点云 → ROI 裁剪 → heightmap → 连通域 → 6 box 检测           │
│  输出: boxes[{id, x, y, hm_mask}]                            │
└───────────────────────────┬─────────────────────────────────┘
                            │
                            ▼
┌─────────────────────────────────────────────────────────────┐
│  Step 2: 尺寸估计 + SKU 匹配（size_estimator.py）            │
│  hm_mask → cv2.minAreaRect → 像素长宽 × 0.002m → SKU 匹配    │
│  输出: size_info{sku_id, sku_length, sku_width, height}      │
└───────────────────────────┬─────────────────────────────────┘
                            │
                            ▼
┌─────────────────────────────────────────────────────────────┐
│  Step 3: SoM 视觉提示 + scene_info 发布（marked_image.py）   │
│  hm_mask 反投影 → RGB mask → 半透明覆盖+轮廓+ID 标注         │
│  输出: /palletizing/marked_image + /palletizing/scene_info   │
└───────────────────────────┬─────────────────────────────────┘
                            │
                            ▼ （Step 4~6 待实施）
┌─────────────────────────────────────────────────────────────┐
│  Step 4: VLM 码放规划（消费 marked_image + scene_info）      │
│  Step 5: 规划结果解析 → 机械臂执行                           │
│  Step 6: 闭环重规划与失败恢复                                 │
└─────────────────────────────────────────────────────────────┘
```

---

## 二、本次最新更改清单

### 2.1 新增文件

| 文件 | 功能 | 行数 |
|------|------|------|
| [size_estimator.py](file:///home/cyw/aubo_ros2_ws/src/aubo_palletizing/aubo_palletizing/size_estimator.py) | heightmap minAreaRect 尺寸估计 + SKU 容差匹配 | 150 |
| [marked_image.py](file:///home/cyw/aubo_ros2_ws/src/aubo_palletizing/aubo_palletizing/marked_image.py) | OWG SoM 视觉提示标注（半透明覆盖+轮廓+ID） | 153 |

### 2.2 修改文件

| 文件 | 改动要点 |
|------|---------|
| [vision_node.py](file:///home/cyw/aubo_ros2_ws/src/aubo_palletizing/aubo_palletizing/vision_node.py) | ① 新增 `multi_sku` 参数切换 4/6 box 模式；② ROI 范围扩大至 `[0.10,0.72]×[-0.45,0.05]`；③ 集成 `estimate_and_match()` 估计尺寸；④ 新增 `_publish_multi_sku_outputs()` 发布 scene_info + SoM 图；⑤ 新增 `_backproject_heightmap_mask_to_rgb()` mask 反投影；⑥ 新增 `/palletizing/scene_info`、`/palletizing/marked_image` 话题 |
| [test_vision.py](file:///home/cyw/aubo_ros2_ws/src/aubo_palletizing/aubo_palletizing/test_vision.py) | 同步更新 ROI 范围与 vision_node 保持一致 |
| [vision_palletizing.launch.py](file:///home/cyw/aubo_ros2_ws/src/aubo_palletizing/launch/vision_palletizing.launch.py) | ① 新增 `multi_sku` 启动参数（默认 `true`）；② 参数传递给 spawn_boxes_node 和 vision_node；③ `num_boxes` 默认值改为 6；④ multi_sku 模式下用 `UnlessCondition` 跳过 palletizing_task_node（Step 6 未实现） |

### 2.3 关键参数变更

**ROI 范围（vision_node.py L44-49）**：

| 参数 | 旧值 | 新值 | 原因 |
|------|------|------|------|
| `ROI_X_MIN/MAX` | `[0.20, 0.60]` | `[0.10, 0.72]` | 多 SKU 最大 box 0.12m，spawn 边缘 box 需留半 box 余量 |
| `ROI_Y_MIN/MAX` | `[-0.35, 0.00]` | `[-0.45, 0.05]` | 同上，避免边缘 box 被裁掉导致漏检 |

> **实测影响**：旧 ROI 下 box_5 只有 1/3 进入有效区域被漏检（5/6），扩大后 6/6 全检出。

---

## 三、新增代码模块功能详解

### 3.1 size_estimator.py — 尺寸估计与 SKU 匹配

**核心思路**：heightmap 已是世界坐标投影（2mm/像素），mask 像素尺寸直接乘分辨率即得物理尺寸，无需深度+内参换算。

**三个函数**：

1. **`estimate_size_from_heightmap(mask, heightmap_res=0.002)`**
   - 输入：heightmap 空间的二值 mask
   - 算法：`cv2.minAreaRect()` 求最小外接矩形
   - 输出：`{length, width, angle, pixel_length, pixel_width}`（长边、短边、角度）
   - 关键：`max(w,h)` 为长边，`min(w,h)` 为短边

2. **`match_sku(length, width, tolerance=0.015)`**
   - 输入：估计长宽（米）
   - 算法：遍历 `SKU_CATALOG`（6 种 SKU），长宽可互换（旋转 90°），取总误差最小者
   - 阈值判定：`best_error > 2 * tolerance` 则返回 None
   - 输出：`(sku_id, sku_info, total_error)`

3. **`estimate_and_match(mask, ...)`**
   - 一站式封装：尺寸估计 + SKU 匹配
   - 输出统一字典，含 `estimated_length/width`、`sku_id`、`sku_length/width`、`height`、`match_error`

**SKU_CATALOG**（定义于 `pallet_positions.py`）：

| sku_id | length (m) | width (m) | height (m) |
|--------|-----------|-----------|-----------|
| sku_0 | 0.06 | 0.06 | 0.06 |
| sku_1 | 0.10 | 0.06 | 0.06 |
| sku_2 | 0.12 | 0.06 | 0.06 |
| sku_3 | 0.08 | 0.08 | 0.06 |
| sku_4 | 0.10 | 0.10 | 0.06 |
| sku_5 | 0.12 | 0.08 | 0.06 |

### 3.2 marked_image.py — OWG SoM 视觉提示标注

**移植来源**：OWG 项目 `owg/markers/visualizer.py` 的 `MarkVisualizer`

**三阶段绘制**（对应 OWG 的 `mask_opacity` + `polygon` + `mark`）：

1. **Phase 1 — 半透明彩色覆盖**
   - 6 种预设颜色（与 spawn BOX_COLORS 对应）
   - `cv2.addWeighted(overlay, 0.35, marked, 0.65, 0)` 合成

2. **Phase 2 — 多边形轮廓**
   - `cv2.findContours(RETR_EXTERNAL)` 提取外轮廓
   - `cv2.drawContours(thickness=2)` 绘制，确保清晰可见

3. **Phase 3 — 中心 ID 标签**
   - 计算 mask 质心
   - 绘制彩色背景框 + 白色数字 ID
   - `draw_som_with_size_info()` 额外在 ID 下方标注 `sku_id L.x W.xcm`（调试用）

**对外接口**：
- `draw_som_marks(rgb_image, masks, ids, colors, opacity)` — 基础版（Step 4 VLM 用）
- `draw_som_with_size_info(rgb_image, masks, ids, size_infos, ...)` — 调试版（带尺寸文字）

### 3.3 vision_node.py — 多 SKU 集成扩展

**新增方法**：

#### `_publish_multi_sku_outputs(rgb_img, boxes, heightmap, T_cam_to_world)`

阶段三核心发布逻辑，对每个 box 执行：

1. 调用 `_backproject_heightmap_mask_to_rgb()` 将 heightmap mask 反投影到 RGB 空间
2. 构建 `scene_box` 条目（id、pick_position、length/width/height、sku_id）
3. 调用 `draw_som_with_size_info()` 生成 SoM 标注图
4. 发布到 `/palletizing/marked_image`（10Hz，640×480 BGR）
5. 聚合所有 box 为 `scene_info` JSON，发布到 `/palletizing/scene_info`

#### `_backproject_heightmap_mask_to_rgb(hm_mask, heightmap, T_world_to_optical, camera_matrix, rgb_shape)`

mask 跨空间反投影，流程：

```
heightmap mask 轮廓点 (xi, yi)
    │
    ├─ heightmap[xy] 取 z → world (wx, wy, wz)
    │
    ├─ T_world_to_optical → optical (X, Y, Z)
    │
    ├─ 内参投影 (fx*X/Z+cx, fy*Y/Z+cy) → RGB (u, v)
    │
    └─ cv2.fillPoly 填充多边形 → RGB mask
```

> **设计依据**：heightmap 是世界坐标系投影，RGB 是相机光学系，需通过 `T_world_to_optical` 和内参联合变换。

**新增话题**：

| 话题 | 类型 | 频率 | 内容 |
|------|------|------|------|
| `/palletizing/scene_info` | `std_msgs/String` | 10Hz | 场景 JSON（见第五节） |
| `/palletizing/marked_image` | `sensor_msgs/Image` | 10Hz | SoM 标注图（BGR8） |

### 3.4 vision_palletizing.launch.py — 启动参数扩展

**新增 `multi_sku` 参数**：
- 默认 `true`，启用 6 box 变长宽模式
- 传递给 `spawn_boxes_node`（生成 6 种 SKU）和 `vision_node`（切换检测参数）

**条件启动**：
- `multi_sku:=true` 时，`palletizing_task_node` 被 `UnlessCondition` 跳过（Step 6 未实现，避免旧 4-box 逻辑干扰）
- `multi_sku:=false` 时，回退到原 4-box 单 SKU 流程

---

## 四、视觉图像的产出与后续使用

### 4.1 产出的视觉数据流

```
pick_rgbd_camera
    │
    ├─ /depth (深度) ─┐
    ├─ /color (RGB) ──┤
    └─ /camera_info ──┤
                      ▼
              vision_node (10Hz)
                      │
    ┌─────────────────┼──────────────────────┐
    │                 │                      │
    ▼                 ▼                      ▼
/palletizing/      /palletizing/         /palletizing/
detected_blocks    marked_image          scene_info
(PoseArray)        (Image, SoM 标注)     (String, JSON)
                      │                      │
                      └──────┬───────────────┘
                             │
                             ▼ （Step 4 待接入）
                    VLM Planner Node
```

### 4.2 `/palletizing/marked_image` 的后续使用（Step 4）

SoM 标注图是 VLM 的**核心视觉输入**，仿照 OWG 双图输入模式：

| 输入 | 作用 |
|------|------|
| **marked_image**（SoM 标注图） | VLM 通过图中的数字 ID 指代具体物料块 |
| **scene_info JSON** | 提供 ID 对应的精确尺寸、位置、SKU 信息 |

**VLM 调用示例**（Step 4 待实现）：

```python
# 1. 订阅 marked_image 和 scene_info
rgb_msg = await self._recv_marked_image()      # 640×480 BGR
scene_info = await self._recv_scene_info()      # JSON dict

# 2. 构建 VLM 多模态 prompt
prompt = f"""
你是码垛规划助手。图中用数字 ID 标注了 {scene_info['num_boxes']} 个物料块。
场景信息（JSON）：
{json.dumps(scene_info, ensure_ascii=False)}

请输出码放计划 JSON：每个 box 的放置位置 (x, y, z) 和旋转角度 (0 或 90)。
放置区域：center={scene_info['place_area']['center']}, size={scene_info['place_area']['size']}
"""

# 3. 编码图为 base64 送入 VLM（GLM-4.6V / GPT-4o）
img_b64 = encode_image_to_base64(rgb_msg)
response = request_gpt(prompt, img_b64, model='glm-4.6v')

# 4. 解析 VLM 返回的 JSON 码放计划
plan = parse_response_json(response)
```

### 4.3 `marked_image` 的可视化调试

测试时已保存样本供查阅：
- `/tmp/som_marked.png` — SoM 标注图（640×480，含 ID + 尺寸文字）
- `/tmp/block_mask_debug.png` — heightmap mask 调试图（250×310，JET 伪彩）

---

## 五、scene_info JSON 接口规范

### 5.1 完整结构

```json
{
  "scene_boxes": [
    {
      "id": "box_0",
      "pick_position": [0.457, -0.370, 0.03],
      "length": 0.06,
      "width": 0.06,
      "height": 0.06,
      "sku_id": "sku_0"
    }
    // ... 共 num_boxes 个
  ],
  "place_area": {
    "center": [0.4, 0.2],
    "size": [0.24, 0.24],
    "z": 0.03
  },
  "num_boxes": 6
}
```

### 5.2 字段说明

| 字段 | 类型 | 说明 |
|------|------|------|
| `scene_boxes[].id` | str | 与 marked_image 中的数字 ID 一致，格式 `box_{N}` |
| `scene_boxes[].pick_position` | [x, y, z] | 抓取位置（世界坐标系，米），z 为 box 半高 |
| `scene_boxes[].length/width/height` | float | SKU 精确尺寸（米），匹配失败时为估计值 |
| `scene_boxes[].sku_id` | str / null | 匹配的 SKU ID，未匹配时为 null |
| `place_area.center` | [x, y] | 放置区域中心（世界坐标系） |
| `place_area.size` | [w, h] | 放置区域尺寸（米） |
| `place_area.z` | float | 放置区域表面 z 高度 |
| `num_boxes` | int | 检测到的 box 总数 |

### 5.3 VLM 规划消费约定（Step 4）

VLM 输出的码放计划应遵循以下格式（待 Step 4 确定最终 schema）：

```json
{
  "plan": [
    {
      "box_id": "box_0",
      "place_position": [0.35, 0.15, 0.03],
      "rotation": 0,
      "reason": "sku_0 为最小方块，先放置于角落"
    }
  ]
}
```

---

## 六、仿真测试结果

### 6.1 测试配置

```bash
ros2 launch aubo_palletizing vision_palletizing.launch.py \
    multi_sku:=true num_boxes:=6 seed:=42
```

### 6.2 检测与匹配结果

| 检测 ID | 检测位置 (x, y) | Spawn 实际 SKU | 匹配 SKU | 估计尺寸 (m) | 位置误差 |
|---------|----------------|---------------|---------|-------------|---------|
| box_0 | (0.457, -0.370) | sku_0 (0.06×0.06) | **sku_0** ✓ | 0.06×0.06 | 1.6mm |
| box_1 | (0.313, -0.299) | sku_1 (0.10×0.06) | **sku_1** ✓ | 0.10×0.06 | 2.3mm |
| box_2 | (0.583, -0.257) | sku_3 (0.08×0.08) | **sku_3** ✓ | 0.08×0.08 | 0.7mm |
| box_3 | (0.225, -0.169) | sku_5 (0.12×0.08) | **sku_5** ✓ | 0.12×0.08 | 1.8mm |
| box_4 | (0.495, -0.137) | sku_2 (0.12×0.06) | **sku_2** ✓ | 0.12×0.06 | 1.5mm |
| box_5 | (0.308, -0.043) | sku_4 (0.10×0.10) | **sku_4** ✓ | 0.10×0.10 | 2.2mm |

### 6.3 性能指标

| 指标 | 结果 |
|------|------|
| 检测率 | **6/6 (100%)** |
| SKU 匹配正确率 | **6/6 (100%)** |
| 位置精度 | 0.7 ~ 2.3mm |
| marked_image 发布频率 | 10Hz（640×480 BGR） |
| scene_info 发布频率 | 10Hz |
| 无错误/异常日志 | ✓ |

### 6.4 关键问题与修复

**问题**：初版 ROI `[0.20,0.60]×[-0.35,0.00]` 下，box_5 只有 1/3 进入有效区域，导致漏检（5/6）。

**修复**：将 ROI 扩大至 `[0.10,0.72]×[-0.45,0.05]`，覆盖 spawn 范围 + 半 box 余量（最大 box 0.12m），6/6 全检出。

---

## 七、已知问题与后续 Step 4~6 衔接

### 7.1 当前已具备能力

- ✅ 6 种变长宽 SKU 物料块的几何检测
- ✅ heightmap 空间精确尺寸估计（minAreaRect）
- ✅ SKU 容差匹配（长宽可互换，容差 ±15mm）
- ✅ OWG 风格 SoM 视觉提示（半透明覆盖+轮廓+ID）
- ✅ heightmap mask → RGB mask 反投影
- ✅ scene_info JSON 发布（供 VLM 消费）
- ✅ marked_image 发布（供 VLM 视觉输入）

### 7.2 Step 4~6 待实施

| Step | 内容 | 输入 | 输出 |
|------|------|------|------|
| **4** | VLM 码放规划节点 | marked_image + scene_info | 码放计划 JSON（box_id → place_position + rotation） |
| **5** | 规划解析与机械臂执行 | 码放计划 JSON | MoveIt 目标位姿序列 |
| **6** | 闭环重规划与失败恢复 | 执行反馈 | 重规划触发 |

### 7.3 衔接注意事项

1. **VLM 节点订阅**：Step 4 的 VLM planner 节点应订阅 `/palletizing/marked_image`（`sensor_msgs/Image`）和 `/palletizing/scene_info`（`std_msgs/String`），二者同频 10Hz 发布，可按时间戳同步。

2. **ID 一致性**：`marked_image` 中的数字 ID 与 `scene_info.scene_boxes[].id` 中的 `box_{N}` 后缀 N 一致，VLM 可通过 ID 跨模态关联。

3. **SKU 失配处理**：当 `sku_id` 为 null 时（尺寸超出容差），`length/width` 为估计值，VLM 可据此决策是否仍可码放。

4. **放置区域约束**：`place_area` 提供了码放目标区域，VLM 规划的 `place_position` 应落在 `[center - size/2, center + size/2]` 范围内。

5. **palletizing_task_node 隔离**：当前 launch 在 `multi_sku:=true` 时跳过旧 palletizing_task_node，Step 6 实现后需移除该 `UnlessCondition` 或替换为新版执行节点。

---

## 附录：关键文件路径速查

| 文件 | 路径 |
|------|------|
| 尺寸估计模块 | [src/aubo_palletizing/aubo_palletizing/size_estimator.py](file:///home/cyw/aubo_ros2_ws/src/aubo_palletizing/aubo_palletizing/size_estimator.py) |
| SoM 标注模块 | [src/aubo_palletizing/aubo_palletizing/marked_image.py](file:///home/cyw/aubo_ros2_ws/src/aubo_palletizing/aubo_palletizing/marked_image.py) |
| 视觉节点 | [src/aubo_palletizing/aubo_palletizing/vision_node.py](file:///home/cyw/aubo_ros2_ws/src/aubo_palletizing/aubo_palletizing/vision_node.py) |
| SKU 目录与放置区 | [src/aubo_palletizing/aubo_palletizing/pallet_positions.py](file:///home/cyw/aubo_ros2_ws/src/aubo_palletizing/aubo_palletizing/pallet_positions.py) |
| 启动文件 | [src/aubo_palletizing/launch/vision_palletizing.launch.py](file:///home/cyw/aubo_ros2_ws/src/aubo_palletizing/launch/vision_palletizing.launch.py) |
| 总体方案文档 | [src/plan/VLM_AUBO.md](file:///home/cyw/aubo_ros2_ws/src/plan/VLM_AUBO.md) |
