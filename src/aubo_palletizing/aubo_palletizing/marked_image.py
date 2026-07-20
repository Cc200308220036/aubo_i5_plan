"""
Set-of-Mark 视觉提示标注模块（Step 3）

移植 OWG 项目 MarkVisualizer 的核心思想：
1. 对每个 mask 绘制半透明彩色覆盖（不同颜色区分）
2. 绘制多边形轮廓
3. 在 mask 质心处标注数字 ID（带背景框，确保可读性）

参考: owg/markers/visualizer.py MarkVisualizer
"""
import cv2
import numpy as np


# 标注颜色（BGR 0-255，与 spawn_boxes_node BOX_COLORS 对应）
# spawn BOX_COLORS: (r,g,b) 0-1 → BGR 0-255
SOM_COLORS = [
    (204, 153,  51),  # 蓝 (0.2, 0.6, 0.8)
    (102, 204,  51),  # 绿 (0.2, 0.8, 0.4)
    ( 51, 153, 204),  # 橙 (0.8, 0.6, 0.2)
    (153,  51, 204),  # 粉 (0.8, 0.2, 0.6)
    (204,  51, 153),  # 紫 (0.6, 0.2, 0.8)
    ( 51, 204, 230),  # 黄 (0.9, 0.9, 0.2)
]


def draw_som_marks(rgb_image, masks, ids, colors=None, opacity=0.35):
    """在 RGB 图像上绘制 Set-of-Mark 标注

    Args:
        rgb_image: BGR 图像 (H, W, 3) uint8
        masks: list of np.ndarray (H, W) uint8, 每个 box 的 RGB 空间 mask
        ids: list, 每个 box 的 ID（int 或 str）
        colors: list of (B,G,R) tuples, 可选；默认 SOM_COLORS
        opacity: 半透明覆盖不透明度 (0-1)

    Returns:
        marked_image: BGR 图像 (H, W, 3) uint8
    """
    if colors is None:
        colors = SOM_COLORS

    marked = rgb_image.copy()
    overlay = marked.copy()

    # Phase 1: 半透明覆盖
    for idx, (mask, bid) in enumerate(zip(masks, ids)):
        color = colors[idx % len(colors)]
        mask_bool = mask > 0
        if not mask_bool.any():
            continue
        overlay[mask_bool] = color

    # 合成半透明覆盖
    marked = cv2.addWeighted(overlay, opacity, marked, 1 - opacity, 0)

    # Phase 2: 多边形轮廓（在覆盖之上，确保清晰可见）
    for idx, (mask, bid) in enumerate(zip(masks, ids)):
        color = colors[idx % len(colors)]
        contours, _ = cv2.findContours(
            mask.astype(np.uint8), cv2.RETR_EXTERNAL,
            cv2.CHAIN_APPROX_SIMPLE)
        if contours:
            cv2.drawContours(marked, contours, -1, color, 2)

    # Phase 3: 中心 ID 标签（带背景框）
    for idx, (mask, bid) in enumerate(zip(masks, ids)):
        color = colors[idx % len(colors)]

        # 计算质心
        ys, xs = np.where(mask > 0)
        if len(ys) == 0:
            continue
        cx = int(np.mean(xs))
        cy = int(np.mean(ys))

        # 标签文本
        text = str(bid)
        font = cv2.FONT_HERSHEY_SIMPLEX
        font_scale = 0.9
        thickness = 2
        (tw, th), baseline = cv2.getTextSize(
            text, font, font_scale, thickness)

        # 背景框
        pad = 5
        x1 = cx - tw // 2 - pad
        y1 = cy - th // 2 - pad
        x2 = cx + tw // 2 + pad
        y2 = cy + th // 2 + pad
        cv2.rectangle(marked, (x1, y1), (x2, y2), color, -1)

        # ID 文字（白色）
        cv2.putText(marked, text,
                    (cx - tw // 2, cy + th // 2),
                    font, font_scale, (255, 255, 255), thickness,
                    cv2.LINE_AA)

    return marked


def draw_som_with_size_info(rgb_image, masks, ids, size_infos,
                            colors=None, opacity=0.35):
    """绘制 SoM 标注并附加尺寸信息（调试用）

    Args:
        rgb_image: BGR 图像
        masks: list of (H,W) uint8
        ids: list of box IDs
        size_infos: list of dict, 每个对应 size_estimator 的输出
        colors: 可选颜色列表
        opacity: 覆盖不透明度

    Returns:
        marked_image: BGR 图像
    """
    if colors is None:
        colors = SOM_COLORS

    marked = draw_som_marks(rgb_image, masks, ids, colors, opacity)

    # 在每个 ID 标签下方添加尺寸信息
    for idx, (mask, bid, info) in enumerate(zip(masks, ids, size_infos)):
        if info is None:
            continue
        color = colors[idx % len(colors)]

        ys, xs = np.where(mask > 0)
        if len(ys) == 0:
            continue
        cx = int(np.mean(xs))
        cy = int(np.mean(ys))

        # 尺寸信息文本
        sku_id = info.get('sku_id', '?')
        est_l = info.get('estimated_length', 0) * 100  # cm
        est_w = info.get('estimated_width', 0) * 100
        text = f'{sku_id} {est_l:.1f}x{est_w:.1f}cm'
        font = cv2.FONT_HERSHEY_SIMPLEX
        font_scale = 0.45
        thickness = 1
        (tw, th), _ = cv2.getTextSize(text, font, font_scale, thickness)

        # 在 ID 标签下方
        tx = cx - tw // 2
        ty = cy + 35
        cv2.rectangle(marked, (tx - 2, ty - th - 2),
                      (tx + tw + 2, ty + 2), (0, 0, 0), -1)
        cv2.putText(marked, text, (tx, ty),
                    font, font_scale, (255, 255, 255), thickness,
                    cv2.LINE_AA)

    return marked
