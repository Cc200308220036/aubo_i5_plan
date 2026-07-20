"""
尺寸估计与 SKU 匹配模块（Step 2）

功能：
1. 对 heightmap 空间的 mask 用 cv2.minAreaRect() 获取最小外接矩形
2. 将像素尺寸换算为物理尺寸（米）— heightmap 已是世界坐标投影，直接乘分辨率
3. 与 SKU_CATALOG 匹配（容差 ±15mm），获取精确长宽和 SKU ID

设计依据：
  heightmap 分辨率 HEIGHTMAP_RES=0.002m（2mm/像素）
  heightmap 直接由 world 坐标点云投影而来，无需深度+内参换算
  minAreaRect 在 heightmap 空间的像素尺寸 × 0.002 = 物理尺寸（米）
"""
import cv2
import numpy as np

from aubo_palletizing.pallet_positions import (
    SKU_CATALOG, SIZE_MATCH_TOLERANCE,
)


def estimate_size_from_heightmap(mask, heightmap_res=0.002):
    """从 heightmap mask 估计物理尺寸

    Args:
        mask: heightmap 空间的二值 mask (uint8), shape=(y_bins, x_bins)
        heightmap_res: heightmap 分辨率（米/像素）

    Returns:
        dict: {
            'length': float,       # 长边（米）
            'width': float,        # 短边（米）
            'angle': float,        # minAreaRect 角度（度）
            'pixel_length': float, # 长边像素数
            'pixel_width': float,  # 短边像素数
        } 或 None（mask 太小）
    """
    ys, xs = np.where(mask > 0)
    if len(ys) < 5:
        return None

    points = np.column_stack([xs, ys]).astype(np.float32)

    # minAreaRect 返回 ((cx, cy), (w, h), angle)
    rect = cv2.minAreaRect(points)
    (cx, cy), (w, h), angle = rect

    # 长边和短边（像素）
    pixel_length = max(w, h)
    pixel_width = min(w, h)

    # 转换为物理尺寸（heightmap 已是世界坐标投影，直接乘分辨率）
    length = pixel_length * heightmap_res
    width = pixel_width * heightmap_res

    return {
        'length': float(length),
        'width': float(width),
        'angle': float(angle),
        'pixel_length': float(pixel_length),
        'pixel_width': float(pixel_width),
    }


def match_sku(length, width, tolerance=SIZE_MATCH_TOLERANCE):
    """将估计尺寸与 SKU_CATALOG 匹配

    匹配策略：长宽可互换（旋转 90°），取总误差最小的 SKU
    判定阈值：总误差 <= 2 * tolerance（长宽各允许 tolerance 误差）

    Args:
        length: 估计长边（米）
        width: 估计短边（米）
        tolerance: 单边允许误差（米）

    Returns:
        tuple: (sku_id, sku_info, total_error) 或 (None, None, float('inf'))
    """
    best_sku = None
    best_info = None
    best_error = float('inf')

    for sku_id, sku in SKU_CATALOG.items():
        sku_l = sku['length']
        sku_w = sku['width']

        # 正向匹配 (length↔length, width↔width)
        err1 = abs(length - sku_l) + abs(width - sku_w)
        # 旋转 90° 匹配 (length↔width, width↔length)
        err2 = abs(length - sku_w) + abs(width - sku_l)

        err = min(err1, err2)
        if err < best_error:
            best_error = err
            best_sku = sku_id
            best_info = sku

    # 检查是否在容差范围内
    if best_error > tolerance * 2:
        return None, None, best_error

    return best_sku, best_info, best_error


def estimate_and_match(mask, heightmap_res=0.002,
                       tolerance=SIZE_MATCH_TOLERANCE):
    """一站式：尺寸估计 + SKU 匹配

    Args:
        mask: heightmap 空间的二值 mask (uint8)
        heightmap_res: heightmap 分辨率（米/像素）
        tolerance: 单边允许误差（米）

    Returns:
        dict: {
            'estimated_length': float,   # 估计长边
            'estimated_width': float,    # 估计短边
            'angle': float,              # minAreaRect 角度
            'sku_id': str or None,       # 匹配的 SKU ID
            'sku_length': float or None, # SKU 精确长边
            'sku_width': float or None,  # SKU 精确短边
            'height': float or None,     # SKU 高度
            'match_error': float,        # 匹配总误差（米）
        } 或 None（mask 太小）
    """
    est = estimate_size_from_heightmap(mask, heightmap_res)
    if est is None:
        return None

    sku_id, sku_info, err = match_sku(
        est['length'], est['width'], tolerance)

    result = {
        'estimated_length': est['length'],
        'estimated_width': est['width'],
        'angle': est['angle'],
        'sku_id': sku_id,
        'match_error': err,
    }

    if sku_info is not None:
        result['sku_length'] = sku_info['length']
        result['sku_width'] = sku_info['width']
        result['height'] = sku_info['height']
    else:
        result['sku_length'] = None
        result['sku_width'] = None
        result['height'] = None

    return result
