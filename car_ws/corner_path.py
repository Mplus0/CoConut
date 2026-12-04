"""少量预计算轨迹及横线证据；不根据误差符号猜测出口方向。"""
import math
import cv2
import numpy as np


def candidate_paths(config):
    """相对起点，初始朝前；采样间距小于半栅格，左右完全对称。"""
    paths = []
    for length in (200., 350., 500.):
        if length <= config.max_path_mm:
            y = np.linspace(0, length, int(length/(config.grid_mm/2))+2)
            paths.append(('straight', np.c_[np.zeros_like(y), y]))
    for radius in (120., 180., 260.):
        for angle in (60., 90., 120.):
            length = radius*math.radians(angle)
            if length > config.max_path_mm:
                continue
            t = np.linspace(0, math.radians(angle), int(length/(config.grid_mm/2))+2)
            for sign, direction in ((-1, 'left'), (1, 'right')):
                paths.append((direction, np.c_[sign*radius*(1-np.cos(t)), radius*np.sin(t)]))
    return tuple(paths)


def transverse_evidence(mask, centers, widths, top, bottom):
    """横向连续黑带是阻挡；车道内部多个分离短段只标终点候选。"""
    h, w = mask.shape
    blocked_rows, dashed_rows = 0, 0
    for y in range(max(0, top), min(h, bottom+1)):
        center, width = centers[y], widths[y]
        a, b = max(0, round(center-width*.38)), min(w, round(center+width*.38))
        row = mask[y, a:b] > 0
        if len(row) < 12:
            continue
        changes = np.diff(np.r_[False, row, False].astype(np.int8))
        starts, ends = np.flatnonzero(changes == 1), np.flatnonzero(changes == -1)
        lengths = ends-starts
        meaningful = lengths >= max(2, width*.025)
        if np.count_nonzero(meaningful) >= 3 and .15 < row.mean() < .85:
            dashed_rows += 1
        if len(lengths) and lengths.max() >= width*.55 and mask[y, int(np.clip(center, 0, w-1))]:
            blocked_rows += 1
    return blocked_rows >= 2, dashed_rows >= 2


def clear_image_path(mask, path):
    """整条折线检查原始黑区；采样点之间也不能跨线。"""
    if len(path) < 2 or not np.isfinite(path).all():
        return False
    h, w = mask.shape
    p = np.rint(path).astype(np.int32)
    if (p[:, 0] < 0).any() or (p[:, 0] >= w).any() or (p[:, 1] < 0).any() or (p[:, 1] >= h).any():
        return False
    drawn = np.zeros_like(mask)
    cv2.polylines(drawn, [p], False, 255, 1)
    return not np.any((drawn > 0) & (mask > 0))
