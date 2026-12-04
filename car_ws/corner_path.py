"""连接当前内沿的横向弯角与图像内参考路径；不输出轮速或物理轨迹。"""
from dataclasses import dataclass
from typing import Tuple

import cv2
import numpy as np


@dataclass(frozen=True)
class CornerReference:
    direction: str
    boundary: Tuple[Tuple[float, float], ...]
    path: Tuple[Tuple[float, float], ...] = ()
    valid: bool = False
    reason: str = "exit_not_confirmed"


def _trace(mask, seed, side, config):
    """沿种子所在黑带朝前爬内沿；在图像侧边结束，不跨接独立横线。"""
    h, w = mask.shape
    top, bottom = round(config.scan_top_ratio*(h-1)), round(config.scan_bottom_ratio*(h-1))
    # 阈值/JPEG会把实际相接的胶带接头切出1～2像素裂缝。
    # 只在轮廓搜索中闭合这种小裂缝，不跨长缺口；路径仍检查原始mask。
    kernel_size = max(1, round(h*0.006)) | 1
    roi = cv2.morphologyEx(mask[top:bottom+1], cv2.MORPH_CLOSE,
                          np.ones((kernel_size, kernel_size), np.uint8))
    contours, _ = cv2.findContours(roi, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    target = np.array([seed[-1][0], seed[-1][1]-top])
    candidates = []
    for contour in contours:
        points = contour[:, 0, :].astype(float)
        distances = np.linalg.norm(points-target, axis=1)
        index = int(np.argmin(distances))
        if distances[index] <= max(5, h*config.strip_height_ratio):
            candidates.append((distances[index], points, index))
    if not candidates:
        return None
    _, points, index = min(candidates, key=lambda p: p[0])
    n = len(points)
    # 接着向画面上方走，避免转到黑带外沿或向后绕一圈。
    probe = min(12, max(1, n//8))
    delta = min((-1, 1), key=lambda d: points[(index+d*probe) % n, 1])
    if points[(index+delta*probe) % n, 1] >= points[index, 1]-1:
        return None
    chain = list(seed)
    reached_side = False
    for k in range(1, n):
        x, y = points[(index+delta*k) % n]
        y += top
        chain.append((float(x), float(y)))
        if x <= 1 or x >= w-2:
            reached_side = True
            break
        if y <= top+1 or y >= bottom-1:
            break
    if not reached_side:
        return None
    simplified = cv2.approxPolyDP(np.array(chain, np.float32).reshape(-1, 1, 2),
                                 max(2, w*0.008), False)[:, 0]
    if len(simplified) < 3:
        return None
    # 横向出口必须有足够长度，且与近处入弯边界有明显高度差。
    a, b = simplified[-2:]
    dx, dy = b-a
    if abs(dx) < w*0.25 or abs(dy) > abs(dx)*0.35:
        return None
    if seed[0][1]-a[1] < h*0.12:
        return None
    direction = "right" if dx > 0 else "left"
    # 左边界的内侧在行进方向右侧；右边界反之。
    # 只接受道路朝向相符的外弯边界，排除黑带另一面的假出口。
    if (side, direction) not in (("left", "right"), ("right", "left")):
        return None
    return direction, tuple(chain), a, b


def find_corner_reference(mask, seeds, config):
    """返回保守的图像参考线。方向冲突、碰黑边、出口被挡时不提供可用路径。"""
    h, w = mask.shape
    found = []
    for side, seed in seeds:
        if len(seed) >= config.min_band_samples:
            result = _trace(mask, seed, side, config)
            if result is not None:
                found.append(result)
    if not found:
        return None
    if len({p[0] for p in found}) > 1:
        return CornerReference("unknown", (), reason="ambiguous_horizontal_boundary")
    direction, boundary, a, b = max(found, key=lambda p: abs(p[3][0]-p[2][0]))
    clearance = w*config.corner_path_clearance_ratio
    start = np.array([w*config.optical_center_ratio, (h-1)*config.scan_bottom_ratio])
    end_x = w-1-clearance if direction == "right" else clearance
    if (end_x-start[0])*(1 if direction == "right" else -1) <= w*0.1:
        return CornerReference(direction, boundary, reason="insufficient_turn_space")
    wall_y = float(a[1]+(end_x-a[0])*(b[1]-a[1])/(b[0]-a[0]))
    end = np.array([end_x, wall_y+clearance])
    if not 0 <= end[1] < start[1]-h*0.08:
        return CornerReference(direction, boundary, reason="corner_too_close")
    control1 = np.array([start[0], end[1]])
    control2 = np.array([(start[0]+end_x)/2, end[1]])
    t = np.linspace(0, 1, max(w, h))[:, None]
    path = (1-t)**3*start+3*(1-t)**2*t*control1+3*(1-t)*t*t*control2+t**3*end
    pixels = np.rint(path).astype(int)
    if np.any(pixels[:, 0] < 0) or np.any(pixels[:, 0] >= w) or np.any(pixels[:, 1] < 0) or np.any(pixels[:, 1] >= h):
        return CornerReference(direction, boundary, reason="path_outside_image")
    # 对整条曲线稠密检查，并留出像素间隙；不是实车车宽/碰撞包络。
    distance = cv2.distanceTransform(255-mask, cv2.DIST_L2, 3)
    if float(distance[pixels[:, 1], pixels[:, 0]].min()) < max(3, clearance*0.25):
        return CornerReference(direction, boundary, reason="reference_path_blocked")
    sampled = tuple((float(x), float(y)) for x, y in path[::8])+(tuple(map(float, path[-1])),)
    return CornerReference(direction, boundary, sampled, True, "image_reference_only")
