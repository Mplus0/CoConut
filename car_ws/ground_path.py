"""地面内沿的双边中点/单边法向偏移；右/前坐标，单位mm。

内参/车身包络未标定时仅供视觉验收，不输出运动指令。
"""
from dataclasses import dataclass, fields
import math
from typing import Mapping, Optional, Tuple

import cv2
import numpy as np


@dataclass(frozen=True)
class GroundConfig:
    enabled: bool = False
    camera_height_mm: float = 200.0
    pitch_down_deg: float = 60.0
    horizontal_fov_deg: float = 70.0
    reference_width: int = 640
    reference_height: int = 480
    fx: Optional[float] = None
    fy: Optional[float] = None
    cx: Optional[float] = None
    cy: Optional[float] = None
    grid_mm: float = 4.0
    half_width_mm: float = 500.0
    forward_mm: float = 800.0
    lane_width_mm: float = 350.0  # 白路面净宽：450外宽 - 2*50黑带
    black_line_width_mm: float = 50.0  # 实测尺寸记录，不自动拟合内参
    single_side_offset_mm: Optional[float] = None  # 默认半净宽
    use_black_line_width_scale: bool = False
    boundary_clearance_mm: float = 25.0
    max_path_mm: float = 600.0
    min_path_mm: float = 40.0

    def __post_init__(self):
        if type(self.enabled) is not bool or type(self.use_black_line_width_scale) is not bool:
            raise ValueError("ground.enabled须为布尔值")
        for f in fields(self):
            value = getattr(self, f.name)
            if f.name in ("enabled", "use_black_line_width_scale", "fx", "fy", "cx", "cy", "single_side_offset_mm"):
                continue
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
                raise ValueError("ground."+f.name+"须为正有限数")
        if not 5 <= self.pitch_down_deg <= 90 or not 20 <= self.horizontal_fov_deg <= 150:
            raise ValueError("俯视角须5～90度，水平视场角须20～150度")
        if (self.fx is None) != (self.fy is None):
            raise ValueError("fx/fy必须同时提供")
        for name in ("fx", "fy", "cx", "cy"):
            value = getattr(self, name)
            if value is not None and (isinstance(value, bool) or not isinstance(value, (int, float)) or
                                      not math.isfinite(value) or value < 0 or (name in ("fx", "fy") and value == 0)):
                raise ValueError("无效相机内参："+name)
        if self.boundary_clearance_mm >= self.lane_width_mm/2:
            raise ValueError("边界留白必须小于半车道宽")
        if self.single_side_offset_mm is not None and (not isinstance(self.single_side_offset_mm, (int, float)) or
                isinstance(self.single_side_offset_mm, bool) or not math.isfinite(self.single_side_offset_mm) or
                self.single_side_offset_mm <= 0):
            raise ValueError("单边偏移须为正有限数或null")
        if self.min_path_mm > self.max_path_mm or self.grid_mm > self.boundary_clearance_mm:
            raise ValueError("路径长度或栅格间距配置无效")
        if (2*self.half_width_mm/self.grid_mm)*(self.forward_mm/self.grid_mm) > 500000:
            raise ValueError("地面投影栅格过大")

    @classmethod
    def from_mapping(cls, config):
        section = config.get("ground", {}) if isinstance(config, Mapping) else {}
        if not isinstance(section, Mapping):
            raise ValueError("ground须为配置映射")
        section = {k: v for k, v in section.items() if k != "min_turn_radius_mm"}  # 忽略旧圆弧参数
        if set(section)-{f.name for f in fields(cls)}:
            raise ValueError("未知ground配置")
        return cls(**section)

    @property
    def approximate(self):
        return any(getattr(self, name) is None for name in ("fx", "fy", "cx", "cy"))


class GroundProjector:
    def __init__(self, config, width, height):
        self.config, self.width, self.height = config, width, height
        sx, sy = width/config.reference_width, height/config.reference_height
        focal = config.reference_width/(2*math.tan(math.radians(config.horizontal_fov_deg)/2))
        self.fx = (config.fx if config.fx is not None else focal)*sx
        self.fy = (config.fy if config.fy is not None else focal)*sy
        self.cx = (config.cx if config.cx is not None else (config.reference_width-1)/2)*sx
        self.cy = (config.cy if config.cy is not None else (config.reference_height-1)/2)*sy
        self.sin, self.cos = math.sin(math.radians(config.pitch_down_deg)), math.cos(math.radians(config.pitch_down_deg))

    def ground_to_image(self, points):
        p = np.asarray(points, dtype=float)
        x, y = p[..., 0], p[..., 1]
        depth = self.config.camera_height_mm*self.sin+y*self.cos
        u = self.fx*x/depth+self.cx
        v = self.fy*(self.config.camera_height_mm*self.cos-y*self.sin)/depth+self.cy
        return np.stack((u, v), axis=-1)

    def image_to_ground(self, points):
        p = np.asarray(points, dtype=float)
        x, y = (p[..., 0]-self.cx)/self.fx, (p[..., 1]-self.cy)/self.fy
        down = self.sin+y*self.cos
        valid = down > 1e-6
        safe = np.where(valid, down, np.nan)
        return np.stack((self.config.camera_height_mm*x/safe,
                         self.config.camera_height_mm*(self.cos-y*self.sin)/safe), axis=-1)


@dataclass(frozen=True)
class GroundReference:
    path_mm: Tuple[Tuple[float, float], ...] = ()
    image_path: Tuple[Tuple[float, float], ...] = ()
    direction: str = "unknown"
    valid: bool = False
    reason: str = "ground_path_unavailable"
    curvature_per_mm: Optional[float] = None
    boundary_mode: str = ""
    offset_mm: Optional[float] = None
    boundaries_mm: Tuple[Tuple[Tuple[float, float], ...], ...] = ()
    projected_offset_mm: Optional[float] = None
    offset_source: str = ""


def resample_line(points, spacing):
    p = np.asarray(points, dtype=float)
    if len(p) < 2:
        return p
    lengths = np.r_[0, np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))]
    keep = np.r_[True, np.diff(lengths) > 1e-6]
    p, lengths = p[keep], lengths[keep]
    if len(p) < 2:
        return p
    distances = np.r_[np.arange(0, lengths[-1], spacing), lengths[-1]]
    return np.c_[np.interp(distances, lengths, p[:, 0]), np.interp(distances, lengths, p[:, 1])]


def offset_boundary(points, distance, normal_sign):
    """逐段法向偏移，拐角用偏移线交点；尖角采用倒角避免长尖刺。"""
    p = np.asarray(points, dtype=float)
    if len(p) < 2:
        return p
    directions = np.diff(p, axis=0)
    directions /= np.maximum(np.linalg.norm(directions, axis=1)[:, None], 1e-9)
    normals = normal_sign*np.c_[-directions[:, 1], directions[:, 0]]
    result = [p[0]+distance*normals[0]]
    for i in range(1, len(p)-1):
        summed = normals[i-1]+normals[i]
        denominator = 1+float(np.dot(normals[i-1], normals[i]))
        miter = distance*summed/max(denominator, 1e-9)
        if denominator < 0.2 or np.linalg.norm(miter) > 2*distance:
            result.extend([p[i]+distance*normals[i-1], p[i]+distance*normals[i]])
        else:
            result.append(p[i]+miter)
    result.append(p[-1]+distance*normals[-1])
    return np.asarray(result)


def boundary_midpoints(left, right):
    """从左内沿朝道路内侧作法线，与右内沿相交后取中点。"""
    left, right = np.asarray(left, float), np.asarray(right, float)
    tangent = np.gradient(left, axis=0)
    tangent /= np.maximum(np.linalg.norm(tangent, axis=1)[:, None], 1e-9)
    normals = np.c_[tangent[:, 1], -tangent[:, 0]]
    starts, segments = right[:-1], np.diff(right, axis=0)
    result, widths = [], []
    for point, normal in zip(left, normals):
        delta = starts-point
        cross = normal[0]*segments[:, 1]-normal[1]*segments[:, 0]
        good = np.abs(cross) > 1e-8
        safe = np.where(good, cross, 1)
        t = (delta[:, 0]*segments[:, 1]-delta[:, 1]*segments[:, 0])/safe
        u = (delta[:, 0]*normal[1]-delta[:, 1]*normal[0])/safe
        hits = t[good & (t > 0) & (u >= 0) & (u <= 1)]
        if len(hits):
            width = float(hits.min())
            result.append(point+normal*width/2)
            widths.append(width)
        else:
            result.append([np.nan, np.nan])
            widths.append(np.nan)
    return np.asarray(result), np.asarray(widths)


class GroundPlanner:
    def __init__(self, config):
        self.config = config
        self._cache_key = None
        self.birdseye = None
        self.learned_half_width_mm = None

    def _preview(self, view):
        rows, cols = np.where(self.known)
        if len(rows):
            view = view[:min(len(view), int(rows.max())+4),
                        max(0, int(cols.min())-3):int(cols.max())+4]
        return cv2.flip(view, 0)

    def _prepare(self, shape, vision_config):
        h, w = shape
        c = self.config
        key = (shape, vision_config.scan_top_ratio, vision_config.scan_bottom_ratio)
        if key == self._cache_key:
            return
        self.learned_half_width_mm = None
        self.projector = GroundProjector(c, w, h)
        self.xs = np.arange(-c.half_width_mm, c.half_width_mm+c.grid_mm/2, c.grid_mm)
        self.ys = np.arange(0, c.forward_mm+c.grid_mm/2, c.grid_mm)
        xx, yy = np.meshgrid(self.xs, self.ys)
        uv = self.projector.ground_to_image(np.stack((xx, yy), axis=-1))
        self.map_x, self.map_y = uv[..., 0].astype(np.float32), uv[..., 1].astype(np.float32)
        self.known = ((self.map_x >= 1) & (self.map_x < w-1) &
                      (self.map_y >= vision_config.scan_top_ratio*(h-1)) &
                      (self.map_y <= vision_config.scan_bottom_ratio*(h-1)))
        self._cache_key = key

    def _chains(self, reachable, black):
        c = self.config
        contours, _ = cv2.findContours(reachable.astype(np.uint8)*255,
                                       cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        adjacent = cv2.dilate(black.astype(np.uint8), np.ones((3, 3), np.uint8)) > 0
        chains = []
        for contour in contours:
            pixels = contour[:, 0]
            active = adjacent[pixels[:, 1], pixels[:, 0]]
            if not active.any() or active.all():
                continue
            starts = np.flatnonzero(active & ~np.roll(active, 1))
            for start in starts:
                indices = []
                for offset in range(len(pixels)):
                    index = (int(start)+offset) % len(pixels)
                    if not active[index]:
                        break
                    indices.append(index)
                if len(indices) < 5:
                    continue
                q = pixels[indices]
                points = np.c_[self.xs[q[:, 0]], self.ys[q[:, 1]]]
                if points[-1, 1] < points[0, 1]:
                    points = points[::-1]
                length = float(np.linalg.norm(np.diff(points, axis=0), axis=1).sum())
                if length < c.min_path_mm:
                    continue
                poly = cv2.approxPolyDP(points.astype(np.float32).reshape(-1, 1, 2),
                                       c.grid_mm*1.2, False)[:, 0].astype(float)
                if len(poly) < 2:
                    continue
                # 胶带在视野内断开时，轮廓会绕过端头返回外沿；不把返回段当道路。
                first_turn = 0.0
                for i in range(1, len(poly)-1):
                    before, after = poly[i]-poly[i-1], poly[i+1]-poly[i]
                    cosine = np.dot(before, after)/max(np.linalg.norm(before)*np.linalg.norm(after), 1e-9)
                    cross = before[0]*after[1]-before[1]*after[0]
                    angle = math.atan2(cross, np.dot(before, after))
                    if cosine < -0.5 or (first_turn*angle < 0 and abs(angle) > math.pi/2):
                        poly = poly[:i+1]
                        break
                    if first_turn == 0 and abs(angle) > math.radians(35):
                        first_turn = angle
                if len(poly) < 2:
                    continue
                direction = poly[1]-poly[0]
                direction /= max(np.linalg.norm(direction), 1e-9)
                if direction[1] < 0.35:
                    continue  # 单独横线不能决定左右出口
                normal = np.array([-direction[1], direction[0]])
                middle = (poly[0]+poly[1])/2
                scores = []
                for sign in (-1, 1):
                    probe = middle+normal*sign*c.grid_mm*2
                    col = int(round((probe[0]-self.xs[0])/c.grid_mm))
                    row = int(round(probe[1]/c.grid_mm))
                    inside = 0 <= row < len(self.ys) and 0 <= col < len(self.xs)
                    scores.append((int(inside and reachable[row, col]), -np.linalg.norm(probe), sign))
                sign = max(scores)[2]
                inward = normal*sign
                side = 'left' if inward[0] > 0 else 'right'
                chains.append((side, poly, sign, length))
        return chains

    def _tape_scale(self, poly, sign, black):
        """横穿可见黑带测宽；已知黑带50mm作为局部比例尺，不推断焦距。"""
        c = self.config
        points = resample_line(poly, c.grid_mm*3)
        widths = []
        for i in range(1, len(points)-1):
            tangent = points[i+1]-points[i-1]
            tangent /= max(np.linalg.norm(tangent), 1e-9)
            outward = -sign*np.array([-tangent[1], tangent[0]])
            step = c.grid_mm/2
            probes = points[i]+np.arange(0, c.black_line_width_mm*2, step)[:, None]*outward
            col = np.rint((probes[:, 0]-self.xs[0])/c.grid_mm).astype(int)
            row = np.rint(probes[:, 1]/c.grid_mm).astype(int)
            inside = (col >= 0) & (col < len(self.xs)) & (row >= 0) & (row < len(self.ys))
            ci, ri = np.clip(col, 0, len(self.xs)-1), np.clip(row, 0, len(self.ys)-1)
            observed = inside & self.known[ri, ci]
            hits = np.flatnonzero(observed & black[ri, ci])
            if not len(hits) or hits[0]*step > c.grid_mm*2:
                continue
            start = int(hits[0])
            end = start
            while end < len(col) and observed[end] and black[ri[end], ci[end]]:
                end += 1
            if end < len(col) and observed[end] and c.grid_mm*2 <= (end-start)*step < c.black_line_width_mm*2:
                widths.append((end-start)*step)
        return float(np.median(widths))/c.black_line_width_mm if len(widths) >= 3 else None

    def _visible_part(self, path, reachable, distance, mask):
        c = self.config
        cols = np.rint((path[:, 0]-self.xs[0])/c.grid_mm).astype(int)
        rows = np.rint(path[:, 1]/c.grid_mm).astype(int)
        inside = (cols >= 0) & (cols < len(self.xs)) & (rows >= 0) & (rows < len(self.ys))
        ci, ri = np.clip(cols, 0, len(self.xs)-1), np.clip(rows, 0, len(self.ys)-1)
        good = inside & reachable[ri, ci] & (distance[ri, ci] >= c.boundary_clearance_mm)
        uv = self.projector.ground_to_image(path)
        pixels = np.rint(uv).astype(int)
        h, w = mask.shape
        image_inside = (pixels[:, 0] >= 0) & (pixels[:, 0] < w) & (pixels[:, 1] >= 0) & (pixels[:, 1] < h)
        pi = np.c_[np.clip(pixels[:, 0], 0, w-1), np.clip(pixels[:, 1], 0, h-1)]
        good &= image_inside & (mask[pi[:, 1], pi[:, 0]] == 0)
        parts = []
        for chunk in np.split(np.flatnonzero(good), np.flatnonzero(np.diff(np.flatnonzero(good)) > 1)+1):
            if len(chunk) < 2:
                continue
            segment = path[chunk]
            length = float(np.linalg.norm(np.diff(segment, axis=0), axis=1).sum())
            if length < c.min_path_mm:
                continue
            drawn = np.zeros_like(mask)
            cv2.polylines(drawn, [pixels[chunk]], False, 255, 1)
            if np.any((drawn > 0) & (mask > 0)):
                continue
            delta = segment[-1]-segment[0]
            if delta[1] < -c.grid_mm*2 and abs(delta[0]) < abs(delta[1])*2:
                continue
            parts.append((length, segment, uv[chunk], len(chunk) < len(path)))
        return max(parts, key=lambda q: q[0]) if parts else None

    def plan(self, mask, vision_config):
        self._prepare(mask.shape, vision_config)
        c = self.config
        projected = cv2.remap(mask, self.map_x, self.map_y, cv2.INTER_NEAREST,
                              borderMode=cv2.BORDER_CONSTANT, borderValue=0)
        black = self.known & (projected > 0)
        black = (cv2.morphologyEx(black.astype(np.uint8), cv2.MORPH_CLOSE,
                                  np.ones((3, 3), np.uint8)) > 0) & self.known
        free = self.known & ~black
        view = np.full((*free.shape, 3), 70, np.uint8)
        view[self.known], view[black] = 235, 0
        self.birdseye = self._preview(view)
        center = int(np.argmin(np.abs(self.xs)))
        rows = np.flatnonzero(self.known[:, center])
        if not len(rows):
            return GroundReference(reason='no_visible_ground_at_center')
        start_row = int(rows[0])
        if not free[start_row, center]:
            return GroundReference(reason='ground_start_blocked')
        if np.count_nonzero(black) < 8:
            return GroundReference(reason='no_observed_boundary')
        _, labels = cv2.connectedComponents(free.astype(np.uint8), connectivity=4)
        reachable = labels == labels[start_row, center]
        distance = cv2.distanceTransform((~black).astype(np.uint8)*255, cv2.DIST_L2, 3)*c.grid_mm
        chains = self._chains(reachable, black)
        left = sorted([q for q in chains if q[0] == 'left'], key=lambda q: q[3], reverse=True)
        right = sorted([q for q in chains if q[0] == 'right'], key=lambda q: q[3], reverse=True)
        if not left and not right:
            return GroundReference(reason='no_continuous_side_boundary')
        paired = None
        if left and right:
            base = resample_line(left[0][1], c.grid_mm)
            midpoint, widths = boundary_midpoints(base, right[0][1])
            valid = np.isfinite(widths) & (widths > 2*c.boundary_clearance_mm) & (widths < 2*c.lane_width_mm)
            if np.count_nonzero(valid) >= 3:
                median = float(np.median(widths[valid]))
                valid &= np.abs(widths-median) <= median*0.35
                if np.count_nonzero(valid) >= 3:
                    self.learned_half_width_mm = float(np.median(widths[valid]))/2
                    paired = (base, midpoint, valid)
        if paired is not None:
            base, midpoint, paired_valid = paired
            # 直接保留连续成对观测的中点，不跨接长缺口。
            # 不跨接成对观测中的长缺口。
            groups = np.split(np.flatnonzero(paired_valid), np.flatnonzero(np.diff(np.flatnonzero(paired_valid)) > 1)+1)
            group = max(groups, key=len)
            path = midpoint[group]
            mode, used_offset = 'dual_midpoint', self.learned_half_width_mm
            projected_offset, source = used_offset, 'measured_dual_width'
            chosen = [left[0][1], right[0][1]]
        else:
            selected = max(left+right, key=lambda q: q[3])
            used_offset = (c.single_side_offset_mm if c.single_side_offset_mm is not None else
                           self.learned_half_width_mm if self.learned_half_width_mm is not None else c.lane_width_mm/2)
            projected_offset, source = used_offset, 'configured_half_width'
            if c.single_side_offset_mm is None and self.learned_half_width_mm is not None:
                source = 'measured_dual_width'
            elif c.use_black_line_width_scale:
                scale = self._tape_scale(selected[1], selected[2], black)
                if scale is not None:
                    projected_offset, source = used_offset*scale, 'black_tape_width_ratio'
            path = offset_boundary(selected[1], projected_offset, selected[2])
            mode = 'single_'+selected[0]+'_offset'
            chosen = [selected[1]]
        boundaries = tuple(tuple((float(x), float(y)) for x, y in q) for q in chosen)
        if len(path) < 2:
            return GroundReference(reason='insufficient_paired_boundary', boundary_mode=mode,
                                   offset_mm=used_offset, boundaries_mm=boundaries,
                                   projected_offset_mm=projected_offset, offset_source=source)
        # 轻度切角平滑，不搜索圆弧、不把轨迹拉回预设车头方向。
        for _ in range(2):
            first = .75*path[:-1]+.25*path[1:]
            second = .25*path[:-1]+.75*path[1:]
            path = np.vstack((path[:1], np.stack((first, second), axis=1).reshape(-1, 2), path[-1:]))
        path = resample_line(path, c.grid_mm/2)
        cumulative = np.r_[0, np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))]
        path = path[cumulative <= c.max_path_mm]
        part = self._visible_part(path, reachable, distance, mask)
        if part is None:
            return GroundReference(reason='offset_outside_visible_road', boundary_mode=mode,
                                   offset_mm=used_offset, boundaries_mm=boundaries,
                                   projected_offset_mm=projected_offset, offset_source=source)
        _, path, uv, partial = part
        delta = path[-1]-path[0]
        angle = math.atan2(delta[0], max(delta[1], 1e-9))
        direction = 'straight' if abs(angle) < math.radians(20) else 'right' if angle > 0 else 'left'
        rows = np.rint(path[:, 1]/c.grid_mm).astype(int)
        cols = np.rint((path[:, 0]-self.xs[0])/c.grid_mm).astype(int)
        for boundary in chosen:
            pixels = np.c_[(boundary[:, 0]-self.xs[0])/c.grid_mm, boundary[:, 1]/c.grid_mm]
            cv2.polylines(view, [np.rint(pixels).astype(np.int32)], False, (255, 0, 255), 1)
        cv2.polylines(view, [np.c_[cols, rows].astype(np.int32)], False, (255, 255, 0), 1)
        self.birdseye = self._preview(view)
        reason = 'boundary_offset_partial_view' if partial else 'boundary_midpoint' if paired is not None else 'boundary_normal_offset'
        return GroundReference(tuple((float(x), float(y)) for x, y in path),
                               tuple((float(x), float(y)) for x, y in uv), direction, True, reason,
                               None, mode, used_offset, boundaries, projected_offset, source)
