"""按需地面候选规划：已知可通行连通区域、距离变换与候选轨迹；右/前坐标，单位mm。

内参/车身包络未标定时仅供视觉验收，不输出运动指令。
"""
from dataclasses import dataclass, fields
import math
from typing import Mapping, Optional, Tuple

import cv2
import numpy as np


@dataclass(frozen=True)
class GroundConfig:
    enabled: bool = True
    camera_height_mm: float = 200.0
    pitch_down_deg: float = 40.0
    horizontal_fov_deg: float = 70.0
    reference_width: int = 640
    reference_height: int = 480
    fx: Optional[float] = None
    fy: Optional[float] = None
    cx: Optional[float] = None
    cy: Optional[float] = None
    grid_mm: float = 8.0
    half_width_mm: float = 500.0
    forward_mm: float = 800.0
    lane_width_mm: float = 350.0  # 白路面净宽：450外宽 - 2*50黑带
    black_line_width_mm: float = 50.0  # 实测尺寸记录，不自动拟合内参
    boundary_clearance_mm: float = 25.0
    max_path_mm: float = 600.0
    min_path_mm: float = 40.0

    def __post_init__(self):
        if type(self.enabled) is not bool:
            raise ValueError("ground.enabled须为布尔值")
        for f in fields(self):
            value = getattr(self, f.name)
            if f.name in ("enabled", "fx", "fy", "cx", "cy"):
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
        if self.min_path_mm > self.max_path_mm or self.grid_mm > self.boundary_clearance_mm:
            raise ValueError("路径长度或栅格间距配置无效")
        if (2*self.half_width_mm/self.grid_mm)*(self.forward_mm/self.grid_mm) > 500000:
            raise ValueError("地面投影栅格过大")

    @classmethod
    def from_mapping(cls, config):
        section = config.get("ground", {}) if isinstance(config, Mapping) else {}
        if not isinstance(section, Mapping):
            raise ValueError("ground须为配置映射")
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
    phase: str = "entry"
    confidence: float = 0.0
    length_mm: float = 0.0
    truncated: bool = False
    evidence_direction: str = ""
    heading_deg: float = 0.0



def robust_curve(points, weights=None):
    """以地面前向距离为自变量的低阶拟合；当前帧中值与MAD剔除，不叠时域滤波。"""
    p = np.asarray(points, float)
    order = np.argsort(p[:, 1])
    p = p[order]
    weights = np.ones(len(p)) if weights is None else np.asarray(weights)[order]
    if len(p) < 2 or np.ptp(p[:, 1]) < 20:
        return None
    y0, scale = float(p[:, 1].mean()), max(50., float(np.ptp(p[:, 1])))
    t = (p[:, 1]-y0)/scale
    x = p[:, 0].copy()
    if len(p) >= 3:
        x = np.median(np.lib.stride_tricks.sliding_window_view(np.pad(x, 1, mode='edge'), 3), axis=1)
    degree = 2 if len(p) >= 5 and scale > 100 else 1
    keep = np.ones(len(p), bool)
    for _ in range(2):
        coeff = np.polyfit(t[keep], x[keep], min(degree, keep.sum()-1), w=weights[keep])
        residual = x-np.polyval(coeff, t)
        mad = np.median(np.abs(residual[keep]-np.median(residual[keep])))
        keep = np.abs(residual) <= max(12., mad*3.5)
        if keep.sum() < degree+1:
            return None
    rms = float(np.sqrt(np.mean((x[keep]-np.polyval(coeff, t[keep]))**2)))
    return coeff, y0, scale, p[keep], rms


def curve_value(curve, y, derivative=False):
    coeff, origin, scale = curve[:3]
    return np.polyval(np.polyder(coeff) if derivative else coeff, (np.asarray(y)-origin)/scale)/(scale if derivative else 1)


def fit_lane_reference(samples, projector, half_width, config):
    """稀疏边界先投影并估计局部切向，再作法向偏移；双边中点权重更高。"""
    curves, observed = {}, {}
    for side in ('left', 'right'):
        points = [(getattr(p, side+'_x'), p.y) for p in samples if getattr(p, side+'_observed')]
        if len(points) >= 2:
            observed[side] = projector.image_to_ground(points)
            curves[side] = robust_curve(observed[side])
    widths = []
    paired = [p for p in samples if p.mode == 'both']
    for p in paired:
        ends = projector.image_to_ground([[p.left_x, p.y], [p.right_x, p.y]])
        derivatives = [curve_value(q, ends[0, 1], True) for q in curves.values() if q is not None]
        slope = float(np.median(derivatives)) if derivatives else 0.
        width = (ends[1, 0]-ends[0, 0])/math.sqrt(1+slope*slope)
        if 80 < width < config.lane_width_mm*1.8:
            widths.append(float(width))
    measured = float(np.median(widths))/2 if len(widths) >= 2 else None
    offset = measured if measured is not None else half_width
    centers, weights = [], []
    for p in samples:
        if p.mode == 'both':
            ends = projector.image_to_ground([[p.left_x, p.y], [p.right_x, p.y]])
            centers.append(ends.mean(axis=0)); weights.append(2.)
        else:
            side = 'left' if p.left_observed else 'right'
            curve = curves.get(side)
            if curve is None:
                continue
            point = projector.image_to_ground([[getattr(p, side+'_x'), p.y]])[0]
            slope = float(curve_value(curve, point[1], True))
            normal = np.array([1., -slope])/math.sqrt(1+slope*slope)
            centers.append(point+normal*offset*(1 if side == 'left' else -1)); weights.append(.75)
    fit = robust_curve(centers, weights) if len(centers) >= 2 else None
    if fit is None or fit[-1] > 20:
        return dict(path=np.empty((0, 2)), measured_half_width=measured, heading=0., residual_mm=float('inf'))
    kept = fit[3]
    y = np.linspace(kept[:, 1].min(), kept[:, 1].max(), max(2, int(np.ptp(kept[:, 1])/3)+1))
    path = np.c_[curve_value(fit, y), y]
    slope = float(curve_value(fit, np.median(y[:max(2, len(y)//3)]), True))
    return dict(path=path, measured_half_width=measured, heading=math.atan(slope), residual_mm=fit[-1])


class GroundPlanner:
    def __init__(self, config):
        from corner_path import candidate_paths
        self.config = config
        self.candidates = candidate_paths(config)
        self._cache_key = None
        self.birdseye = None

    @property
    def birdseye(self):
        # 可视化按需生成，避免把预览绘制计入analyze算法耗时。
        if self._preview_state is None:
            return None
        if self._preview_image is None:
            free, path = self._preview_state
            view = np.full((*free.shape, 3), 70, np.uint8)
            view[self.known] = 0
            view[free] = 235
            if path is not None:
                cv2.polylines(view, [path.astype(np.int32)], False, (255, 255, 0), 1)
            self._preview_image = cv2.flip(view, 0)
        return self._preview_image

    @birdseye.setter
    def birdseye(self, value):
        if value is not None:
            raise ValueError('鸟瞰预览由当前规划结果生成')
        self._preview_state = self._preview_image = None

    def prepare(self, shape, vision_config):
        key = (shape, vision_config.planning_top_ratio, vision_config.planning_bottom_ratio)
        if key == self._cache_key:
            return
        h, w = shape
        c = self.config
        self.projector = GroundProjector(c, w, h)
        self.xs = np.arange(-c.half_width_mm, c.half_width_mm+c.grid_mm/2, c.grid_mm)
        self.ys = np.arange(0, c.forward_mm+c.grid_mm/2, c.grid_mm)
        xx, yy = np.meshgrid(self.xs, self.ys)
        uv = self.projector.ground_to_image(np.stack((xx, yy), axis=-1))
        self.map_x, self.map_y = uv[..., 0].astype(np.float32), uv[..., 1].astype(np.float32)
        self.known = ((self.map_x >= 1) & (self.map_x < w-1) &
                      (self.map_y >= vision_config.planning_top_ratio*(h-1)) &
                      (self.map_y <= vision_config.planning_bottom_ratio*(h-1)))
        self._cache_key = key

    def plan(self, mask, vision_config, anchor=None, blocked=False, locked='', heading=0.,
             direction_hint='', hint_confidence=0., fast_path=(), previous_path=(), previous_heading=None, entry_only=False):
        from corner_path import image_prefix, path_shape
        self.prepare(mask.shape, vision_config)
        c = self.config
        projected = cv2.remap(mask, self.map_x, self.map_y, cv2.INTER_NEAREST,
                              borderMode=cv2.BORDER_CONSTANT, borderValue=255)
        free = self.known & (projected == 0)
        distance = cv2.distanceTransform(np.pad(free.astype(np.uint8), 1), cv2.DIST_L2, 3)[1:-1, 1:-1]*c.grid_mm
        self._preview_state, self._preview_image = (free, None), None
        if np.count_nonzero(self.known & (projected > 0)) < 8:
            return GroundReference(reason='no_observed_boundary')
        if anchor is None:
            anchor = (mask.shape[1]*vision_config.optical_center_ratio,
                      (mask.shape[0]-1)*sum(vision_config.near_band)/2)
        start = self.projector.image_to_ground([anchor])[0]
        if not np.isfinite(start).all():
            return GroundReference(reason='start_outside_projection')
        col = int(round((start[0]-self.xs[0])/c.grid_mm)); row = int(round(start[1]/c.grid_mm))
        if not (0 <= row < len(self.ys) and 0 <= col < len(self.xs)) or not free[row, col]:
            return GroundReference(reason='ground_start_blocked_or_unknown')
        _, labels = cv2.connectedComponents(free.astype(np.uint8), connectivity=4)
        reachable = labels == labels[row, col]
        preferred = direction_hint if hint_confidence >= .6 else locked
        headings = [heading]
        if preferred and blocked:
            sign = 1 if preferred == 'right' else -1
            headings.extend([heading+sign*math.radians(a) for a in (30, 60)])
        candidates = []
        for basis in headings:
            rotation = np.array([[math.cos(basis), math.sin(basis)], [-math.sin(basis), math.cos(basis)]])
            candidates.extend((direction, relative@rotation.T+start) for direction, relative in self.candidates)
        if len(fast_path) >= 2 and np.linalg.norm(np.asarray(fast_path)[0]-start) < 15:
            candidates.append(('follow', np.asarray(fast_path)))
        previous_shape = path_shape(previous_path) if len(previous_path) >= 2 else None
        choices = []
        for direction, full_path in candidates:
            if preferred and direction in ('left', 'right') and direction != preferred:
                continue
            cols = np.rint((full_path[:, 0]-self.xs[0])/c.grid_mm).astype(int)
            rows = np.rint(full_path[:, 1]/c.grid_mm).astype(int)
            inside = (cols >= 0) & (cols < len(self.xs)) & (rows >= 0) & (rows < len(self.ys))
            ci, ri = np.clip(cols, 0, len(self.xs)-1), np.clip(rows, 0, len(self.ys)-1)
            good = inside & reachable[ri, ci] & (distance[ri, ci] >= c.boundary_clearance_mm)
            bad = np.flatnonzero(~good)
            n = int(bad[0]) if len(bad) else len(full_path)
            if n < 2:
                continue
            path = full_path[:n]
            uv = self.projector.ground_to_image(path)
            n = image_prefix(mask, uv)
            path, uv = path[:n], uv[:n]
            if len(path) < 2:
                continue
            length = float(np.linalg.norm(np.diff(path, axis=0), axis=1).sum())
            if length < c.min_path_mm:
                continue
            tangent = path[-1]-path[max(0, len(path)-6)]
            end_heading = math.atan2(tangent[0], tangent[1])
            bend = math.atan2(math.sin(end_heading-heading), math.cos(end_heading-heading))
            # 短前缀不能提供出口确认，只按长度、留白及历史局部方向评分。
            clearance = float(np.median(distance[ri[:n], ci[:n]]))
            score = min(length, 450.)+.25*min(clearance, c.lane_width_mm/2)
            if preferred:
                score += (55.*min(abs(bend)/.7, 1)) if direction == preferred else 0.
            else:
                score -= 80.*abs(bend)
            if direction == 'follow':
                score += 20.
            if previous_shape is not None:
                angle, curvature = path_shape(path)
                rotation_change = heading-previous_heading if previous_heading is not None else 0.
                difference = angle-previous_shape[0]-rotation_change
                angle_step = abs(math.atan2(math.sin(difference), math.cos(difference)))
                # 只在已验证的当前候选间软约束近段方向/曲率，不能保留已碰撞的旧路径。
                score -= min(80., angle_step*65.)+min(70., abs(curvature-previous_shape[1])*3000.)
            if len(previous_path) >= 2:
                previous = np.asarray(previous_path)
                overlap = (path[:, 1] >= previous[:, 1].min()) & (path[:, 1] <= previous[:, 1].max())
                if overlap.any() and np.all(np.diff(previous[:, 1]) > 0):
                    score -= .4*min(80., float(np.median(np.abs(path[overlap, 0]-np.interp(path[overlap, 1], previous[:, 1], previous[:, 0])))))
            choices.append((score, direction, path, uv, length, n < len(full_path), end_heading, abs(bend)))
        if not choices:
            return GroundReference(reason='no_observed_safe_prefix')
        entry = [q for q in choices if q[1] == 'follow']
        if entry_only and entry:
            chosen = max(entry, key=lambda q: q[0])
        elif not preferred:
            straight = [q for q in choices if q[1] in ('straight', 'follow')]
            if straight:
                chosen = max(straight, key=lambda q: q[0])
            else:
                sides = {q[1] for q in choices if q[7] > .4}
                if len(sides) > 1:
                    return GroundReference(reason='ambiguous_left_right_exit')
                chosen = max(choices, key=lambda q: q[0])
        else:
            chosen = max(choices, key=lambda q: q[0])
        _, kind, path, uv, length, truncated, end_heading, bend = chosen
        # 已知转向与当前可行轨迹分开：entry允许短段，turn必须有观测方向证据。
        phase = 'turn' if preferred and bend > math.radians(25) else 'entry' if blocked or preferred else 'recovery'
        direction = preferred if preferred else 'straight' if kind in ('straight', 'follow') else 'unknown'
        confidence = .75 if hint_confidence >= .6 else .65 if locked else .45 if blocked or truncated else .7
        if length < vision_config.reliable_length_mm:
            confidence = min(confidence, .45)
        # 最终栅格化检查包含样本之间的线段；未知区域与距离不足区域同样截断。
        grid_path = np.c_[(path[:, 0]-self.xs[0])/c.grid_mm, path[:, 1]/c.grid_mm]
        unsafe = ((~reachable) | (distance < c.boundary_clearance_mm)).astype(np.uint8)*255
        n = image_prefix(unsafe, grid_path)
        if n < len(path):
            path, uv, truncated = path[:n], uv[:n], True
            length = float(np.linalg.norm(np.diff(path, axis=0), axis=1).sum()) if len(path) >= 2 else 0.
            if length < c.min_path_mm:
                return GroundReference(reason='rasterized_prefix_too_short')
        cols = np.rint((path[:, 0]-self.xs[0])/c.grid_mm).astype(int)
        rows = np.rint(path[:, 1]/c.grid_mm).astype(int)
        self._preview_state = (free, np.c_[cols, rows])
        return GroundReference(path_mm=tuple(map(tuple, path.tolist())), image_path=tuple(map(tuple, uv.tolist())),
                               direction=direction, valid=True, reason='observed_prefix_'+phase if truncated else 'observed_candidate_'+phase,
                               boundary_mode='connected_free_space', phase=phase, confidence=confidence,
                               length_mm=length, truncated=truncated,
                               evidence_direction=direction_hint if hint_confidence >= .6 else '', heading_deg=math.degrees(end_heading))
