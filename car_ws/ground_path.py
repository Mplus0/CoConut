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


class GroundPlanner:
    def __init__(self, config):
        from corner_path import candidate_paths
        self.config = config
        self.candidates = candidate_paths(config)
        self._cache_key = None
        self.birdseye = None

    def prepare(self, shape, vision_config):
        key = (shape, vision_config.scan_top_ratio, vision_config.scan_bottom_ratio)
        if key == self._cache_key:
            return
        h, w = shape
        c = self.config
        self.projector = GroundProjector(c, w, h)
        self.xs = np.arange(-c.half_width_mm, c.half_width_mm+c.grid_mm/2, c.grid_mm)
        self.ys = np.arange(0, c.forward_mm+c.grid_mm/2, c.grid_mm)
        xx, yy = np.meshgrid(self.xs, self.ys)
        uv = self.projector.ground_to_image(np.stack((xx, yy), axis=-1))
        self.map_x = uv[..., 0].astype(np.float32)
        self.map_y = uv[..., 1].astype(np.float32)
        self.known = ((self.map_x >= 1) & (self.map_x < w-1) &
                      (self.map_y >= vision_config.scan_top_ratio*(h-1)) &
                      (self.map_y <= vision_config.scan_bottom_ratio*(h-1)))
        self._cache_key = key

    def plan(self, mask, vision_config, anchor=None, blocked=False, locked=''):
        from corner_path import clear_image_path
        self.prepare(mask.shape, vision_config)
        c = self.config
        projected = cv2.remap(mask, self.map_x, self.map_y, cv2.INTER_NEAREST,
                              borderMode=cv2.BORDER_CONSTANT, borderValue=255)
        # 保留原始黑区，不闭合虚线，不把视野外填成白色。
        free = self.known & (projected == 0)
        distance = cv2.distanceTransform(np.pad(free.astype(np.uint8), 1), cv2.DIST_L2, 3)[1:-1, 1:-1]*c.grid_mm
        view = np.full((*free.shape, 3), 70, np.uint8)
        view[self.known] = 0
        view[free] = 235
        self.birdseye = cv2.flip(view, 0)
        if np.count_nonzero(self.known & (projected > 0)) < 8:
            return GroundReference(reason='no_observed_boundary')
        if anchor is None:
            anchor = (mask.shape[1]*vision_config.optical_center_ratio,
                      (mask.shape[0]-1)*sum(vision_config.near_band)/2)
        start = self.projector.image_to_ground([anchor])[0]
        if not np.isfinite(start).all():
            return GroundReference(reason='start_outside_projection')
        col = int(round((start[0]-self.xs[0])/c.grid_mm))
        row = int(round(start[1]/c.grid_mm))
        if not (0 <= row < len(self.ys) and 0 <= col < len(self.xs)) or not free[row, col]:
            return GroundReference(reason='ground_start_blocked_or_unknown')
        _, labels = cv2.connectedComponents(free.astype(np.uint8), connectivity=4)
        reachable = labels == labels[row, col]
        choices = {}
        for direction, relative in self.candidates:
            if np.linalg.norm(np.diff(relative, axis=0), axis=1).sum() < c.min_path_mm:
                continue
            # 转弯必须实际到达入弯走廊侧面以外，不能在直道白区内画小弧就宣称出口。
            if direction != 'straight' and abs(relative[-1, 0]) < c.lane_width_mm/2:
                continue
            if blocked and direction == 'straight':
                continue
            path = relative+start
            cols = np.rint((path[:, 0]-self.xs[0])/c.grid_mm).astype(int)
            rows = np.rint(path[:, 1]/c.grid_mm).astype(int)
            if (cols < 0).any() or (cols >= len(self.xs)).any() or (rows < 0).any() or (rows >= len(self.ys)).any():
                continue
            if not reachable[rows, cols].all() or distance[rows, cols].min() < c.boundary_clearance_mm:
                continue
            # 栅格折线也稠密栅格化，防止对角穿黑线或未知边缘。
            drawn = np.zeros_like(projected)
            cv2.polylines(drawn, [np.c_[cols, rows].astype(np.int32)], False, 255, 1)
            if np.any((drawn > 0) & (~reachable | (distance < c.boundary_clearance_mm))):
                continue
            uv = self.projector.ground_to_image(path)
            if not clear_image_path(mask, uv):
                continue
            score = float(np.linalg.norm(np.diff(path, axis=0), axis=1).sum() + .5*np.median(distance[rows, cols]))
            if direction not in choices or score > choices[direction][0]:
                choices[direction] = (score, path, uv)
        # 转向锁只能防止反向翻转，不能把同时可行的两侧变成确定方向。
        if not blocked and 'straight' in choices and not locked:
            direction = 'straight'
        elif 'left' in choices and 'right' in choices:
            return GroundReference(reason='ambiguous_left_right_exit')
        elif choices:
            direction = max(choices, key=lambda d: choices[d][0])
        else:
            return GroundReference(reason='no_collision_free_candidate')
        if locked and direction != locked:
            return GroundReference(reason='locked_turn_not_observed')
        _, path, uv = choices[direction]
        cols = np.rint((path[:, 0]-self.xs[0])/c.grid_mm).astype(int)
        rows = np.rint(path[:, 1]/c.grid_mm).astype(int)
        cv2.polylines(view, [np.c_[cols, rows].astype(np.int32)], False, (255, 255, 0), 1)
        self.birdseye = cv2.flip(view, 0)
        # 验证用稠密轨迹，输出保留全部点，避免稀疏化后画线切过黑边。
        return GroundReference(path_mm=tuple(map(tuple, path.tolist())),
                               image_path=tuple(map(tuple, uv.tolist())), direction=direction,
                               valid=True, reason='observed_free_candidate', boundary_mode='connected_free_space')
