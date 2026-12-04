"""320×240采样循迹，按需鸟瞰急弯规划；输出仍为输入图像像素。"""
import math
import time
from dataclasses import dataclass, fields, replace
from typing import Mapping, Optional, Tuple
import cv2
import numpy as np
from corner_path import clear_image_path, transverse_evidence
from ground_path import GroundConfig, GroundPlanner, GroundProjector


@dataclass(frozen=True)
class VisionConfig:
    process_width: int = 320
    process_height: int = 240
    sample_rows: int = 12
    threshold: float = 60
    threshold_mode: str = "fixed"
    near_band: Tuple[float, float] = (0.55, 0.78)
    far_band: Tuple[float, float] = (0.30, 0.50)
    scan_top_ratio: float = 0.28
    scan_bottom_ratio: float = 0.94
    strip_height_ratio: float = 0.01
    strip_black_ratio: float = 0.4
    min_run_ratio: float = 0.006
    max_run_ratio: float = 0.20
    min_lane_ratio: float = 0.15
    max_lane_ratio: float = 0.98
    max_center_step_ratio: float = 0.12
    memory_ms: float = 250.0
    single_side_memory_ms: float = 2000.0
    min_band_samples: int = 2
    optical_center_ratio: float = 0.5
    confirm_frames: int = 2
    recovery_frames: int = 3
    lost_frames: int = 3

    def __post_init__(self):
        for name in ('process_width', 'process_height', 'sample_rows', 'min_band_samples',
                     'confirm_frames', 'recovery_frames', 'lost_frames'):
            value = getattr(self, name)
            if type(value) is not int or value < 1:
                raise ValueError(name+'须为正整数')
        if min(self.process_width, self.process_height) < 32 or not 8 <= self.sample_rows <= 16:
            raise ValueError('处理尺寸至少32，采样行须8～16')
        if self.threshold_mode not in ('fixed', 'otsu') or not 0 <= self.threshold <= 255:
            raise ValueError('无效二值化配置')
        for f in fields(self):
            v = getattr(self, f.name)
            if isinstance(v, (int, float)) and not math.isfinite(v):
                raise ValueError(f.name+'须为有限数')
            if f.name.endswith('_ratio') and not 0 < v < 1:
                raise ValueError(f.name+'须在0～1之间')
        for band in (self.near_band, self.far_band):
            if len(band) != 2 or not self.scan_top_ratio <= band[0] < band[1] <= self.scan_bottom_ratio:
                raise ValueError('近远区域须位于扫描范围内')
        if self.far_band[1] >= self.near_band[0] or self.min_lane_ratio >= self.max_lane_ratio:
            raise ValueError('区域或宽度范围无效')
        if self.memory_ms <= 0 or self.single_side_memory_ms <= 0:
            raise ValueError('记忆时间须为正数')

    @classmethod
    def from_mapping(cls, config):
        if isinstance(config, cls):
            return config
        if not isinstance(config, Mapping):
            raise ValueError('视觉配置须为映射或VisionConfig')
        section = config.get('vision', config)
        if not isinstance(section, Mapping) or set(section)-{f.name for f in fields(cls)}:
            raise ValueError('未知视觉配置')
        return cls(**section)

@dataclass(frozen=True)
class LaneSample:
    y: int
    left_x: float
    right_x: float
    center_x: float
    mode: str
    left_observed: bool = True
    right_observed: bool = True


@dataclass(frozen=True)
class BoundarySample:
    y: int
    x: float
    side: str


@dataclass(frozen=True)
class VisionResult:
    valid: bool = False
    near_error_px: float = 0.0
    far_error_px: float = 0.0
    corner: bool = False
    finish_candidate: bool = False
    near_valid: bool = False
    far_valid: bool = False
    confidence: float = 0.0
    mode: str = "lost"
    reason: str = "near_boundary_missing"
    samples: Tuple[LaneSample, ...] = ()  # 下→上，完整中线点列
    direction_error_px: float = 0.0       # 远偏差−近偏差，只有两区域有效时可用
    both_count: int = 0
    inferred_count: int = 0
    boundary_valid: bool = False       # 看见单边，不等于中线可用
    single_side: str = ""
    boundary_samples: Tuple[BoundarySample, ...] = ()
    boundary_direction_px: Optional[float] = None  # 可见边界远区−近区；不是中线趋势
    width_age_ms: Optional[float] = None
    turn_direction: str = ""
    turn_boundary: Tuple[Tuple[float, float], ...] = ()
    reference_path: Tuple[Tuple[float, float], ...] = ()
    reference_path_valid: bool = False  # 仅图像内候选，不代表可直接控车
    path_reason: str = ""
    ground_enabled: bool = False
    ground_geometry_approximate: bool = True
    ground_path_mm: Tuple[Tuple[float, float], ...] = ()
    ground_curvature_per_mm: Optional[float] = None
    ground_boundary_mode: str = ""
    ground_offset_mm: Optional[float] = None
    ground_boundaries_image: Tuple[Tuple[Tuple[float, float], ...], ...] = ()


def preprocess(frame, config):
    """黑色为255；供工具显示时保持传入尺寸，算法先缩图再调用。"""
    c = VisionConfig.from_mapping(config)
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame
    gray = cv2.GaussianBlur(gray, (3, 3), 0)
    kind = cv2.THRESH_BINARY_INV | (cv2.THRESH_OTSU if c.threshold_mode == 'otsu' else 0)
    return cv2.threshold(gray, c.threshold, 255, kind)[1]


class LaneTracker:
    def __init__(self, config=None):
        self.config = VisionConfig() if config is None else VisionConfig.from_mapping(config)
        self.ground_config = GroundConfig.from_mapping(config)
        self.reset()

    def reset(self):
        self._history, self._widths = {}, {}
        self._shape = self._last_time = None
        self._mode = 'lost'
        self._pending = self._locked = ''
        self._confirm = self._good = self._missing = 0
        self._projector = None
        self.ground_planner = GroundPlanner(self.ground_config) if self.ground_config.enabled else None

    def _runs(self, mask, y):
        c = self.config
        half = max(1, round(mask.shape[0]*c.strip_height_ratio/2))
        row = (mask[max(0, y-half):y+half+1] > 0).mean(axis=0) >= c.strip_black_ratio
        delta = np.diff(np.r_[False, row, False].astype(np.int8))
        return [(float(a), float(b-1)) for a, b in zip(np.flatnonzero(delta == 1), np.flatnonzero(delta == -1))
                if b-a >= mask.shape[1]*c.min_run_ratio]

    def _width(self, y, now, w):
        old = self._widths.get(y)
        if old and (now-old[1])*1000 <= self.config.single_side_memory_ms:
            return old[0]
        return float(self._base_widths[y]) if np.isfinite(self._base_widths[y]) else None

    def _fast(self, mask, now):
        c = self.config
        h, w = mask.shape
        ys = np.rint(np.linspace(c.scan_bottom_ratio*(h-1), c.scan_top_ratio*(h-1), c.sample_rows)).astype(int)
        samples = []
        for y in ys:
            runs = self._runs(mask, y)
            old = self._history.get(y)
            width = self._width(y, now, w)
            if width is None:
                continue
            expected = old.center_x if old else w*c.optical_center_ratio
            if samples:
                prev = samples[-1]
                predicted = prev.center_x
                if len(samples) >= 2:
                    before = samples[-2]
                    predicted += (prev.center_x-before.center_x)*(prev.y-y)/(before.y-prev.y)
                expected = .5*(expected+predicted) if old else predicted
            gate = w*c.max_center_step_ratio
            candidates = []
            for left, right in zip(runs, runs[1:]):
                if max(left[1]-left[0]+1, right[1]-right[0]+1) > w*c.max_run_ratio:
                    continue
                a, b = left[1], right[0]
                center, measured = (a+b)/2, b-a
                if not w*c.min_lane_ratio <= measured <= w*c.max_lane_ratio:
                    continue
                if abs(center-expected) > gate or (old and abs(center-old.center_x) > gate):
                    continue
                # 估计投影仅为宽松几何约束，不作为标定真值。
                if not .45*width <= measured <= 1.8*width:
                    continue
                candidates.append((abs(center-expected), LaneSample(int(y), a, b, center, 'both')))
            point = min(candidates, key=lambda q: q[0])[1] if candidates else None
            if point is None:
                inferred = []
                for a, b in runs:
                    if b-a+1 > w*c.max_run_ratio:
                        continue
                    for side, edge, center in (('left', b, b+width/2), ('right', a, a-width/2)):
                        if not 0 <= center < w or abs(center-expected) > gate:
                            continue
                        if old and abs(center-old.center_x) > gate:
                            continue
                        # 同一条黑带只能归属预测中心的一侧，不能换边续接。
                        if side == 'left' and b >= expected-w*.06 or side == 'right' and a <= expected+w*.06:
                            continue
                        inferred.append((abs(center-expected), side, edge, center))
                inferred.sort(key=lambda q: q[0])
                sides = {q[1] for q in inferred}
                if len(sides) == 1 and (len(inferred) == 1 or inferred[1][0]-inferred[0][0] > w*.04):
                    _, side, edge, center = inferred[0]
                    point = LaneSample(int(y), edge if side == 'left' else edge-width,
                                       edge+width if side == 'left' else edge, center, 'inferred',
                                       side == 'left', side == 'right')
            if point is None:
                # 不跨过缺失采样行去拾取另一段道路。
                if samples:
                    break
                if y < c.near_band[0]*(h-1):
                    break
                continue
            samples.append(point)
        near = [p for p in samples if c.near_band[0]*(h-1) <= p.y <= c.near_band[1]*(h-1)]
        far = [p for p in samples if c.far_band[0]*(h-1) <= p.y <= c.far_band[1]*(h-1)]
        near_ok, far_ok = len(near) >= c.min_band_samples, len(far) >= c.min_band_samples
        path = np.array([(p.center_x, p.y) for p in samples], dtype=float).reshape(-1, 2)
        clear = clear_image_path(mask, path)
        if near_ok and clear:
            for p in samples:
                self._history[p.y] = p
                self._history_at[p.y] = now
                if p.mode == 'both':
                    self._widths[p.y] = (p.right_x-p.left_x, now)
        return samples, near, far, near_ok, far_ok, clear

    def analyze(self, frame, now=None):
        if not isinstance(frame, np.ndarray) or frame.dtype != np.uint8 or frame.ndim not in (2, 3):
            raise ValueError('画面须为uint8灰度或BGR图像')
        if min(frame.shape[:2]) < 32 or frame.ndim == 3 and frame.shape[2] != 3:
            raise ValueError('无效画面尺寸或通道')
        now = time.monotonic() if now is None else float(now)
        if not math.isfinite(now):
            raise ValueError('时间须为有限秒数')
        if self._shape != frame.shape[:2] or self._last_time is not None and (now < self._last_time or (now-self._last_time)*1000 > self.config.memory_ms):
            self.reset()
        self._shape, self._last_time = frame.shape[:2], now
        c = self.config
        h, w = c.process_height, c.process_width
        if self._projector is None:
            if self.ground_planner is not None:
                self.ground_planner.prepare((h, w), c)
                self._projector = self.ground_planner.projector
            else:
                self._projector = GroundProjector(self.ground_config, w, h)
            pixels = np.c_[np.full(h, w*c.optical_center_ratio), np.arange(h)]
            ground = self._projector.image_to_ground(pixels)
            depth = self.ground_config.camera_height_mm*self._projector.sin+ground[:, 1]*self._projector.cos
            self._base_widths = self._projector.fx*self.ground_config.lane_width_mm/depth
            self._history_at = {}
        self._history = {y: p for y, p in self._history.items() if (now-self._history_at[y])*1000 <= c.memory_ms}
        mask = preprocess(cv2.resize(frame, (w, h), interpolation=cv2.INTER_AREA), c)
        samples, near, far, near_ok, far_ok, clear = self._fast(mask, now)
        both = sum(p.mode == 'both' for p in samples)
        confidence = (both+.55*(len(samples)-both))/c.sample_rows if near_ok and clear else 0.
        reliable = near_ok and far_ok and clear and confidence >= .40
        centers = np.full(h, w*c.optical_center_ratio)
        widths = np.array([self._width(y, now, w) or w*.5 for y in range(h)])
        if samples:
            ordered = samples[::-1]
            centers = np.interp(np.arange(h), [p.y for p in ordered], [p.center_x for p in ordered])
        blocked, finish = transverse_evidence(mask, centers, widths, round(c.far_band[0]*h), round(c.near_band[1]*h))
        # 虚线只提供终点候选；不以它本身触发或确认转向。
        need_plan = (blocked or not reliable or bool(self._locked)) and not finish
        ground = None
        if self.ground_planner is not None:
            self.ground_planner.birdseye = None  # 快速模式不显示上一帧鸟瞰路径。
            if need_plan:
                anchor_point = near[len(near)//2] if near_ok else None
                anchor = (anchor_point.center_x, anchor_point.y) if anchor_point else None
                ground = self.ground_planner.plan(mask, c, anchor, blocked, self._locked)
        direction = ground.direction if ground and ground.valid else ''
        straight_good = reliable and not blocked and (not self._locked or
                        both >= 4 and abs(np.median([p.center_x for p in far])-np.median([p.center_x for p in near])) < w*.08)
        self._good = self._good+1 if straight_good else 0
        if self._locked and self._good >= c.recovery_frames:
            self._locked = ''
            self._pending, self._confirm = '', 0
            self._mode = 'recovery'
            self._good = 0
            ground = None
            direction = ''
        elif direction in ('left', 'right'):
            self._confirm = self._confirm+1 if self._pending == direction else 1
            self._pending = direction
            if self._confirm >= c.confirm_frames:
                self._locked = direction
            self._mode = 'turn_'+self._locked if self._locked else 'approach'
        elif self._locked:
            self._mode = 'turn_'+self._locked
        elif straight_good:
            self._pending, self._confirm = '', 0
            self._mode = 'tracking' if self._good >= c.recovery_frames else 'recovery'
        else:
            self._pending, self._confirm = '', 0
            self._mode = 'approach'  # 当前无效，连续丢失后才进入lost。
        use_ground = bool(ground and ground.valid and (direction == 'straight' or self._locked == direction))
        use_fast = near_ok and clear and not blocked and not self._locked and self._mode in ('tracking', 'recovery')
        usable = use_ground or use_fast
        self._missing = 0 if usable else self._missing+1
        if self._missing >= c.lost_frames:
            self._mode, self._locked, self._pending, self._confirm = 'lost', '', '', 0
        path = ground.image_path if use_ground else tuple((p.center_x, float(p.y)) for p in samples) if use_fast else ()
        if use_ground:
            confidence = .65
            near_points = [x for x, y in path if c.near_band[0]*(h-1) <= y <= c.near_band[1]*(h-1)]
            far_points = [x for x, y in path if c.far_band[0]*(h-1) <= y <= c.far_band[1]*(h-1)]
        else:
            near_points = [p.center_x for p in near] if use_fast else []
            far_points = [p.center_x for p in far] if use_fast and far_ok else []
        nv, fv = bool(near_points), bool(far_points)
        ne = float(np.median(near_points)-w*c.optical_center_ratio) if nv else 0.
        fe = float(np.median(far_points)-w*c.optical_center_ratio) if fv else 0.
        reason = (ground.reason if ground else 'transverse_blocked' if blocked else
                  'single_side_inferred' if use_fast and both < len(samples) else 'ok' if use_fast else
                  'finish_marking_interrupts_path' if finish else 'fast_path_unreliable')
        if ground and ground.valid and not use_ground:
            reason = 'turn_confirmation_pending'
        sx, sy = frame.shape[1]/w, frame.shape[0]/h
        shown = tuple(replace(p, y=round(p.y*sy), left_x=p.left_x*sx, right_x=p.right_x*sx,
                              center_x=p.center_x*sx) for p in samples) if use_fast else ()
        boundaries = tuple(BoundarySample(p.y, p.left_x if p.left_observed else p.right_x,
                                         'left' if p.left_observed else 'right') for p in shown if p.mode != 'both')
        side = {p.side for p in boundaries}
        return VisionResult(valid=nv and usable, near_valid=nv, far_valid=fv, near_error_px=ne*sx,
                            far_error_px=fe*sx, direction_error_px=(fe-ne)*sx if nv and fv else 0.,
                            mode=self._mode, confidence=confidence if usable else 0., reason=reason,
                            corner=blocked or bool(self._locked), finish_candidate=finish,
                            samples=shown, both_count=both if use_fast else 0,
                            inferred_count=len(samples)-both if use_fast else 0,
                            boundary_valid=bool(boundaries), boundary_samples=boundaries,
                            single_side=next(iter(side)) if len(side) == 1 else '',
                            reference_path=tuple((x*sx, y*sy) for x, y in path), reference_path_valid=usable,
                            turn_direction=self._locked or ('straight' if usable else ''), path_reason=reason,
                            ground_enabled=self.ground_config.enabled,
                            ground_geometry_approximate=self.ground_config.approximate,
                            ground_path_mm=ground.path_mm if use_ground else (),
                            ground_boundary_mode='connected_free_space' if use_ground else 'sample_rows',
                            ground_offset_mm=self.ground_config.lane_width_mm/2)


def analyze(frame, config=None):
    """无历史单帧入口；连续视频须复用LaneTracker。"""
    return LaneTracker(config).analyze(frame)


def draw_result(frame, result, config=None):
    """红=左实测，蓝=右实测，绿=双边中线，橙=单侧推算；保留断点。"""
    c = VisionConfig() if config is None else VisionConfig.from_mapping(config)
    canvas = cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR) if frame.ndim == 2 else frame.copy()
    h, w = canvas.shape[:2]
    x = round(w*c.optical_center_ratio)
    cv2.line(canvas, (x, 0), (x, h-1), (180, 180, 180), 1)
    previous = None
    for boundary in result.ground_boundaries_image:
        if len(boundary) >= 2:
            cv2.polylines(canvas, [np.rint(boundary).astype(np.int32)], False, (255, 0, 255), 2)
    for point in result.boundary_samples:
        color = (0, 0, 255) if point.side == "left" else (255, 0, 0)
        cv2.circle(canvas, (round(point.x), point.y), 3, color, -1)
        if previous and previous.y-point.y <= h*(c.scan_bottom_ratio-c.scan_top_ratio)/(c.sample_rows-1)*1.6:
            cv2.line(canvas, (round(previous.x), previous.y), (round(point.x), point.y), color, 2)
        previous = point
    previous = None
    for point in result.samples:
        for x, observed, color in ((point.left_x, point.left_observed, (0, 0, 255)),
                                    (point.right_x, point.right_observed, (255, 0, 0))):
            if 0 <= x < w:
                cv2.circle(canvas, (round(x), point.y), 2, color if observed else (0, 165, 255), -1)
        color = (0, 200, 0) if point.mode == "both" else (0, 165, 255)
        center = (round(point.center_x), point.y)
        cv2.circle(canvas, center, 2, color, -1)
        if previous and previous.y-point.y <= h*(c.scan_bottom_ratio-c.scan_top_ratio)/(c.sample_rows-1)*1.6:
            cv2.line(canvas, (round(previous.center_x), previous.y), center, color, 1)
        previous = point
    for points, color, thickness in ((result.turn_boundary, (255, 0, 255), 2),
                                      (result.reference_path, (255, 255, 0), 3)):
        if len(points) >= 2:
            cv2.polylines(canvas, [np.rint(points).astype(np.int32)], False, color, thickness)
    for band in (c.near_band, c.far_band):
        for y in band:
            cv2.line(canvas, (0, round(y*(h-1))), (w-1, round(y*(h-1))), (120, 120, 120), 1)
    near_text = f"{result.near_error_px:+.1f}" if result.near_valid else "invalid"
    far_text = f"{result.far_error_px:+.1f}" if result.far_valid else "invalid"
    text = [f"{result.mode} quality={result.confidence:.2f} near={near_text}",
            f"far={far_text} side={result.single_side or '-'} direction={result.direction_error_px:+.1f}",
            f"both={result.both_count} inferred={result.inferred_count} {result.reason}",
            f"turn={result.turn_direction or '-'} reference={result.reference_path_valid} (no motor control)"]
    if result.ground_enabled:
        text.append("GROUND: "+("ESTIMATED INTRINSICS" if result.ground_geometry_approximate else "intrinsics supplied"))
        text.append(f"{result.ground_boundary_mode} offset={result.ground_offset_mm}")
    for i, line in enumerate(text):
        cv2.putText(canvas, line, (8, 22+i*22), cv2.FONT_HERSHEY_SIMPLEX, 0.46, (0, 0, 255), 1)
    return canvas
