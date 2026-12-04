"""320×240采样循迹，按需鸟瞰急弯规划；输出仍为输入图像像素。"""
import math
import time
from dataclasses import dataclass, fields, replace
from typing import Mapping, Optional, Tuple
import cv2
import numpy as np
from corner_path import image_prefix, clear_image_path, corner_evidence, finish_markings, path_shape, handoff_path
from ground_path import GroundConfig, GroundPlanner, GroundProjector, fit_lane_reference


@dataclass(frozen=True)
class VisionConfig:
    process_width: int = 320
    process_height: int = 240
    sample_rows: int = 12
    threshold: float = 85
    threshold_mode: str = "fixed"
    near_band: Tuple[float, float] = (0.55, 0.78)
    far_band: Tuple[float, float] = (0.30, 0.50)
    scan_top_ratio: float = 0.28
    planning_top_ratio: float = 0.02
    planning_bottom_ratio: float = 0.995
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
    turn_memory_ms: float = 2500.
    reliable_length_mm: float = 160.
    recovery_heading_spread_deg: float = 8.
    finish_confirm_frames: int = 3
    min_control_lookahead_mm: float = 120.

    def __post_init__(self):
        for name in ('process_width', 'process_height', 'sample_rows', 'min_band_samples',
                     'confirm_frames', 'recovery_frames', 'lost_frames', 'finish_confirm_frames'):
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
        if min(self.min_control_lookahead_mm, self.reliable_length_mm, self.turn_memory_ms) <= 0:
            raise ValueError('距离和记忆配置须为正数')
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
    processing_mode: str = "fast"
    fast_ms: float = 0.0
    corner_ms: float = 0.0
    turn_phase: str = ""
    turn_memory: str = ""
    observed_turn: str = ""
    road_heading_deg: float = 0.0
    fit_residual_mm: Optional[float] = None
    reference_length_mm: float = 0.0
    prefix_truncated: bool = False
    wall_distance_mm: Optional[float] = None
    planner_reason: str = ""
    threshold_used: float = 0.0
    reference_scope: str = "none"
    finish_confirmed: bool = False
    finish_event: bool = False
    finish_ignored_pixels: int = 0
    finish_tracking: bool = False
    effective_lookahead_mm: float = 0.0
    reference_reliability: float = 0.0
    control_reference_valid: bool = False
    reference_status: str = "invalid"
    path_heading_deg: Optional[float] = None
    reference_source: str = "none"
    handoff_adjusted: bool = False


def preprocess(frame, config):
    """黑色为255；供工具显示时保持传入尺寸，算法先缩图再调用。"""
    c = VisionConfig.from_mapping(config)
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame
    gray = cv2.GaussianBlur(gray, (3, 3), 0)
    kind = cv2.THRESH_BINARY_INV | (cv2.THRESH_OTSU if c.threshold_mode == 'otsu' else 0)
    return cv2.threshold(gray, c.threshold, 255, kind)[1]


def reference_quality(path, uv, config, confidence):
    """路径存在、区域覆盖与控制参考充分分开；前视距离从首次进入近区的锚点起算。"""
    if len(path) < 2:
        return dict(near_valid=False, far_valid=False, effective_lookahead_mm=0.,
                    reference_reliability=0., control_reference_valid=False, reference_status='invalid')
    p, pixels = np.asarray(path), np.asarray(uv)
    arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))]
    groups, covers = [], []
    for lo, hi in (config.near_band, config.far_band):
        indices = np.flatnonzero((pixels[:, 1] >= lo*(config.process_height-1)) & (pixels[:, 1] <= hi*(config.process_height-1)))
        groups.append(indices)
        covers.append(bool(len(indices) >= config.min_band_samples and arc[indices[-1]]-arc[indices[0]] >= 8.))
    near, far = covers
    lookahead = float(arc[-1]-arc[groups[0][0]]) if near else 0.
    reliability = float(np.clip(confidence, 0., 1.)*min(1., arc[-1]/config.reliable_length_mm))
    if not near:
        reliability = min(reliability, .35)
    ready = near and far and lookahead >= config.min_control_lookahead_mm and reliability >= .5
    status = ('control_ready' if ready else 'local_only' if not near else 'near_only' if not far else
              'short_lookahead' if lookahead < config.min_control_lookahead_mm else 'low_reliability')
    return dict(near_valid=near, far_valid=far, effective_lookahead_mm=lookahead,
                reference_reliability=reliability, control_reference_valid=bool(ready), reference_status=status)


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
        self._half_width = self.ground_config.lane_width_mm/2
        self._width_at = None
        self._road_heading = 0.
        self._headings = []
        self._entry_heading = self._turn_progress = 0.
        self._turn_seen_at = None
        self._corner_active = False
        self._previous_path = ()
        self._previous_heading = None
        self._previous_source = "none"
        self._previous_path_at = None
        self._finish_count = self._finish_misses = 0
        self._finish_active = False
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

    def _scan(self, mask, now):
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
        return samples

    def _fast(self, mask, now):
        c = self.config
        samples = self._scan(mask, now)
        width = self._half_width if self._width_at is not None and (now-self._width_at)*1000 <= c.single_side_memory_ms else self.ground_config.lane_width_mm/2
        fit = fit_lane_reference(samples, self._projector, width, self.ground_config)
        path = fit['path']
        measured = fit['measured_half_width']
        if measured is not None and fit['residual_mm'] < 15:
            self._half_width = measured if self._width_at is None else .7*measured+.3*self._half_width
            self._width_at = now
        # 参考线起点在固定可见范围内；不根据障碍移动起点到碰撞点之后。
        floor = self._projector.image_to_ground([[mask.shape[1]*c.optical_center_ratio, mask.shape[0]*.9]])[0, 1]
        path = path[path[:, 1] >= floor] if len(path) else path
        uv = self._projector.ground_to_image(path) if len(path) else np.empty((0, 2))
        n = image_prefix(self._collision_mask, uv)
        truncated = n < len(path)
        path, uv = path[:n], uv[:n]
        length = float(np.linalg.norm(np.diff(path, axis=0), axis=1).sum()) if len(path) >= 2 else 0.
        valid = len(samples) >= 2 and length >= self.ground_config.min_path_mm
        continuity = True
        if valid and self._previous_path and any(p.mode != 'both' for p in samples):
            previous = np.asarray(self._previous_path)
            if np.all(np.diff(previous[:, 1]) > 0):
                y = max(path[0, 1], previous[0, 1])
                if y <= min(path[-1, 1], previous[-1, 1]):
                    jump = abs(np.interp(y, path[:, 1], path[:, 0])-np.interp(y, previous[:, 1], previous[:, 0]))
                    continuity = jump < max(40., width*.35)
        valid = valid and continuity
        if valid:
            # 关联使用拟合后的同一条中心线；逐行补线只用于观测关联，不作为输出轨迹。
            order = np.argsort(uv[:, 1])
            for point in samples:
                if uv[:, 1].min() <= point.y <= uv[:, 1].max():
                    center = float(np.interp(point.y, uv[order, 1], uv[order, 0]))
                    self._history[point.y] = replace(point, center_x=center)
                    self._history_at[point.y] = now
                    if point.mode == 'both':
                        self._widths[point.y] = (point.right_x-point.left_x, now)
        return dict(samples=samples, path=path if valid else np.empty((0, 2)), uv=uv if valid else np.empty((0, 2)),
                    valid=valid, reliable=valid and not truncated and length >= c.reliable_length_mm and fit['residual_mm'] < 12 and len(samples) >= 3,
                    heading=fit['heading'], residual=fit['residual_mm'], length=length, truncated=truncated)

    def analyze(self, frame, now=None):
        started = time.perf_counter()
        if not isinstance(frame, np.ndarray) or frame.dtype != np.uint8 or frame.ndim not in (2, 3):
            raise ValueError('画面须为uint8灰度或BGR图像')
        if min(frame.shape[:2]) < 32 or frame.ndim == 3 and frame.shape[2] != 3:
            raise ValueError('无效画面尺寸或通道')
        now = time.monotonic() if now is None else float(now)
        if not math.isfinite(now):
            raise ValueError('时间须为有限秒数')
        if self._shape != frame.shape[:2] or self._last_time is not None and now < self._last_time:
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
        small = cv2.resize(frame, (w, h), interpolation=cv2.INTER_AREA)
        mask = preprocess(small, c)
        markings = finish_markings(mask)
        finish = markings['candidate']
        was_finished = self._finish_active
        if finish:
            self._finish_count += 1
            self._finish_misses = 0
            if self._finish_count >= c.finish_confirm_frames:
                self._finish_active = True
        else:
            self._finish_count = 0
            self._finish_misses += 1
            if self._finish_misses >= c.finish_confirm_frames:
                self._finish_active = False
        finish_event = self._finish_active and not was_finished
        ignored_pixels = 0
        if self._finish_active and finish:
            # 仅确认过的独立内部短条作为可跨越标记；连续边界/未知区域均保留。
            mask = mask.copy()
            ignored_pixels = int(np.count_nonzero(markings['paint']))
            mask[markings['paint'] > 0] = 0
        self._collision_mask = cv2.dilate(mask, np.ones((3, 3), np.uint8))
        self._collision_mask[:math.ceil(c.planning_top_ratio*(h-1))] = 255
        self._collision_mask[math.floor(c.planning_bottom_ratio*(h-1))+1:] = 255
        fast = self._fast(mask, now)
        samples = fast['samples']
        heading = fast['heading'] if len(samples) >= 3 and fast['residual'] < 20 else self._road_heading
        anchor_uv = fast['uv'][0] if fast['valid'] else np.array([w*c.optical_center_ratio, (h-1)*.88])
        anchor = self._projector.image_to_ground([anchor_uv])[0]
        seeds = [(side, [(getattr(p, side+'_x'), p.y) for p in samples if getattr(p, side+'_observed')]) for side in ('left', 'right')]
        evidence = corner_evidence(mask, seeds, self._projector, anchor, heading,
                                   markings if self._finish_active and finish else None)
        wall = evidence['wall_mm']
        bend = evidence['bend_mm']
        hint = evidence['direction'] if bend < 500 else ''
        risk = wall < 400 or bool(hint) or fast['truncated']
        if hint:
            self._confirm = self._confirm+1 if self._pending == hint else 1
            self._pending = hint
            if self._confirm >= c.confirm_frames and (not self._locked or hint == self._locked):
                if not self._locked:
                    self._entry_heading, self._turn_progress = heading, 0.
                self._locked = hint
                self._turn_seen_at = now
        else:
            self._pending, self._confirm = '', 0
        if self._locked:
            self._turn_progress = max(self._turn_progress, abs(math.degrees(math.atan2(math.sin(heading-self._entry_heading), math.cos(heading-self._entry_heading)))))
        if fast['reliable']:
            self._headings = (self._headings+[heading])[-c.recovery_frames:]
            self._road_heading = heading
        else:
            self._headings = []
        stable = (len(self._headings) >= c.recovery_frames and
                  math.degrees(np.ptp(np.unwrap(self._headings))) < c.recovery_heading_spread_deg)
        recovered = stable and not hint and wall > 400 and not fast['truncated']
        self._good = self._good+1 if recovered else 0
        recovered = recovered and self._good >= c.recovery_frames
        direction_conflict = bool(hint and self._locked and hint != self._locked)
        released = False
        if self._locked and recovered and self._turn_progress >= 25:
            self._locked = ''
            self._corner_active = False
            self._mode = 'recovery'
            released = True
        # 记忆超时只影响方向，不使任何旧路径有效；短暂丢线不会清除它。
        if self._locked and self._turn_seen_at is not None and (now-self._turn_seen_at)*1000 > c.turn_memory_ms and recovered:
            self._locked = ''
            released = True
        # 已确认标线、当前双边稳定直行且无独立弯道证据时，按当前道路循迹。
        # 历史转向记忆仍可保留，但不再迫使输出转弯路径。
        fast_shape = path_shape(fast['path']) if fast['valid'] else None
        finish_tracking = bool(self._finish_active and finish and fast['reliable'] and not hint and wall > 400 and
                               sum(p.mode == 'both' for p in samples) >= 3 and
                               abs(heading) < math.radians(25) and fast_shape and abs(fast_shape[1]) < .0025)
        if finish_tracking:
            self._corner_active = False
        elif risk or self._locked or not fast['reliable']:
            self._corner_active = True
        elif recovered:
            self._corner_active = False
        fast_ms = (time.perf_counter()-started)*1000
        ground = None
        planner_ms = 0.
        if self.ground_planner is not None:
            self.ground_planner.birdseye = None
            if self._corner_active:
                begin = time.perf_counter()
                current_hint = hint if not self._locked or hint == self._locked else ''
                ground = self.ground_planner.plan(mask, c, anchor=anchor_uv, blocked=risk, locked=self._locked,
                        heading=heading, direction_hint=current_hint, hint_confidence=evidence['strength'] if current_hint else 0.,
                        fast_path=fast['path'], previous_path=self._previous_path, previous_heading=self._previous_heading,
                        entry_only=fast['valid'] and fast['length'] >= c.min_control_lookahead_mm and self._turn_progress < 10 and
                                   (wall if math.isfinite(wall) else bend) > fast['length'])
                planner_ms = (time.perf_counter()-begin)*1000
                if direction_conflict:
                    # 当前方向证据与记忆冲突，记忆不能强迫发布旧方向曲线。
                    # 仍保留记忆，但只允许当前已验证、截止横向边界之前的快速前缀。
                    ground = replace(ground, valid=False, reason='conflicting_turn_evidence')
        use_ground = bool(ground and ground.valid)
        # 规划拒绝时只允许已经由本帧观测且逐段检查的快速前缀，不能借用历史路径。
        path_mm = np.asarray(ground.path_mm) if use_ground else fast['path']
        if not use_ground and wall < float('inf') and len(path_mm):
            arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(path_mm, axis=0), axis=1))]
            path_mm = path_mm[arc < max(0., wall-self.ground_config.boundary_clearance_mm)]
        handoff_adjusted = False
        source = 'local_planner' if use_ground else 'fast_fit'
        if (len(path_mm) >= 2 and self._previous_path and source != self._previous_source and
                self._previous_path_at is not None and (now-self._previous_path_at)*1000 <= c.memory_ms):
            adjusted, changed = handoff_path(path_mm, self._previous_path, heading-(self._previous_heading or 0.))
            adjusted_uv = self._projector.ground_to_image(adjusted)
            # 仅接受本帧全段仍然可观测、无碰撞的微调，不能靠平滑延续失效轨迹。
            if changed and clear_image_path(self._collision_mask, adjusted_uv):
                path_mm, handoff_adjusted = adjusted, True
        length = float(np.linalg.norm(np.diff(path_mm, axis=0), axis=1).sum()) if len(path_mm) >= 2 else 0.
        usable = length >= self.ground_config.min_path_mm
        uv = self._projector.ground_to_image(path_mm) if usable else np.empty((0, 2))
        # 所有输出路径在最终拟合/选择后重新检查，留一个像素边缘间隙。
        # 只截断尾部，不能跳过中间碰撞后从后段重新起步。
        n = image_prefix(self._collision_mask, uv)
        final_truncated = n < len(uv)
        uv, path_mm = uv[:n], path_mm[:n]
        length = float(np.linalg.norm(np.diff(path_mm, axis=0), axis=1).sum()) if len(path_mm) >= 2 else 0.
        usable = usable and length >= self.ground_config.min_path_mm and clear_image_path(self._collision_mask, uv)
        self._missing = 0 if usable else self._missing+1
        phase = 'tracking' if finish_tracking else ground.phase if use_ground else 'entry' if risk else 'recovery' if released else 'tracking'
        if not usable:
            self._mode = 'lost' if self._missing >= c.lost_frames else 'approach'
        elif finish_tracking:
            self._mode = 'tracking'
        elif released:
            self._mode = 'recovery'
        elif self._locked and phase == 'turn':
            self._mode = 'turn_'+self._locked
        elif self._corner_active:
            self._mode = 'approach' if risk else 'recovery'
        else:
            self._mode = 'tracking'
        if use_ground and self._locked:
            self._turn_progress = max(self._turn_progress, abs(ground.heading_deg-math.degrees(heading)))
        if usable:
            self._previous_path = tuple(map(tuple, path_mm.tolist()))
            self._previous_heading = heading
            self._previous_source, self._previous_path_at = source, now
        else:
            uv, path_mm = np.empty((0, 2)), np.empty((0, 2))
        reason = (ground.reason if use_ground else 'fitted_normal_reference' if usable else ground.reason if ground else 'fast_fit_unavailable')
        if finish_tracking and usable:
            reason = 'finish_marking_tracking'
        if usable and not use_ground and self._corner_active:
            reason = 'direction_conflict_entry_prefix' if direction_conflict else 'observed_fast_prefix'
        confidence = ground.confidence if use_ground else .8 if fast['reliable'] else .4
        if length < c.reliable_length_mm:
            confidence = min(confidence, .45)
        near_points = [x for x, y in uv if c.near_band[0]*(h-1) <= y <= c.near_band[1]*(h-1)]
        far_points = [x for x, y in uv if c.far_band[0]*(h-1) <= y <= c.far_band[1]*(h-1)]
        quality = reference_quality(path_mm, uv, c, confidence if usable else 0.)
        nv, fv = quality['near_valid'], quality['far_valid']
        shape = path_shape(path_mm) if usable else None
        ne = float(np.median(near_points)-w*c.optical_center_ratio) if nv else 0.
        fe = float(np.median(far_points)-w*c.optical_center_ratio) if fv else 0.
        sx, sy = frame.shape[1]/w, frame.shape[0]/h
        shown = tuple(replace(p, y=round(p.y*sy), left_x=p.left_x*sx, right_x=p.right_x*sx,
                              center_x=p.center_x*sx) for p in samples)
        boundaries = tuple(BoundarySample(p.y, p.left_x if p.left_observed else p.right_x,
                                         'left' if p.left_observed else 'right') for p in shown if p.mode != 'both')
        sides = {p.side for p in boundaries}
        both = sum(p.mode == 'both' for p in samples)
        return VisionResult(valid=bool(nv and usable), near_valid=nv, far_valid=fv, near_error_px=ne*sx,
                            far_error_px=fe*sx, direction_error_px=(fe-ne)*sx if nv and fv else 0.,
                            mode=self._mode, confidence=confidence if usable else 0., reason=reason,
                            corner=(risk or bool(self._locked)) and not finish_tracking, finish_candidate=finish,
                            finish_confirmed=self._finish_active, finish_event=finish_event,
                            finish_ignored_pixels=ignored_pixels, finish_tracking=finish_tracking,
                            samples=shown, both_count=both, inferred_count=len(samples)-both,
                            boundary_valid=bool(boundaries), boundary_samples=boundaries,
                            single_side=next(iter(sides)) if len(sides) == 1 else '',
                            reference_path=tuple((float(x*sx), float(y*sy)) for x, y in uv), reference_path_valid=bool(usable),
                            turn_direction=('' if direction_conflict or finish_tracking else self._locked) or (ground.direction if use_ground and ground.direction in ('left', 'right') else ''),
                            path_reason=reason, ground_enabled=self.ground_config.enabled,
                            ground_geometry_approximate=self.ground_config.approximate,
                            ground_path_mm=tuple(map(tuple, path_mm.tolist())),
                            ground_boundary_mode='connected_free_space' if use_ground else 'sample_rows', ground_offset_mm=self._half_width,
                            processing_mode='corner' if ground is not None else 'fast', fast_ms=fast_ms, corner_ms=planner_ms,
                            turn_phase=phase, turn_memory=self._locked, observed_turn=hint,
                            road_heading_deg=math.degrees(heading), fit_residual_mm=fast['residual'] if math.isfinite(fast['residual']) else None,
                            reference_length_mm=length if usable else 0., prefix_truncated=final_truncated or (ground.truncated if use_ground else fast['truncated']),
                            wall_distance_mm=wall if math.isfinite(wall) else None, planner_reason=ground.reason if ground else '',
                            reference_scope='near_far' if nv and fv else 'near_only' if nv else 'local_prefix' if usable else 'none',
                            effective_lookahead_mm=quality['effective_lookahead_mm'], reference_reliability=quality['reference_reliability'],
                            control_reference_valid=quality['control_reference_valid'], reference_status=quality['reference_status'],
                            ground_curvature_per_mm=shape[1] if shape else None, path_heading_deg=math.degrees(shape[0]) if shape else None,
                            reference_source=source if usable else 'none', handoff_adjusted=handoff_adjusted,
                            threshold_used=c.threshold if c.threshold_mode == 'fixed' else float(cv2.threshold(cv2.cvtColor(small, cv2.COLOR_BGR2GRAY) if small.ndim == 3 else small, 0, 255, cv2.THRESH_OTSU)[0]))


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
        text.append(f"{result.ground_boundary_mode} {result.turn_phase} len={result.reference_length_mm:.0f}mm")
    text.append(f"{result.processing_mode} fast={result.fast_ms:.1f}ms plan={result.corner_ms:.1f}ms")
    text.append(f"lookahead={result.effective_lookahead_mm:.0f}mm reliability={result.reference_reliability:.2f} {result.reference_status}")
    text.append(f"finish={'CONFIRMED' if result.finish_confirmed else 'candidate' if result.finish_candidate else '-'} event={result.finish_event}")
    for i, line in enumerate(text):
        cv2.putText(canvas, line, (8, 22+i*22), cv2.FONT_HERSHEY_SIMPLEX, 0.46, (0, 0, 255), 1)
    return canvas
