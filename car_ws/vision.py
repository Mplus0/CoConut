"""由下向上连续提取双黑边内沿和中线；纯视觉，无设备/电机副作用。

算法参考公开智能车项目的边界跟踪、逐行中线和单边降权思路，独立实现。
输出为当前图像像素，右正；不是全局位置或真实航向角。
"""
import math
import time
from dataclasses import dataclass, fields
from typing import Mapping, Optional, Tuple

import cv2
import numpy as np
from corner_path import find_corner_reference
from ground_path import GroundConfig, GroundPlanner


@dataclass(frozen=True)
class VisionConfig:
    threshold: float = 60
    threshold_mode: str = "fixed"
    near_band: Tuple[float, float] = (0.72, 0.92)
    far_band: Tuple[float, float] = (0.45, 0.65)
    scan_top_ratio: float = 0.30
    scan_bottom_ratio: float = 0.97
    row_step_ratio: float = 0.0125
    max_gap_steps: int = 3
    strip_height_ratio: float = 0.01
    strip_black_ratio: float = 0.25
    min_run_ratio: float = 0.005
    max_run_ratio: float = 0.18
    min_lane_ratio: float = 0.18
    max_lane_ratio: float = 0.92
    spatial_search_ratio: float = 0.06
    max_center_step_ratio: float = 0.15
    max_width_change_ratio: float = 0.40
    memory_ms: float = 250.0
    single_side_memory_ms: Optional[float] = None  # None表示宽度不按时间过期
    min_band_samples: int = 3
    optical_center_ratio: float = 0.5
    seed_center_tolerance_ratio: float = 0.25
    corner_error_ratio: float = 0.12
    finish_black_ratio: float = 0.60
    corner_path_clearance_ratio: float = 0.10

    def __post_init__(self):
        for name in ("max_gap_steps", "min_band_samples"):
            v = getattr(self, name)
            if type(v) is not int or not 1 <= v <= 100:
                raise ValueError(name+"须为1～100的整数")
        for band in (self.near_band, self.far_band):
            if not isinstance(band, (tuple, list)) or len(band) != 2:
                raise ValueError("扫描区域须为[start,end]")
            if any(not isinstance(v, (int, float)) or not math.isfinite(v) for v in band):
                raise ValueError("扫描区域比例须为有限数值")
            if not 0 <= band[0] < band[1] < 1:
                raise ValueError("扫描区域须满足0<=start<end<1")
        if self.far_band[1] >= self.near_band[0]:
            raise ValueError("远区域必须位于近区域上方")
        if not isinstance(self.threshold, (int, float)) or not math.isfinite(self.threshold) or not 0 <= self.threshold <= 255:
            raise ValueError("阈值须为0～255")
        if self.threshold_mode not in ("fixed", "otsu"):
            raise ValueError("阈值模式须为fixed或otsu")
        ratios = ("scan_top_ratio", "scan_bottom_ratio", "row_step_ratio",
                  "strip_height_ratio", "strip_black_ratio", "min_run_ratio",
                  "max_run_ratio", "min_lane_ratio", "max_lane_ratio",
                  "spatial_search_ratio", "max_center_step_ratio", "max_width_change_ratio",
                  "optical_center_ratio", "seed_center_tolerance_ratio",
                  "corner_error_ratio", "finish_black_ratio", "corner_path_clearance_ratio")
        for name in ratios:
            v = getattr(self, name)
            if not isinstance(v, (int, float)) or not math.isfinite(v) or not 0 < v < 1:
                raise ValueError(name+"须为0～1之间的有限数值")
        if not self.scan_top_ratio <= self.far_band[0] < self.near_band[1] <= self.scan_bottom_ratio:
            raise ValueError("扫描范围须覆盖近远区域")
        if not self.min_lane_ratio < self.max_lane_ratio or not self.min_run_ratio < self.max_run_ratio:
            raise ValueError("最小宽度须小于最大宽度")
        if self.row_step_ratio > min(self.near_band[1]-self.near_band[0], self.far_band[1]-self.far_band[0])/self.min_band_samples:
            raise ValueError("扫描步长过大，区域内没有足够扫描行")
        for name in ("memory_ms", "single_side_memory_ms"):
            value = getattr(self, name)
            if name == "single_side_memory_ms" and value is None:
                continue
            if not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
                raise ValueError(name+"须为正的有限毫秒数")

    @classmethod
    def from_mapping(cls, config):
        if isinstance(config, cls):
            return config
        if not isinstance(config, Mapping):
            raise ValueError("视觉配置须为映射或VisionConfig")
        section = config.get("vision", config)
        if not isinstance(section, Mapping):
            raise ValueError("vision须为配置映射")
        unknown = set(section)-{f.name for f in fields(cls)}
        if unknown:
            raise ValueError("未知视觉配置："+", ".join(sorted(unknown)))
        if any(v is None for name, v in section.items() if name != "single_side_memory_ms"):
            raise ValueError("视觉配置不能包含null")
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
    """返回黑边=255的mask；不更改输入。"""
    c = VisionConfig.from_mapping(config)
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame
    gray = cv2.GaussianBlur(gray, (5, 5), 0)
    kind = cv2.THRESH_BINARY_INV | (cv2.THRESH_OTSU if c.threshold_mode == "otsu" else 0)
    return cv2.threshold(gray, c.threshold, 255, kind)[1]


def _weighted_center(points):
    # 先按位置排序取加权中位数，抑制少数错误行；单侧推算权重降低。
    ordered = sorted(points, key=lambda p: p.center_x)
    weights = [1.0 if p.mode == "both" else 0.35 for p in ordered]
    limit, total = sum(weights)/2, 0.0
    for p, weight in zip(ordered, weights):
        total += weight
        if total >= limit:
            return p.center_x
    return ordered[-1].center_x


class LaneTracker:
    """每个视频流一个实例；无历史时只能由近处双边观测建立起点。"""
    def __init__(self, config=None):
        self.config = VisionConfig() if config is None else VisionConfig.from_mapping(config)
        self.ground_config = GroundConfig.from_mapping(config)
        self.reset()

    def reset(self):
        self._history = {}  # 每行最近真实双边(left,right,time)，推算不能续期
        self._widths = {}   # 仅记真实双边宽度；与旧边界位置分开过期
        self._shape = None
        self._last_time = None
        self.ground_planner = GroundPlanner(self.ground_config) if self.ground_config.enabled else None

    def _single_boundary(self, mask):
        """独立跟踪一条可见内沿；不为缺失边界伪造观测。

        仅从近处唯一窄黑带起步，白路面须在相机中心一侧。
        中央孤立黑带、多个候选、宽暗区不作冷启动单边依据。
        """
        c = self.config
        h, w = mask.shape
        step = max(1, round(h*c.row_step_ratio))
        points, side, gap = [], "", 0
        bottom, top = round(c.scan_bottom_ratio*(h-1)), round(c.scan_top_ratio*(h-1))
        for y in range(bottom, top-1, -step):
            if not points and y < c.near_band[0]*(h-1):
                break
            runs = self._runs(mask, y)
            point = None
            if len(runs) == 1 and runs[0][1]-runs[0][0]+1 <= w*c.max_run_ratio:
                a, b = runs[0]
                candidate_side = side
                if not candidate_side:
                    origin = w*c.optical_center_ratio
                    if b < origin-w*c.min_lane_ratio:
                        candidate_side = "left"
                    elif a > origin+w*c.min_lane_ratio:
                        candidate_side = "right"
                if candidate_side:
                    x = b if candidate_side == "left" else a
                    if not points or abs(x-points[-1].x) <= w*c.spatial_search_ratio*(1+0.25*gap):
                        point = BoundarySample(y, x, candidate_side)
            if point is None:
                if points:
                    gap += 1
                    if gap > c.max_gap_steps:
                        break
                continue
            points.append(point)
            side, gap = point.side, 0
        near = [p for p in points if c.near_band[0]*(h-1) <= p.y <= c.near_band[1]*(h-1)]
        return tuple(points) if len(near) >= c.min_band_samples else ()

    def _runs(self, mask, y):
        c = self.config
        h, w = mask.shape
        half = max(1, round(h*c.strip_height_ratio/2))
        occupied = (mask[max(0, y-half):min(h, y+half+1)] > 0).mean(axis=0) >= c.strip_black_ratio
        if occupied.mean() >= c.finish_black_ratio:
            return []
        changes = np.diff(np.r_[False, occupied, False].astype(np.int8))
        return [(float(a), float(b-1)) for a, b in
                zip(np.flatnonzero(changes == 1), np.flatnonzero(changes == -1))
                if b-a >= w*c.min_run_ratio]

    def _sample(self, mask, y, reference, gap):
        c, w = self.config, mask.shape[1]
        runs = self._runs(mask, y)
        old = self._history.get(y)
        # reference来自本帧相邻有效行；old来自上一帧同一行。两种约束同时使用。
        expected = reference if reference is not None else old[:2] if old else None
        tolerance = w*c.spatial_search_ratio*(1+0.25*gap)
        candidates = []
        for a, b in zip(runs, runs[1:]):
            # 过宽暗区保留为隔断，不能删除后把其两侧“跨接”为白色车道。
            if max(a[1]-a[0]+1, b[1]-b[0]+1) > w*c.max_run_ratio:
                continue
            left, right = a[1], b[0]
            width, center = right-left, (left+right)/2
            if not w*c.min_lane_ratio <= width <= w*c.max_lane_ratio:
                continue
            if reference is not None:
                if max(abs(left-reference[0]), abs(right-reference[1])) > tolerance:
                    continue
            if old:
                old_width = old[1]-old[0]
                if abs(center-(old[0]+old[1])/2) > w*c.max_center_step_ratio:
                    continue
                if abs(width-old_width) > old_width*c.max_width_change_ratio:
                    continue
            if expected is None:
                score = abs(center-w*c.optical_center_ratio)
                if score > w*c.seed_center_tolerance_ratio:
                    continue
            else:
                score = abs(left-expected[0])+abs(right-expected[1])
            candidates.append((score, left, right))
        if candidates:
            _, left, right = min(candidates)
            return LaneSample(y, left, right, (left+right)/2, "both")
        if not old or not runs:
            return None
        # 只有近期同一行双边宽度才能补单边；不拿下一行宽度冒充本行宽度。
        width = old[1]-old[0]
        expected = reference if reference is not None else old[:2]
        matches = {}
        for side in ("left", "right"):
            i = 0 if side == "left" else 1
            edges = [b if side == "left" else a for a, b in runs
                     if b-a+1 <= w*c.max_run_ratio]
            allowed = [x for x in edges if abs(x-old[i]) <= w*c.max_center_step_ratio
                       and (reference is None or abs(x-reference[i]) <= tolerance)]
            if allowed:
                matches[side] = min(allowed, key=lambda x: abs(x-expected[i]))
        # 两侧都有候选却配不成合理宽度时，拒绝假装“只丢一侧”。
        if len(matches) != 1:
            return None
        left_seen = "left" in matches
        left, right = ((matches["left"], matches["left"]+width) if left_seen else
                       (matches["right"]-width, matches["right"]))
        center = (left+right)/2
        if not 0 <= center < w:
            return None
        if reference is not None and max(abs(left-reference[0]), abs(right-reference[1])) > tolerance:
            return None
        return LaneSample(y, left, right, center, "inferred", left_seen, not left_seen)

    def analyze(self, frame, now: Optional[float] = None):
        if not isinstance(frame, np.ndarray) or frame.dtype != np.uint8:
            raise ValueError("画面必须是uint8图像")
        if frame.ndim not in (2, 3) or (frame.ndim == 3 and frame.shape[2] != 3):
            raise ValueError("画面须为灰度图或BGR三通道图")
        h, w = frame.shape[:2]
        if min(h, w) < 32:
            raise ValueError("画面尺寸过小")
        now = time.monotonic() if now is None else float(now)
        if not math.isfinite(now):
            raise ValueError("时间戳须为有限秒数")
        if self._shape != (h, w) or (self._last_time is not None and now < self._last_time):
            self.reset()
        self._shape, self._last_time = (h, w), now
        c = self.config
        self._history = {y: p for y, p in self._history.items() if (now-p[2])*1000 <= c.memory_ms}
        self._widths = {y: p for y, p in self._widths.items()
                        if c.single_side_memory_ms is None or
                        (now-p[1])*1000 <= c.single_side_memory_ms}
        mask = preprocess(frame, c)
        if self.ground_planner is not None:
            ground = self.ground_planner.plan(mask, c)
            y0, y1 = round(c.near_band[0]*h), round(c.near_band[1]*h)
            finish = bool(((mask[y0:y1] > 0).mean(axis=1) >= c.finish_black_ratio).any())
            return VisionResult(
                mode="ground_reference" if ground.valid else "ground_unknown",
                reason=ground.reason, corner=ground.direction in ("right", "left"),
                finish_candidate=finish, turn_direction=ground.direction,
                reference_path=ground.image_path, reference_path_valid=ground.valid,
                path_reason=ground.reason, ground_enabled=True,
                ground_geometry_approximate=self.ground_config.approximate,
                ground_path_mm=ground.path_mm, ground_curvature_per_mm=None,
                ground_boundary_mode=ground.boundary_mode, ground_offset_mm=ground.offset_mm,
                ground_boundaries_image=tuple(tuple((float(u), float(v)) for u, v in
                    self.ground_planner.projector.ground_to_image(boundary)) for boundary in ground.boundaries_mm))
        step = max(1, round(h*c.row_step_ratio))
        bottom, top = round(c.scan_bottom_ratio*(h-1)), round(c.scan_top_ratio*(h-1))
        samples, gap = [], 0
        for y in range(bottom, top-1, -step):
            # 没有近处起点时，不在远处其它路段重新“捡”一条道路。
            if not samples and y < c.near_band[0]*(h-1):
                break
            reference = None
            if samples:
                previous = samples[-1]
                reference = (previous.left_x, previous.right_x)
                if len(samples) >= 2:
                    earlier = samples[-2]
                    ratio = (previous.y-y)/(earlier.y-previous.y)
                    drift = np.clip([(previous.left_x-earlier.left_x)*ratio,
                                     (previous.right_x-earlier.right_x)*ratio],
                                    -w*c.spatial_search_ratio, w*c.spatial_search_ratio)
                    reference = (previous.left_x+float(drift[0]), previous.right_x+float(drift[1]))
            point = self._sample(mask, y, reference, gap)
            if point is None:
                if samples:
                    gap += 1
                    if gap > c.max_gap_steps:
                        break
                continue
            samples.append(point)
            gap = 0
        bands = [[p for p in samples if lo*(h-1) <= p.y <= hi*(h-1)]
                 for lo, hi in (c.near_band, c.far_band)]
        near, far = bands
        near_valid, far_valid = len(near) >= c.min_band_samples, len(far) >= c.min_band_samples
        # 近区失效时不学习新宽度，避免不可信路径污染下一帧。
        if near_valid:
            for p in samples:
                if p.mode == "both":
                    self._history[p.y] = (p.left_x, p.right_x, now)
                    self._widths[p.y] = (p.right_x-p.left_x, now)
        boundary = (self._single_boundary(mask) if not near_valid or
                    (samples and all(p.mode == "inferred" for p in samples)) else ())
        width_age = None
        if boundary:
            inferred = []
            ages = []
            for point in boundary:
                learned = self._widths.get(point.y)
                if learned is None:
                    continue
                width, learned_at = learned
                left, right = ((point.x, point.x+width) if point.side == "left" else
                               (point.x-width, point.x))
                center = (left+right)/2
                if not 0 <= center < w:
                    continue
                inferred.append(LaneSample(point.y, left, right, center, "inferred",
                                           point.side == "left", point.side == "right"))
                ages.append((now-learned_at)*1000)
            # 单边观测持续更新，但推算永远不刷新宽度学习时间。
            if inferred:
                samples = inferred
                bands = [[p for p in samples if lo*(h-1) <= p.y <= hi*(h-1)]
                         for lo, hi in (c.near_band, c.far_band)]
                near, far = bands
                near_valid = len(near) >= c.min_band_samples
                far_valid = len(far) >= c.min_band_samples
                width_age = max(ages)
        origin = w*c.optical_center_ratio
        near_error = _weighted_center(near)-origin if near_valid else 0.0
        far_error = _weighted_center(far)-origin if far_valid else 0.0
        direction = far_error-near_error if near_valid and far_valid else 0.0
        both_count = sum(p.mode == "both" for p in samples)
        inferred_count = len(samples)-both_count
        expected_count = (bottom-top)//step+1
        quality = (both_count+0.35*inferred_count)/expected_count if near_valid else 0.0
        degraded = not far_valid or inferred_count > 0
        reason = ("near_boundary_missing" if not near_valid else
                  "far_boundary_missing" if not far_valid else
                  "single_side_inferred" if inferred_count else "ok")
        if boundary:
            reason = "single_side_width_memory" if near_valid else "single_side_width_unavailable"
        y0, y1 = round(c.near_band[0]*h), round(c.near_band[1]*h)
        finish = bool(((mask[y0:y1] > 0).mean(axis=1) >= c.finish_black_ratio).any())
        corner = near_valid and (abs(near_error) > w*c.corner_error_ratio or
                                 (far_valid and abs(direction) > w*c.corner_error_ratio))
        edge_bands = [[p.x for p in boundary if lo*(h-1) <= p.y <= hi*(h-1)]
                      for lo, hi in (c.near_band, c.far_band)]
        edge_direction = (float(np.median(edge_bands[1])-np.median(edge_bands[0]))
                          if all(len(b) >= c.min_band_samples for b in edge_bands) else None)
        if boundary:
            seeds = [(boundary[0].side, [(p.x, p.y) for p in boundary])]
        else:
            seeds = [("left", [(p.left_x, p.y) for p in samples if p.left_observed]),
                     ("right", [(p.right_x, p.y) for p in samples if p.right_observed])]
        turn = find_corner_reference(mask, seeds, c)
        mode = (("degraded" if degraded else "both") if near_valid else
                "single_side" if boundary else "lost")
        if turn is not None:
            # 不再把横向弯角前的旧宽度中线作为可继续直行的有效结果。
            corner = True
            mode = "corner_reference" if turn.valid else "corner_unknown"
            reason = turn.reason
            near_valid = far_valid = False
            near_error = far_error = direction = quality = 0.0
            samples = []
            both_count = inferred_count = 0
        return VisionResult(valid=near_valid, near_error_px=near_error, far_error_px=far_error,
                            near_valid=near_valid, far_valid=far_valid, corner=bool(corner),
                            finish_candidate=finish, confidence=quality,
                            mode=mode,
                            reason=reason, samples=tuple(samples), direction_error_px=direction,
                            both_count=both_count, inferred_count=inferred_count,
                            boundary_valid=bool(boundary), single_side=boundary[0].side if boundary else "",
                            boundary_samples=boundary, boundary_direction_px=edge_direction,
                            width_age_ms=width_age,
                            turn_direction=turn.direction if turn else "",
                            turn_boundary=turn.boundary if turn else (),
                            reference_path=turn.path if turn else (),
                            reference_path_valid=turn.valid if turn else False,
                            path_reason=turn.reason if turn else "",
                            ground_enabled=self.ground_config.enabled,
                            ground_geometry_approximate=self.ground_config.approximate,
                            ground_path_mm=(), ground_curvature_per_mm=None)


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
        if previous and previous.y-point.y <= max(1, round(h*c.row_step_ratio))*1.5:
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
        if previous and previous.y-point.y <= max(1, round(h*c.row_step_ratio))*1.5:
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


# 早期轮廓工具保留供比较，不参与当前连续边界跟踪。
def find_contours(binary):
    """读取 OpenCV 4 的外部轮廓。"""
    res = cv2.findContours(binary, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    return res[0]


def pick_blob(contours, roi_area, min_area=100, max_area_ratio=0.45):
    """在轮廓里挑一个"最像赛道"的，返回 (cx, cy, contour) 或 None。"""
    best, best_score = None, 0.0
    for c in contours:
        area = cv2.contourArea(c)
        if area < min_area:
            continue
        if area / roi_area > max_area_ratio:      # [P1-5] 太大 = 把地面/阴影吃进来了
            continue
        x, y, w, h = cv2.boundingRect(c)
        if h <= 0 or w / float(h) < 0.15:         # [P1-5] 细长竖条，不像边界
            continue
        m = cv2.moments(c)
        if m["m00"] <= 0:
            continue
        cx = m["m10"] / m["m00"]
        cy = m["m01"] / m["m00"]
        if area > best_score:
            best_score = area
            best = (cx, cy, c)
    return best


def pick_pair(contours, roi_area, center_x, min_area=100, max_area_ratio=0.45):
    """双边界模式：按质心 x 是否在画面中心左边，分成左右两组各取一个。"""
    left = right = None
    for c in contours:
        area = cv2.contourArea(c)
        if area < min_area or area / roi_area > max_area_ratio:
            continue
        m = cv2.moments(c)
        if m["m00"] <= 0:
            continue
        cx = m["m10"] / m["m00"]
        cy = m["m01"] / m["m00"]
        if cx < center_x:
            if left is None or area > left[2]:
                left = (cx, cy, area)
        else:
            if right is None or area > right[2]:
                right = (cx, cy, area)
    return left, right


def pick_side(contours, roi_area, side, center_x, min_area=100, max_area_ratio=0.45):
    """单边模式：只挑指定那一侧的边界轮廓，返回 (cx, cy, contour) 或 None。"""
    best, best_area = None, 0.0
    for c in contours:
        area = cv2.contourArea(c)
        if area < min_area or area / roi_area > max_area_ratio:
            continue
        m = cv2.moments(c)
        if m["m00"] <= 0:
            continue
        cx = m["m10"] / m["m00"]
        cy = m["m01"] / m["m00"]
        on_side = (cx < center_x) if side == "left" else (cx >= center_x)
        if on_side and area > best_area:
            best_area = area
            best = (cx, cy, c)
    return best


def detect_corner(contour, roi_h, angle_min=60, angle_max=115, near_ratio=0.55):
    """在这条边界轮廓上找"直角折点"，返回 (顶点x, 顶点y, 角度) 或 None。

    原理：把轮廓多边形化，看每个顶点的转角。参考算法在轮廓上寻找一定角度范围的折点（尚未实车验证），
    而直道、缓慢弯道的折点在 120 度以上。再要求折点已经"到车跟前"（y 足够大），
    这样远处弯道不会让我们提前打方向。
    """
    peri = cv2.arcLength(contour, True)
    if peri < 40:
        return None
    approx = cv2.approxPolyDP(contour, 0.02 * peri, True)
    pts = approx.reshape(-1, 2)
    n = len(pts)
    if n < 3:
        return None
    best = None
    for i in range(n):
        p = pts[i].astype(float)
        v1 = pts[i - 1].astype(float) - p
        v2 = pts[(i + 1) % n].astype(float) - p
        n1 = float(np.hypot(v1[0], v1[1]))
        n2 = float(np.hypot(v2[0], v2[1]))
        if n1 < 6.0 or n2 < 6.0:          # 太短的边不可信（毛刺）
            continue
        cosv = float((v1[0] * v2[0] + v1[1] * v2[1]) / (n1 * n2))
        cosv = max(-1.0, min(1.0, cosv))
        ang = math.degrees(math.acos(cosv))
        if ang < angle_min or ang > angle_max:
            continue
        if p[1] < roi_h * near_ratio:   # 折点还在远处
            continue
        if best is None or p[1] > best[1]:     # 取离车最近的那个折点
            best = (p[0], p[1], ang)
    return best


def end_line_detected(binary, roi_w, row_from=0.55, width_ratio=0.60):
    """终点线检测：某一行 60% 以上是黑的。返回 True/False。

    只看 ROI 下半部（row_from 以下）：终点线必须已经到车跟前了，
    远处弯道边线收拢、地上一道阴影都会误判，那都是"提前半米停车"的根源。

    实现细节：以前是 `for y in range(y0, h, 6)` 隔行扫，1~2 像素宽的终点横线
    可能整条都落在采样间隔里被漏掉（实测过，会时灵时不灵）。这里改成整段向量化，
    不跳行，代价只是一次 sum(axis=1)，在 640×100 上不到 0.1ms。
    """
    h = binary.shape[0]
    y0 = int(h * row_from)
    band = binary[y0:h]
    if band.size == 0:
        return False
    black_per_row = (band > 0).sum(axis=1)
    return bool((black_per_row > roi_w * width_ratio).any())
