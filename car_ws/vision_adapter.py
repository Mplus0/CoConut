"""Adapt unchanged eight-neighbour observations to the motion-control contract."""
from dataclasses import dataclass
from pathlib import Path
import math
import sys

import numpy as np


@dataclass(frozen=True)
class ControlReference:
    reference_path_valid: bool = False
    near_valid: bool = False
    far_valid: bool = False
    near_error_px: float = 0.
    far_error_px: float = 0.
    effective_lookahead_mm: float = 0.
    reference_reliability: float = 0.
    control_reference_valid: bool = False
    mode: str = 'lost'
    corner: bool = False
    finish_candidate: bool = False
    finish_confirmed: bool = False
    finish_event: bool = False
    ground_geometry_approximate: bool = True
    start_gap_mm: object = None
    reason: str = 'no_reference'


class EightNeighborAdapter:
    backend = 'eight_neighbor'

    def __init__(self, config, config_dir=None):
        # main.py is also invoked as a script, with car_ws rather than repo on sys.path.
        root = Path(__file__).resolve().parents[1]
        if str(root) not in sys.path:
            sys.path.insert(0, str(root))
        from vision_8neighbor.vision import EightNeighborVision, load_config
        selection = config.get('visual_backend', {})
        path = Path(selection.get('config', '../vision_8neighbor/config.yaml'))
        if not path.is_absolute():
            path = Path(config_dir or Path(__file__).resolve().parent) / path
        self.engine = EightNeighborVision(load_config(path))
        self.max_gap = float(selection.get('max_start_gap_mm', 120))
        self.min_lookahead = float(config.get('vision', {}).get('min_control_lookahead_mm', 120))
        if not all(math.isfinite(v) and v > 0 for v in (self.max_gap, self.min_lookahead)):
            raise ValueError('八邻域近端间隔与控制前视上限/门限必须为正有限数')

    def adapt(self, row, frame_width):
        flags = dict(finish_candidate=bool(row.get('finish_candidate')),
                     finish_confirmed=bool(row.get('finish_confirmed')),
                     finish_event=bool(row.get('finish_event')),
                     ground_geometry_approximate=bool(row.get('geometry_approximate', True)),
                     start_gap_mm=(row.get('start_gap_mm') if isinstance(row.get('start_gap_mm'), (int, float)) and math.isfinite(row['start_gap_mm']) else None),
                     reason=row.get('reason', 'no_reference'))
        def invalid(reason):
            return ControlReference(**dict(flags, reason=reason))
        if not row.get('reference_path_valid'):
            return invalid(flags['reason'])
        p = np.asarray(row.get('ground_path_mm', []), dtype=float)
        uv = np.asarray(row.get('reference_path', []), dtype=float)
        gap, confidence = row.get('start_gap_mm'), row.get('confidence', 0.)
        if (p.ndim != 2 or p.shape[1:] != (2,) or len(p) < 2 or uv.shape != p.shape or
                not np.isfinite(p).all() or not np.isfinite(uv).all() or
                gap is None or not math.isfinite(gap) or gap < 0 or gap > self.max_gap or
                not math.isfinite(confidence)):
            return invalid('invalid_geometry_or_start_gap')
        arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))]
        height = self.engine.config['image']['height']
        indices = np.flatnonzero((uv[:, 1] >= .55*(height-1)) & (uv[:, 1] <= .78*(height-1)))
        near_valid = bool(row.get('near_valid') and len(indices) >= 2 and
                          arc[indices[-1]]-arc[indices[0]] >= 8.)
        near, far = row.get('near_preview_mm'), row.get('far_preview_mm')
        def error(point):
            if point is None:
                return None
            point = np.asarray(point, float)
            if point.shape != (2,) or not np.isfinite(point).all():
                return None
            pixel = self.engine.projection.to_image([point])[0]
            if not np.isfinite(pixel).all() or not (0 <= pixel[0] < self.engine.projection.w and 0 <= pixel[1] < height):
                return None
            # Engine uses 320px; controller expects input-frame pixels and normalizes once.
            return float((pixel[0]-(self.engine.projection.w-1)/2) * frame_width/self.engine.projection.w)
        ne, fe = error(near), error(far)
        near_valid = near_valid and ne is not None
        far_valid = bool(row.get('far_valid') and fe is not None)
        lookahead = float(arc[-1]-arc[indices[0]]) if near_valid else 0.
        reliability = float(np.clip(confidence, 0., 1.))  # engine already discounts short paths
        mode = row.get('mode', 'lost')
        return ControlReference(
            reference_path_valid=True, near_valid=near_valid, far_valid=far_valid,
            near_error_px=ne if ne is not None else 0., far_error_px=fe if fe is not None else 0.,
            effective_lookahead_mm=lookahead, reference_reliability=reliability,
            control_reference_valid=bool(near_valid and far_valid and lookahead >= self.min_lookahead and reliability >= .5),
            mode=mode, corner=bool(row.get('observed_turn') or mode in ('turn_left', 'turn_right', 'recovery')),
            **flags)

    def analyze(self, frame, now=None):
        return self.adapt(self.engine.analyze(frame, now=now), frame.shape[1])


def create_tracker(config, config_dir=None):
    backend = config.get('visual_backend', {}).get('name', 'eight_neighbor')
    if backend == 'eight_neighbor':
        return EightNeighborAdapter(config, config_dir)
    if backend == 'legacy':
        from vision import LaneTracker
        return LaneTracker(config)
    raise ValueError(f'未知视觉后端: {backend}')
