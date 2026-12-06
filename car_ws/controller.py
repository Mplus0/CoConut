"""近区横向偏差+远区方向偏差，输出物理左右轮mm/s；不访问硬件。"""
from dataclasses import dataclass, fields
import math


@dataclass(frozen=True)
class WheelTargets:
    left_mm_s: int = 0
    right_mm_s: int = 0


@dataclass(frozen=True)
class ControllerConfig:
    cruise_mm_s: float = 150
    corner_mm_s: float = 80
    uncertain_mm_s: float = 40
    kp_near: float = 0.45  # mm/s per pixel，统一到320px宽；待实车调整
    kp_far: float = 0.20   # 作用于远偏差-近偏差，不重复计算横移
    wheel_limit_mm_s: float = 500
    max_turn_ratio: float = 0.85
    min_reference_mm: float = 60
    min_reliability: float = 0.25
    lost_stop_ms: float = 160

    def __post_init__(self):
        if any(not isinstance(getattr(self, f.name), (int, float)) or
               not math.isfinite(getattr(self, f.name)) for f in fields(self)):
            raise ValueError('控制参数须为有限数值，不能为null')
        if not 0 < self.uncertain_mm_s <= self.corner_mm_s <= self.cruise_mm_s <= self.wheel_limit_mm_s <= 500:
            raise ValueError('速度须满足0<不可靠<=弯道<=巡航<=轮速上限<=500')
        if min(self.kp_near, self.kp_far) < 0 or not 0 < self.max_turn_ratio <= 1:
            raise ValueError('增益非负，转向比例须在(0,1]')
        if not 0 <= self.min_reliability <= 1 or self.min_reference_mm <= 0 or self.lost_stop_ms <= 0:
            raise ValueError('无效的参考可靠性或丢线期限')

    @classmethod
    def from_mapping(cls, config):
        if isinstance(config, cls):
            return config
        values = config.get('controller', config)
        return cls(**{f.name: values[f.name] for f in fields(cls) if f.name in values})


def usable_reference(result, config):
    if result is None:
        return False
    values = (result.near_error_px, result.effective_lookahead_mm, result.reference_reliability)
    return (all(math.isfinite(v) for v in values) and result.reference_path_valid and
            result.near_valid and result.effective_lookahead_mm >= config.min_reference_mm and
            result.reference_reliability >= config.min_reliability)


def compute_targets(vision_result, config, frame_width=640) -> WheelTargets:
    cfg = ControllerConfig.from_mapping(config)
    if not math.isfinite(frame_width) or frame_width <= 0:
        raise ValueError('图像宽度无效')
    r = vision_result
    if not usable_reference(r, cfg):
        return WheelTargets()
    if not r.control_reference_valid:
        base = cfg.uncertain_mm_s
    elif r.mode in ('approach', 'turn_left', 'turn_right', 'recovery') or r.corner:
        base = cfg.corner_mm_s
    else:
        base = cfg.cruise_mm_s
    scale = 320.0 / frame_width
    near = r.near_error_px * scale
    direction = (r.far_error_px - r.near_error_px) * scale if r.far_valid else 0.
    if not math.isfinite(direction):
        return WheelTargets()
    turn = cfg.kp_near * near + cfg.kp_far * direction
    turn = max(-base * cfg.max_turn_ratio, min(base * cfg.max_turn_ratio, turn))
    left, right = base + turn, base - turn
    # 等比例缩放保留左右比值；本固件不支持负轮速。
    factor = min(1., cfg.wheel_limit_mm_s / max(left, right))
    return WheelTargets(round(left * factor), round(right * factor))
