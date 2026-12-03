"""TODO: 近/远偏差转左右轮速；直道/弯道/不可靠三档速度。

右偏差为正：left=base+turn，right=base-turn。单位mm/s。
此模块不发送串口、不决定是否起步，丢线计时交给mission。
"""
from dataclasses import dataclass


@dataclass(frozen=True)
class WheelTargets:
    left_mm_s: int = 0
    right_mm_s: int = 0


def compute_targets(vision_result, config) -> WheelTargets:
    raise NotImplementedError("近/远偏差控制及轮速限幅尚未实现")
