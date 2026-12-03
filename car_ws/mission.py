"""TODO: 唯一比赛决策入口，协调视觉、语音和底盘反馈。

等待→行驶→减速→锁存停车；持续丢线/故障进入锁存停车。
负责离开起点、终点连续确认、车身冲线余量和语音接管。
收到图像或连接恢复不能自动起步，应答对应实际接受的命令。
"""
from enum import Enum


class MissionState(Enum):
    IDLE = "idle"
    RUNNING = "running"
    STOPPING = "stopping"
    STOPPED = "stopped"
    FAULT = "fault"


class Mission:
    def __init__(self):
        self.state = MissionState.IDLE

    def update(self, vision_result, telemetry, voice_event, now):
        raise NotImplementedError("比赛流程尚未实现，不能生成控车动作")
