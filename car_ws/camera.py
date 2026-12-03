"""TODO: 独立采集线程，提供带单调时间戳的最新原始画面。

可复用tools/camera_preview.py的V4L2初始化、MJPG和清理逻辑。
应用采集不绑定JPEG编码或浏览器请求，主循环须能识别画面冻结。
"""
from dataclasses import dataclass
from typing import Any


@dataclass(frozen=True)
class CameraFrame:
    image: Any
    captured_at: float
    sequence: int


class Camera:
    def start(self):
        raise NotImplementedError("后台原始图像采集尚未接入")

    def latest(self) -> CameraFrame:
        raise NotImplementedError("需要返回最新画面及采集时间")

    def close(self):
        raise NotImplementedError("需要停止线程并释放摄像头")
