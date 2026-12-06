"""独立采集线程，只保留最新原图；时间戳为read完成时刻，不冒充曝光时间。"""
from dataclasses import dataclass
import threading
import time
from typing import Any
import cv2


@dataclass(frozen=True)
class CameraFrame:
    image: Any
    captured_at: float
    sequence: int


class Camera:
    def __init__(self, config=None):
        self.config = (config or {}).get('camera', config or {})
        self.condition = threading.Condition()
        self.stop = threading.Event()
        self.frame = None
        self.error = ''
        self.cap = None
        self.thread = None

    def start(self):
        if self.thread is not None:
            raise RuntimeError('采集已启动')
        c = self.config
        source = c.get('source', 8)
        self.cap = cv2.VideoCapture(source, cv2.CAP_V4L2 if isinstance(source, int) else cv2.CAP_ANY)
        if not self.cap.isOpened():
            self.cap.release()
            raise RuntimeError(f'无法打开摄像头{source}')
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, c.get('width', 640))
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, c.get('height', 480))
        self.cap.set(cv2.CAP_PROP_FPS, c.get('fps', 25))
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self.thread = threading.Thread(target=self._capture, name='camera', daemon=True)
        self.thread.start()
        return self

    def _capture(self):
        sequence = 0
        while not self.stop.is_set():
            try:
                ok, image = self.cap.read()
                if not ok:
                    raise RuntimeError('摄像头读取失败')
                sequence += 1
                with self.condition:
                    self.frame = CameraFrame(image, time.monotonic(), sequence)
                    self.error = ''
                    self.condition.notify_all()
            except Exception as error:
                with self.condition:
                    self.error = str(error)
                self.stop.wait(.02)

    def latest(self):
        with self.condition:
            return self.frame

    def wait(self, previous, timeout=.1):
        with self.condition:
            self.condition.wait_for(lambda: self.stop.is_set() or
                                    (self.frame is not None and self.frame.sequence != previous), timeout)
            return self.frame

    def close(self):
        self.stop.set()
        with self.condition:
            self.condition.notify_all()
        if self.thread is not None:
            self.thread.join(timeout=1)
        # 某些V4L2驱动read可能阻塞；停止发送由独立控制线程负责，不等采集退出。
        if self.cap is not None and (self.thread is None or not self.thread.is_alive()):
            self.cap.release()
