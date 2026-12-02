#!/usr/bin/env python3
"""Forward full camera frames to a browser; no vision processing or serial I/O."""
import argparse
import threading
import time

import cv2
from flask import Flask, Response


class CameraStream:
    """One capture worker shared by all browser clients."""
    def __init__(self, source, width, height, fps, quality):
        self.cap = cv2.VideoCapture(source, cv2.CAP_V4L2)
        if not self.cap.isOpened():
            self.cap.release()
            raise RuntimeError("Cannot open camera %r" % source)
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        self.cap.set(cv2.CAP_PROP_FPS, fps)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self.fps = fps
        self.quality = quality
        self.condition = threading.Condition()
        self.stopped = threading.Event()
        self.jpeg = None
        self.sequence = 0
        self.worker = None
        # Fail visibly before starting the HTTP server.
        for _ in range(10):
            ok, frame = self.cap.read()
            if ok and frame is not None:
                self.jpeg = self.encode(frame)
                self.sequence = 1
                print("Camera %r: %dx%d" % (source, frame.shape[1], frame.shape[0]),
                      flush=True)
                break
            time.sleep(0.1)
        if self.jpeg is None:
            self.cap.release()
            raise RuntimeError("Camera opened but no frame received; check camera use/format")

    def encode(self, frame):
        ok, data = cv2.imencode(".jpg", frame,
                               [cv2.IMWRITE_JPEG_QUALITY, self.quality])
        if not ok:
            raise RuntimeError("JPEG encoding failed")
        return data.tobytes()

    def start(self):
        self.worker = threading.Thread(target=self.capture, daemon=True)
        self.worker.start()

    def capture(self):
        failures = 0
        try:
            while not self.stopped.is_set():
                begin = time.monotonic()
                ok, frame = self.cap.read()
                if not ok or frame is None:
                    failures += 1
                    if failures >= 30:
                        print("Camera disconnected or read failed 30 times", flush=True)
                        break
                    self.stopped.wait(0.1)
                    continue
                failures = 0
                jpeg = self.encode(frame)
                with self.condition:
                    self.jpeg = jpeg
                    self.sequence += 1
                    self.condition.notify_all()
                self.stopped.wait(max(0, 1.0 / self.fps - (time.monotonic() - begin)))
        finally:
            self.cap.release()
            self.stopped.set()
            with self.condition:
                self.condition.notify_all()

    def frames(self):
        previous = -1
        while not self.stopped.is_set():
            with self.condition:
                self.condition.wait_for(
                    lambda: self.stopped.is_set() or self.sequence != previous)
                if self.stopped.is_set():
                    break
                previous, jpeg = self.sequence, self.jpeg
            yield (b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" +
                   jpeg + b"\r\n")

    def close(self):
        self.stopped.set()
        with self.condition:
            self.condition.notify_all()
        if self.worker is None:
            self.cap.release()
        else:
            self.worker.join(timeout=3)


def create_app(camera):
    app = Flask(__name__)

    @app.get("/")
    def index():
        return ('<!doctype html><html><head><meta charset="utf-8">'
                '<meta name="viewport" content="width=device-width,initial-scale=1">'
                '<title>X3 Camera Preview</title></head>'
                '<body style="margin:0;background:#151515;color:#eee;text-align:center">'
                '<h2>X3 Camera Preview</h2>'
                '<img src="/video" alt="Camera stream" style="max-width:100%;height:auto">'
                '</body></html>')

    @app.get("/video")
    def video():
        if camera.stopped.is_set():
            return "Camera stream unavailable; restart the tool.\n", 503
        return Response(camera.frames(),
                        mimetype="multipart/x-mixed-replace; boundary=frame",
                        headers={"Cache-Control": "no-store"})

    return app


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--camera", default="8", help="Camera index or /dev/video path")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=5001)
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--fps", type=float, default=20)
    parser.add_argument("--quality", type=int, default=85, help="JPEG quality, 1-100")
    args = parser.parse_args()
    if min(args.width, args.height, args.fps) <= 0:
        parser.error("width, height and fps must be positive")
    if not 1 <= args.quality <= 100 or not 1 <= args.port <= 65535:
        parser.error("quality must be 1-100 and port must be 1-65535")
    source = int(args.camera) if args.camera.isdigit() else args.camera
    camera = None
    try:
        camera = CameraStream(source, args.width, args.height, args.fps, args.quality)
        camera.start()
        print("Open http://<X3-IP>:%d/ in a browser; Ctrl+C to exit." % args.port,
              flush=True)
        create_app(camera).run(host=args.host, port=args.port, threaded=True,
                               debug=False, use_reloader=False)
    except (RuntimeError, OSError) as exc:
        parser.exit(1, "Error: %s\n" % exc)
    finally:
        if camera is not None:
            camera.close()


if __name__ == "__main__":
    main()
