"""Camera-only, same-frame browser comparison. Never imports chassis/control modules."""
import argparse
from collections import deque
from dataclasses import asdict
import importlib.util
import json
from pathlib import Path
import sys
import threading
import time

import cv2
import numpy as np
from flask import Flask, Response, jsonify
import yaml

from .vision import EightNeighborVision
from .replay import line


class Live:
    def __init__(self, source, baseline_dir):
        baseline_dir = Path(baseline_dir).resolve()
        sys.path.insert(0, str(baseline_dir))
        spec = importlib.util.spec_from_file_location('live_current_vision', baseline_dir / 'vision.py')
        module = importlib.util.module_from_spec(spec)
        sys.modules[spec.name] = module
        spec.loader.exec_module(module)
        self.module = module
        self.config = yaml.safe_load((baseline_dir / 'config.yaml').read_text())
        self.current = module.LaneTracker(self.config)
        self.eight = EightNeighborVision()
        self.camera = cv2.VideoCapture(source, cv2.CAP_V4L2)
        self.camera.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        self.camera.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        self.camera.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        self.camera.set(cv2.CAP_PROP_FPS, 25)
        self.camera.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if not self.camera.isOpened():
            raise RuntimeError(f'Cannot open camera {source}')
        self.condition = threading.Condition()
        self.latest = None
        self.sequence = 0
        self.jpeg = None
        self.output_sequence = 0
        self.status = dict(error='等待摄像头画面', updated_at=0)
        self.samples = {key: deque(maxlen=500) for key in ('current', 'eight')}
        self.stop = threading.Event()
        self.started = time.monotonic()
        self.processed = 0
        self.threads = []

    def start(self):
        for target in (self.capture, self.process):
            thread = threading.Thread(target=target, daemon=True)
            thread.start()
            self.threads.append(thread)

    def capture(self):
        while not self.stop.is_set():
            ok, frame = self.camera.read()
            if not ok:
                with self.condition:
                    self.status.update(error='摄像头读取失败')
                self.stop.wait(.1)
                continue
            with self.condition:
                self.sequence += 1
                self.latest = (self.sequence, time.monotonic(), frame)
                self.condition.notify_all()

    def process(self):
        sequence = -1
        while not self.stop.is_set():
            with self.condition:
                self.condition.wait_for(lambda: self.stop.is_set() or
                                        (self.latest is not None and self.latest[0] != sequence), timeout=1)
                if self.latest is None or self.latest[0] == sequence:
                    continue
                sequence, captured, frame = self.latest
            try:
                t = time.perf_counter()
                current = self.current.analyze(frame, now=captured)
                elapsed = (time.perf_counter() - t) * 1000
                eight = self.eight.analyze(frame, now=captured)
                a, b = asdict(current), eight
                a['algorithm_ms'] = elapsed
                # Drawing/encoding is outside both algorithm timers.
                panels = [cv2.resize(frame, (640, 480)),
                          self.module.draw_result(frame, current, self.config)]
                view = cv2.resize(frame, (640, 480))
                for side, color in (('left', (0, 0, 255)), ('right', (255, 120, 0))):
                    line(view, eight[side + '_boundary_image'], color, 2, 2)
                line(view, eight['reference_path'], (255, 255, 0), 3, 2)
                panels.append(view)
                for panel, title in zip(panels, ('RAW CAMERA', 'CURRENT / VISION ONLY', '8-NEIGHBOR / VISION ONLY')):
                    cv2.rectangle(panel, (0, 0), (640, 27), (20, 20, 20), -1)
                    cv2.putText(panel, title, (8, 20), 0, .55, (255, 255, 255), 1)
                ok, encoded = cv2.imencode('.jpg', cv2.hconcat(panels),
                                           [cv2.IMWRITE_JPEG_QUALITY, 75])
                if not ok:
                    raise RuntimeError('JPEG encoding failed')
                self.processed += 1
                summary = {}
                for key, row in (('current', a), ('eight', b)):
                    self.samples[key].append(row['algorithm_ms'])
                    timing = np.asarray(self.samples[key])
                    summary[key] = {k: row.get(k) for k in (
                        'mode', 'reference_path_valid', 'near_valid', 'far_valid',
                        'finish_candidate', 'finish_confirmed', 'finish_event',
                        'turn_direction', 'turn_memory', 'observed_turn', 'lookahead_mm',
                        'effective_lookahead_mm', 'reason', 'algorithm_ms')}
                    summary[key]['timing_last_500'] = dict(count=len(timing), mean_ms=float(timing.mean()),
                                                          p95_ms=float(np.percentile(timing, 95)), max_ms=float(timing.max()))
                with self.condition:
                    self.jpeg = encoded.tobytes()
                    self.output_sequence = sequence
                    self.status = dict(error=None, updated_at=time.time(), frame=sequence,
                                       processed_frames=self.processed,
                                       processed_fps=self.processed / (time.monotonic() - self.started),
                                       capture_age_ms=(time.monotonic() - captured) * 1000,
                                       algorithms=summary, motor_control=False,
                                       geometry=dict(eight=dict(self.eight.config['camera'],
                                                               lane_width_mm=self.eight.config['track']['lane_width_mm']),
                                                     current=self.config.get('ground', {})))
                    self.condition.notify_all()
            except Exception as error:
                with self.condition:
                    self.status.update(error=str(error))
                self.stop.wait(.2)

    def stream(self):
        sequence = -1
        while not self.stop.is_set():
            with self.condition:
                self.condition.wait_for(lambda: self.stop.is_set() or
                                        (self.jpeg is not None and self.output_sequence != sequence), timeout=1)
                if self.jpeg is None or sequence == self.output_sequence:
                    continue
                sequence, jpeg = self.output_sequence, self.jpeg
            yield b'--frame\r\nContent-Type: image/jpeg\r\n\r\n' + jpeg + b'\r\n'

    def close(self):
        self.stop.set()
        with self.condition:
            self.condition.notify_all()
        for thread in self.threads:
            thread.join(timeout=2)
        self.camera.release()


PAGE = '''<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>摄像头实时视觉验收</title><style>body{background:#111820;color:#e0edf5;font:16px system-ui;margin:20px}img{width:100%;height:auto}pre{white-space:pre-wrap;background:#1c2933;padding:16px}#health{color:#7edcb7}h1{font-size:24px}</style>
<h1>摄像头实时检测 · 双算法同帧对比</h1><p>左：原图　中：当前正式算法　右：八邻域算法。只做视觉，无底盘控制。几何参数尚未标定。</p>
<p id="health">连接中…</p><img src="/stream" alt="实时原图与两套轨迹"><pre id="stats"></pre>
<script>async function update(){try{const r=await fetch('/api/status',{cache:'no-store'});const s=await r.json();const stale=Date.now()/1000-s.updated_at>3;document.querySelector('#health').textContent=s.error|| (stale?'画面已过期，请检查摄像头':`实时 · 帧 ${s.frame} · ${s.processed_fps.toFixed(1)} FPS · 数据龄 ${s.capture_age_ms.toFixed(0)} ms`);document.querySelector('#stats').textContent=JSON.stringify(s,null,2)}catch(e){document.querySelector('#health').textContent='连接断开：'+e}setTimeout(update,1000)}update();</script></html>'''


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=int, default=8)
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=5010)
    parser.add_argument('--baseline-dir', type=Path, default=Path(__file__).resolve().parents[1] / 'car_ws')
    args = parser.parse_args()
    cv2.setNumThreads(1)
    live = Live(args.source, args.baseline_dir)
    app = Flask(__name__)
    app.add_url_rule('/', endpoint='home', view_func=lambda: PAGE)
    app.add_url_rule('/api/status', endpoint='status', view_func=lambda: jsonify(live.status))
    app.add_url_rule('/stream', endpoint='stream', view_func=lambda: Response(live.stream(), mimetype='multipart/x-mixed-replace; boundary=frame'))
    live.start()
    try:
        app.run(host=args.host, port=args.port, threaded=True, debug=False, use_reloader=False)
    finally:
        live.close()


if __name__ == '__main__':
    main()
