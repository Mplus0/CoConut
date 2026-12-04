#!/usr/bin/env python3
"""浏览器人工验收双边巡线：原图/标注/二值图、状态和证据截图；不连接串口。"""
import argparse
from collections import deque
from dataclasses import asdict
from datetime import datetime
import json
from pathlib import Path
import sys
import threading
import time
from uuid import uuid4

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import cv2
from flask import Flask, Response, jsonify
import yaml
from vision import LaneTracker, VisionConfig, draw_result, preprocess

APP_ROOT = Path(__file__).resolve().parents[1]


class AcceptanceViewer:
    def __init__(self, source, config, *, live=True, output_dir=None, fps=20, quality=80):
        if fps <= 0 or not 1 <= quality <= 100:
            raise ValueError("fps须为正数，JPEG质量须为1～100")
        self.config = config
        self.vision_config = VisionConfig.from_mapping(config)
        self.tracker = LaneTracker(config)
        self.live = live
        self.static = not live and Path(str(source)).suffix.lower() in (".png", ".jpg", ".jpeg", ".bmp")
        self.source_kind = "camera" if live else "image" if self.static else "video"
        self.fps, self.quality = fps, quality
        self.output_dir = Path(output_dir) if output_dir else APP_ROOT/"data/logs/vision_acceptance"
        self.session = datetime.now().strftime("%Y%m%d-%H%M%S")+"-"+uuid4().hex[:6]
        self.condition = threading.Condition()
        self.stopped = threading.Event()
        self.worker = None
        self.cap = None
        self.image = None
        self.finished = False
        self.error = None
        self.sequence = 0
        self.latest = None
        self.jpegs = {}
        self.history = deque()
        self.total = self.valid_count = self.both_count = 0
        self._reset_requested = False
        self.source_fps = fps
        if self.static:
            self.image = cv2.imread(str(source))
            if self.image is None:
                raise ValueError("无法读取图片："+str(source))
        else:
            backend = cv2.CAP_V4L2 if live and sys.platform.startswith("linux") else cv2.CAP_ANY
            self.cap = cv2.VideoCapture(source, backend)
            if not self.cap.isOpened():
                self.cap.release()
                raise ValueError("无法打开摄像头/录像："+str(source))
            if live:
                camera = config.get("camera", {})
                self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
                self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, camera.get("width", 640))
                self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, camera.get("height", 480))
                self.cap.set(cv2.CAP_PROP_FPS, fps)
                self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            source_fps = self.cap.get(cv2.CAP_PROP_FPS)
            self.source_fps = source_fps if 0 < source_fps <= 240 else fps

    def _encode(self, frame):
        ok, data = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
        if not ok:
            raise ValueError("JPEG编码失败")
        return data.tobytes()

    def start(self):
        self.worker = threading.Thread(target=self._run, name="vision-acceptance", daemon=True)
        self.worker.start()

    def _run(self):
        index = 0
        try:
            while not self.stopped.is_set():
                begin = time.monotonic()
                if self.static:
                    frame = self.image.copy()
                else:
                    ok, frame = self.cap.read()
                    if not ok or frame is None:
                        if self.live or index == 0:
                            raise ValueError("摄像头断流或没有有效画面")
                        break
                captured_at = time.monotonic()
                with self.condition:
                    reset = self._reset_requested
                    self._reset_requested = False
                    if reset:
                        self.history.clear()
                        self.total = self.valid_count = self.both_count = 0
                if reset:
                    self.tracker.reset()
                source_time = captured_at if self.live or self.static else index/self.source_fps
                result = self.tracker.analyze(frame, now=source_time)
                overlay = draw_result(frame, result, self.vision_config)
                mask = preprocess(frame, self.vision_config)
                processing_ms = (time.monotonic()-captured_at)*1000
                jpegs = {"raw": self._encode(frame), "overlay": self._encode(overlay), "mask": self._encode(mask)}
                if self.tracker.ground_planner is not None:
                    jpegs["ground"] = self._encode(self.tracker.ground_planner.birdseye)
                with self.condition:
                    self.sequence += 1
                    self.total += 1
                    self.valid_count += int(result.valid)
                    self.both_count += int(result.mode == "both")
                    self.history.append((captured_at, result.valid, result.mode, result.near_error_px,
                                         result.reference_path_valid))
                    while self.history and captured_at-self.history[0][0] > 10:
                        self.history.popleft()
                    self.latest = {"frame": self.sequence, "captured_at": captured_at,
                                   "source_time_s": source_time, "processing_ms": processing_ms,
                                   "width": frame.shape[1], "height": frame.shape[0],
                                   "result": asdict(result)}
                    self.jpegs = jpegs
                    self.condition.notify_all()
                index += 1
                if self.static:
                    # 静态图只算一次，不能伪造帧率和重复样本。重置按钮可重新算。
                    with self.condition:
                        self.condition.wait_for(lambda: self.stopped.is_set() or self._reset_requested)
                    continue
                rate = self.fps if self.live else min(self.fps, self.source_fps)
                self.stopped.wait(max(0, 1/rate-(time.monotonic()-begin)))
        except Exception as exc:
            with self.condition:
                self.error = str(exc)
        finally:
            if self.cap is not None:
                self.cap.release()
            with self.condition:
                self.finished = True
                self.condition.notify_all()

    def _status_locked(self):
        latest = self.latest
        age_ms = (time.monotonic()-latest["captured_at"])*1000 if latest else None
        stale = latest is None or (not self.static and not self.finished and age_ms > 500)
        now = time.monotonic()
        history = [p for p in self.history if self.static or now-p[0] <= 10]
        elapsed = history[-1][0]-history[0][0] if len(history) > 1 else 0
        near = [p[3] for p in history if p[1]]
        fps = (len(history)-1)/elapsed if elapsed > 0 and not self.static else None
        window = {"samples": len(history), "seconds": elapsed,
                  "valid_ratio": sum(p[1] for p in history)/len(history) if history else 0,
                  "both_ratio": sum(p[2] == "both" for p in history)/len(history) if history else 0,
                  "reference_ratio": sum(p[4] for p in history)/len(history) if history else 0,
                  "near_range_px": max(near)-min(near) if near else None}
        return {"source_kind": self.source_kind, "finished": self.finished,
                "error": self.error, "stale": stale, "age_ms": age_ms,
                "effective_valid": bool(latest and latest["result"]["valid"] and not stale and not self.error and not self.finished),
                "effective_reference_valid": bool(latest and latest["result"]["reference_path_valid"] and
                                                  not stale and not self.error and not self.finished),
                "fps": fps, "total": self.total, "window": window, "latest": latest}

    def status(self):
        with self.condition:
            return self._status_locked()

    def stream(self, kind):
        previous = -1
        while not self.stopped.is_set():
            with self.condition:
                self.condition.wait_for(lambda: self.sequence != previous or self.finished or self.stopped.is_set(), timeout=1)
                if self.stopped.is_set():
                    break
                if self.sequence == previous:
                    if self.finished:
                        break
                    continue
                previous = self.sequence
                jpeg = self.jpegs.get(kind)
            if jpeg:
                yield b"--frame\r\nContent-Type: image/jpeg\r\n\r\n"+jpeg+b"\r\n"

    def reset(self):
        with self.condition:
            if self.finished or self.stopped.is_set():
                raise ValueError("输入已结束，须重新启动工具")
            self._reset_requested = True
            self.condition.notify_all()

    def snapshot(self):
        with self.condition:
            status = self._status_locked()
            if self.latest is None:
                raise ValueError("尚无可保存画面")
            # 原图、标注、mask和状态均来自同一帧。
            images = dict(self.jpegs)
        directory = self.output_dir/self.session/(datetime.now().strftime("%H%M%S-%f")+"-"+uuid4().hex[:4])
        directory.mkdir(parents=True, exist_ok=False)
        for kind, jpeg in images.items():
            (directory/(kind+".jpg")).write_bytes(jpeg)
        (directory/"status.json").write_text(json.dumps(status, ensure_ascii=False, indent=2), encoding="utf-8")
        (directory/"config.yaml").write_text(yaml.safe_dump(self.config, allow_unicode=True, sort_keys=False), encoding="utf-8")
        return str(directory)

    def close(self):
        self.stopped.set()
        with self.condition:
            self.condition.notify_all()
        if self.worker is None and self.cap is not None:
            self.cap.release()
        if self.worker is not None:
            self.worker.join(timeout=3)


PAGE = '''<!doctype html><html lang="zh-CN"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>双边巡线人工验收</title>
<style>
body{font:16px system-ui;margin:20px;background:#111827;color:#e5e7eb}h1{font-size:24px}
.cards{display:grid;grid-template-columns:repeat(auto-fit,minmax(300px,1fr));gap:14px}
section{background:#1f2937;padding:12px;border-radius:8px}img{width:100%;display:block}
button{padding:10px 16px;margin:6px;border:0;border-radius:5px;cursor:pointer}
#health{padding:12px;background:#92400e;margin:12px 0}#metrics{line-height:1.8}
.bad #health{background:#991b1b}.bad img[alt="标注画面"]{opacity:.4}.good #health{background:#065f46}
small{color:#cbd5e1}#message{overflow-wrap:anywhere}table{border-collapse:collapse;width:100%}
td,th{border:1px solid #4b5563;padding:8px;text-align:left}details{margin:20px 0}
</style><body><h1>双边巡线 · 人工验收</h1>
<p>只处理摄像头/录像，不连接底盘。红点＝左内沿，蓝点＝右内沿，绿线＝双边中线，橙色＝单边推算，紫线＝连接当前边界的弯角，青线＝图像内转弯参考路径，灰色竖线＝相机参考中心。</p>
<div id="health">等待数据</div><div id="metrics">尚无结果</div>
<button onclick="act('/reset')">重新选线并清空统计</button><button onclick="act('/snapshot')">保存当前验收证据</button>
<p id="message"></p><small>换场景或重新摆车后点“重新选线”。近10秒统计仅供辅助；质量分数高不代表识别正确。</small>
<div class="cards"><section><h2>原始画面</h2><img src="/stream/raw" alt="原始画面"></section>
<section><h2>识别与中线</h2><img src="/stream/overlay" alt="标注画面"></section>
<section><h2>二值图</h2><img src="/stream/mask" alt="黑边在二值图中显示为白色"></section>
<section id="ground-panel" hidden><h2>地面鸟瞰（前方朝上）</h2><img src="/stream/ground" alt="地面投影"><small>黑色＝观测黑区，白色＝观测空白区，灰色＝相机看不到；青色＝候选路径。估计内参下距离仅作参考，不含整车包络验证。</small></section></div>
<details open><summary>状态解释与人工检查</summary><table><tr><th>状态</th><th>预期行为</th></tr>
<tr><td>双边 BOTH</td><td>两侧点贴住朝向白色车道的内沿，绿线走在它们中间。</td></tr>
<tr><td>降级 DEGRADED</td><td>一侧推算显示橙色，或远处无效；不应解释成完整双边识别。</td></tr>
<tr><td>单边 SINGLE_SIDE</td><td>红/蓝线为实际看见的单侧内沿；没有近期双边宽度时不画中线，不提供有效中线偏差。先在同机位双边路段建立宽度。</td></tr>
<tr><td>弯道 CORNER_REFERENCE</td><td>紫线沿拐角继续，青色参考线应在白路面内绕弯。仅为图像候选路径，未接入控车；不再显示旧直行中线。</td></tr>
<tr><td>弯道不确定 CORNER_UNKNOWN</td><td>出口方向冲突、空间不足或路径被黑区阻挡；不生成参考路径。</td></tr>
<tr><td>地面 GROUND_REFERENCE</td><td>紫线为道路侧内沿；双边直接取中心，单边按地面距离向白路面偏移，青线为平滑后的轨迹。未标定时毫米尺度为近似值，未接入控车。</td></tr>
<tr><td>地面不确定 GROUND_UNKNOWN</td><td>可见范围不足、起点被挡、出口不明确或空间不足；不沿用旧直行中线。</td></tr>
<tr><td>丢失 LOST</td><td>近处不足以判断中线；数值0不能解释为居中。</td></tr>
<tr><td>过期/断流</td><td>顶部变红，画面变暗，旧画面不作为当前有效结果。</td></tr></table>
<p>偏右：道路中心在画面右边，近偏差为正；偏左反之。请保持车头方向不变，仅横向平移车辆验证。</p>
<p>终点检测当前只是候选，不纳入本轮“终点停车通过”判定。浏览器三路画面可能有网络时差，保存证据会取同一帧。</p>
</details><script>
const val=(x,d=1)=>x===null||x===undefined?'—':Number(x).toFixed(d);
function health(text,level='bad'){document.body.className=level;document.getElementById('health').textContent=text;}
async function poll(){try{const r=await fetch('/status',{cache:'no-store'});if(!r.ok)throw Error('HTTP '+r.status);const s=await r.json();
 const v=s.latest?.result,w=s.window;
 if(s.error)health('设备错误：'+s.error);else if(s.finished)health('回放已结束：当前显示为最后一帧，不是实时画面');
 else if(s.stale)health('画面过期或等待输入：不得作为有效识别');else if(s.source_kind==='image')health('静态图片检查（无实时帧率）：'+(v?.mode||'等待'),v?.valid?'good':v?.boundary_valid||v?.reference_path_valid?'warn':'bad');
 else if(v?.mode==='ground_reference')health('地面候选：'+({right:'右转',left:'左转',straight:'直行'}[v.turn_direction]||'待确认')+' / '+(v.ground_geometry_approximate?'内参未标定，距离为估计':'已提供内参')+' / 未接入控车','warn');
 else if(v?.mode==='ground_unknown')health('地面路径不可用：'+v.path_reason,'warn');
 else if(v?.mode==='corner_reference')health('弯道候选：'+(v.turn_direction==='right'?'右转':'左转')+'，青色路径仅供图像验收，未接入控车','warn');
 else if(v?.mode==='corner_unknown')health('弯道路径不确定：'+v.path_reason,'warn');
 else if(v?.mode==='single_side')health('单边 SINGLE_SIDE：已识别'+(v.single_side==='left'?'左':'右')+'边界，缺少宽度依据，中线无效','warn');
 else health(v?.valid?(v.mode==='both'?'双边 BOTH':'降级 DEGRADED'):'丢失 LOST',v?.valid?(v.mode==='both'?'good':'warn'):'bad');
 document.getElementById('ground-panel').hidden=!v?.ground_enabled;
 document.getElementById('metrics').textContent=v?[
 ...(v.ground_enabled?[
 '投影：'+(v.ground_geometry_approximate?'内参未标定':'已提供内参'),
 '地面路径：'+v.ground_path_mm.length+'点（相机垂足坐标，右/前mm）',
 '生成方式：'+({dual_midpoint:'双边取中心',single_left_offset:'左内沿偏移',single_right_offset:'右内沿偏移'}[v.ground_boundary_mode]||'未识别连续内沿'),
 '单边/半宽依据：'+val(v.ground_offset_mm)+' mm（未标定时为估计）'
 ]:[
 '近区域：'+(v.near_valid?val(v.near_error_px)+' px':'无效'),
 '远区域：'+(v.far_valid?val(v.far_error_px)+' px':'无效'),
 '方向趋势：'+(v.near_valid&&v.far_valid?val(v.direction_error_px)+' px':'无效'),
 '单边观测：'+(v.boundary_valid?v.single_side+' / '+v.boundary_samples.length+'点':'—'),
 '单边走向（非中线）：'+(v.boundary_valid?val(v.boundary_direction_px)+' px':'—'),
 '推算宽度年龄：'+val(v.width_age_ms)+' ms','质量：'+val(v.confidence,2),
 '近10秒中线有效率：'+val(w.valid_ratio*100)+'%','双边率：'+val(w.both_ratio*100)+'%',
 '近偏差范围：'+val(w.near_range_px)+' px']),
 '弯道方向：'+(v.turn_direction||'—'),'图像参考路径：'+(v.reference_path_valid?'可显示（未接入控车）':v.path_reason||'—'),
 '当前帧：'+s.latest.frame,'帧龄：'+val(s.age_ms)+' ms',
 '实际处理：'+val(s.fps)+' fps','检测耗时：'+val(s.latest.processing_ms)+' ms',
 '近10秒候选路径率：'+val(w.reference_ratio*100)+'%',
 '样本窗口：'+val(w.seconds)+' s / '+w.samples+'帧',
 '原因：'+v.reason,'终点候选：'+v.finish_candidate].join(' ｜ '):'尚无识别结果';
 }catch(e){health('浏览器连接中断：旧画面无效');}finally{setTimeout(poll,250);}}
async function act(path){try{const r=await fetch(path,{method:'POST'});const s=await r.json();
 document.getElementById('message').textContent=s.path?'已保存到X3/运行主机：'+s.path:(s.message||s.error);}
 catch(e){document.getElementById('message').textContent='操作失败：'+e.message;}}
poll();</script></body></html>'''


def create_app(viewer):
    app = Flask(__name__)

    @app.get("/")
    def index():
        return PAGE

    @app.get("/status")
    def status():
        response = jsonify(viewer.status())
        response.headers["Cache-Control"] = "no-store"
        return response

    @app.get("/stream/<kind>")
    def stream(kind):
        if kind not in ("raw", "overlay", "mask", "ground"):
            return "Unknown stream", 404
        return Response(viewer.stream(kind), mimetype="multipart/x-mixed-replace; boundary=frame",
                        headers={"Cache-Control": "no-store"})

    @app.post("/reset")
    def reset():
        try:
            viewer.reset()
            return jsonify(message="已请求重新选线并清空统计，下一帧生效")
        except ValueError as exc:
            return jsonify(error=str(exc)), 409

    @app.post("/snapshot")
    def snapshot():
        try:
            return jsonify(path=viewer.snapshot())
        except (OSError, ValueError) as exc:
            return jsonify(error=str(exc)), 409

    return app


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sources = parser.add_mutually_exclusive_group()
    sources.add_argument("--camera", help="编号或/dev/video路径，缺省读取config.camera.source")
    sources.add_argument("--input", type=Path, help="离线图片或录像，不打开摄像头")
    parser.add_argument("--config", type=Path, default=APP_ROOT/"config.yaml")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=5002)
    parser.add_argument("--fps", type=float, default=20, help="处理/显示目标上限，实际速度见网页")
    parser.add_argument("--quality", type=int, default=80)
    parser.add_argument("--output-dir", type=Path, default=APP_ROOT/"data/logs/vision_acceptance")
    args = parser.parse_args()
    if not 1 <= args.port <= 65535 or not 0 < args.fps <= 120 or not 1 <= args.quality <= 100:
        parser.error("port须1～65535，fps须0～120，quality须1～100")
    viewer = None
    try:
        cfg = yaml.safe_load(args.config.read_text(encoding="utf-8"))
        VisionConfig.from_mapping(cfg)
        live = args.input is None
        source = args.camera if args.camera is not None else cfg.get("camera", {}).get("source", 8)
        if live and isinstance(source, str) and source.isdigit():
            source = int(source)
        viewer = AcceptanceViewer(source if live else str(args.input), cfg, live=live,
                                  output_dir=args.output_dir, fps=args.fps, quality=args.quality)
        viewer.start()
        print(f"打开 http://<运行主机IP>:{args.port}/，Ctrl+C退出；不发送电机指令。", flush=True)
        create_app(viewer).run(host=args.host, port=args.port, threaded=True, debug=False, use_reloader=False)
    except (OSError, ValueError, TypeError, cv2.error, yaml.YAMLError) as exc:
        parser.exit(1, f"视觉验收工具启动失败：{exc}\n")
    finally:
        if viewer:
            viewer.close()


if __name__ == "__main__":
    main()
