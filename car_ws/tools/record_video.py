#!/usr/bin/env python3
"""独立录制未标注MJPEG视频及逐帧时间戳；不导入视觉算法或串口。"""
import argparse
from datetime import datetime, timezone, timedelta
import json
import math
from pathlib import Path
import signal
import sys
import threading
import time
from uuid import uuid4

import cv2


def wall_time():
    return datetime.now(timezone(timedelta(hours=8))).isoformat(timespec='milliseconds')


def record(args, stop):
    source = int(args.camera) if args.camera.isdigit() else args.camera
    backend = cv2.CAP_V4L2 if sys.platform.startswith('linux') else cv2.CAP_ANY
    cap = cv2.VideoCapture(source, backend)
    writer = log = None
    folder = None
    count, started, last_capture = 0, None, None
    status, reason, error = 'failed', 'initialization_failed', None
    metadata = {}
    try:
        if not cap.isOpened():
            raise RuntimeError(f'无法打开摄像头 {source}；先停止占用它的视觉/预览程序，并核对设备编号')
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
        cap.set(cv2.CAP_PROP_FPS, args.fps)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        ok, frame = cap.read()
        captured = time.monotonic()
        if not ok or frame is None:
            raise RuntimeError('摄像头已打开，但没有收到有效画面')
        height, width = frame.shape[:2]
        reported_fps = float(cap.get(cv2.CAP_PROP_FPS))
        encoding_fps = reported_fps if math.isfinite(reported_fps) and 0 < reported_fps <= 240 else args.fps
        stamp = datetime.now(timezone(timedelta(hours=8))).strftime('%Y%m%d-%H%M%S')
        folder = args.output_dir/('capture-'+stamp+'-'+uuid4().hex[:6])
        folder.mkdir(parents=True, exist_ok=False)
        metadata = {'status': 'recording', 'started_at': wall_time(), 'source': source,
                    'requested': {'width': args.width, 'height': args.height, 'fps': args.fps},
                    'actual_frame_size': {'width': width, 'height': height},
                    'reported_camera_fps': reported_fps if math.isfinite(reported_fps) else None,
                    'encoding_fps': encoding_fps, 'codec': 'MJPG', 'opencv_version': cv2.__version__,
                    'video': 'raw.avi', 'timestamps': 'frames.jsonl', 'note': args.note,
                    'timestamp_meaning': 'host_read_completion_not_sensor_exposure',
                    'time_reference': 'frames.jsonl elapsed_s is authoritative; AVI uses constant encoding_fps',
                    'image_content': 'full_camera_frame_without_overlay; MJPEG_compressed_not_sensor_RAW'}
        (folder/'metadata.json').write_text(json.dumps(metadata, ensure_ascii=False, indent=2), encoding='utf-8')
        writer = cv2.VideoWriter(str(folder/'raw.avi'), cv2.VideoWriter_fourcc(*'MJPG'), encoding_fps, (width, height))
        if not writer.isOpened():
            raise RuntimeError('无法创建MJPEG录像文件，检查目录权限和OpenCV编码支持')
        log = (folder/'frames.jsonl').open('x', encoding='utf-8', buffering=1)
        started, last_report = captured, captured
        print('开始录制：'+str(folder.resolve()), flush=True)
        print(f'画面 {width}x{height}，AVI标称 {encoding_fps:.2f} fps；Ctrl+C停止并保存。', flush=True)
        while not stop.is_set():
            if frame.shape[:2] != (height, width):
                raise RuntimeError('摄像头分辨率发生变化，已停止录制')
            writer.write(frame)
            log.write(json.dumps({'frame': count, 'captured_monotonic_s': captured,
                                  'elapsed_s': captured-started, 'video_time_s': count/encoding_fps,
                                  'frame_interval_s': None if last_capture is None else captured-last_capture})+'\n')
            count += 1
            last_capture = captured
            if args.max_frames and count >= args.max_frames:
                reason = 'frame_limit'
                break
            if args.duration and captured-started >= args.duration:
                reason = 'duration_limit'
                break
            if captured-last_report >= 5:
                elapsed = captured-started
                print(f'已录 {elapsed:.1f}s / {count}帧，实际约 {(count-1)/elapsed:.1f} fps', flush=True)
                last_report = captured
            ok, frame = cap.read()
            captured = time.monotonic()
            if not ok or frame is None:
                raise RuntimeError('摄像头断流；已保留断流前的视频及时间戳')
        else:
            reason = 'user_stop'
        status = 'completed' if count else 'empty'
    except KeyboardInterrupt:
        status, reason = 'completed' if count else 'empty', 'user_stop'
    except Exception as exc:
        error, reason = str(exc), 'capture_error'
        raise
    finally:
        if writer is not None:
            writer.release()
        cap.release()
        if log is not None:
            log.close()
        if folder is not None:
            elapsed = last_capture-started if last_capture is not None and started is not None else 0
            metadata.update(status=status, stop_reason=reason, error=error, finished_at=wall_time(),
                            frames=count, observed_duration_s=elapsed,
                            measured_fps=(count-1)/elapsed if count > 1 and elapsed > 0 else None)
            (folder/'metadata.json').write_text(json.dumps(metadata, ensure_ascii=False, indent=2), encoding='utf-8')
            print(f'已保存 {count}帧：{folder.resolve()}', flush=True)
    return 0 if count else 1


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--camera', default='8', help='摄像头编号或/dev/video8')
    parser.add_argument('--width', type=int, default=640)
    parser.add_argument('--height', type=int, default=480)
    parser.add_argument('--fps', type=float, default=25)
    parser.add_argument('--duration', type=float, default=60, help='录制秒数；0表示直到Ctrl+C')
    parser.add_argument('--max-frames', type=int, default=0, help='最大帧数；0表示不限')
    parser.add_argument('--output-dir', type=Path, default=Path(__file__).resolve().parents[1]/'data/videos/recordings')
    parser.add_argument('--note', default='', help='场景说明，写入metadata.json')
    args = parser.parse_args(argv)
    if args.width <= 0 or args.height <= 0 or not math.isfinite(args.fps) or not 0 < args.fps <= 240:
        parser.error('宽高须为正整数，fps须为0～240之间的有限正数')
    if not math.isfinite(args.duration) or args.duration < 0 or args.max_frames < 0:
        parser.error('duration/max-frames须大于等于0')
    stop = threading.Event()
    handlers = {}
    try:
        for kind in (signal.SIGINT, signal.SIGTERM):
            handlers[kind] = signal.signal(kind, lambda *_: stop.set())
        return record(args, stop)
    except (RuntimeError, OSError, cv2.error) as exc:
        print('录像失败：'+str(exc), file=sys.stderr)
        return 1
    finally:
        for kind, handler in handlers.items():
            signal.signal(kind, handler)


if __name__ == '__main__':
    raise SystemExit(main())
