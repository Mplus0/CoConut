"""视觉独立调试：读取图片/录像或摄像头，输出叠加画面与JSON；不连接底盘。"""
import argparse
from dataclasses import asdict
import json
from pathlib import Path
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import cv2
import yaml
from vision import LaneTracker, VisionConfig, draw_result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--input", help="图片或视频路径")
    source.add_argument("--camera", help="摄像头编号或/dev/video路径")
    parser.add_argument("--config", type=Path, default=Path(__file__).resolve().parents[1]/"config.yaml")
    parser.add_argument("--output", type=Path, help="图片输出PNG/JPG；视频或摄像头输出MJPG AVI")
    parser.add_argument("--raw-output", type=Path, help="同时保存未标注原始画面：图片或MJPG AVI")
    parser.add_argument("--jsonl", type=Path, help="每帧结果和采集时间")
    parser.add_argument("--display", action="store_true", help="桌面窗口；无头X3不要使用")
    parser.add_argument("--max-frames", type=int, default=0, help="0为读到结束；摄像头可指定帧数")
    parser.add_argument("--start-frame", type=int, default=0, help="录像起始帧，用于短片段检查")
    args = parser.parse_args()
    if args.max_frames < 0 or args.start_frame < 0:
        parser.error("max-frames和start-frame不能为负")
    cap = writer = raw_writer = log = None
    try:
        cfg = yaml.safe_load(args.config.read_text(encoding="utf-8"))
        config = VisionConfig.from_mapping(cfg)
        tracker = LaneTracker(cfg)
        image_mode = args.input is not None and Path(args.input).suffix.lower() in (".png", ".jpg", ".jpeg", ".bmp")
        image = None
        if image_mode:
            image = cv2.imread(args.input)
            if image is None:
                raise ValueError("无法读取图片")
        else:
            device = int(args.camera) if args.camera and args.camera.isdigit() else args.camera
            if args.camera is not None:
                backend = cv2.CAP_V4L2 if sys.platform.startswith("linux") else cv2.CAP_ANY
                cap = cv2.VideoCapture(device, backend)
            else:
                cap = cv2.VideoCapture(args.input)
            if not cap.isOpened():
                raise ValueError("无法打开摄像头或视频")
            if args.camera is not None:
                camera = cfg.get("camera", {})
                if not isinstance(camera, dict):
                    raise ValueError("camera配置必须是映射")
                cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, camera.get("width", 640))
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, camera.get("height", 480))
                cap.set(cv2.CAP_PROP_FPS, camera.get("fps", 25))
                cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if args.start_frame:
            if args.camera is not None or image_mode:
                raise ValueError("start-frame仅适用于录像")
            if not cap.set(cv2.CAP_PROP_POS_FRAMES, args.start_frame):
                raise ValueError("无法定位录像起始帧")
        fps = cap.get(cv2.CAP_PROP_FPS) if cap is not None else 1.0
        if not 0 < fps <= 240:
            fps = 25.0
        outputs = [p for p in (args.output, args.raw_output, args.jsonl) if p]
        protected = {args.config.resolve()}
        if args.input:
            protected.add(Path(args.input).resolve())
        if len({p.resolve() for p in outputs}) != len(outputs):
            raise ValueError("各输出文件必须使用不同路径")
        if any(p.resolve() in protected for p in outputs):
            raise ValueError("输出不能覆盖输入或配置")
        for output in (args.output, args.raw_output):
            if output is None:
                continue
            allowed = (".png", ".jpg", ".jpeg", ".bmp") if image_mode else (".avi",)
            if output.suffix.lower() not in allowed:
                raise ValueError("图片输出须为PNG/JPG/BMP；视频输出须为AVI")
            output.parent.mkdir(parents=True, exist_ok=True)
        if args.jsonl:
            args.jsonl.parent.mkdir(parents=True, exist_ok=True)
            log = args.jsonl.open("w", encoding="utf-8")
        count = valid = degraded = references = 0
        modes = {}
        while args.max_frames == 0 or count < args.max_frames:
            if image_mode:
                if count:
                    break
                frame = image
            else:
                ok, frame = cap.read()
                if not ok or frame is None:
                    if args.camera is not None or count == 0:
                        raise ValueError("设备断流或未读到画面")
                    break
            stamp = time.monotonic() if args.camera is not None else (args.start_frame+count)/fps
            result = tracker.analyze(frame, now=stamp)
            overlay = draw_result(frame, result, config)
            record = dict(frame=args.start_frame+count, time_s=stamp, **asdict(result))
            if log:
                log.write(json.dumps(record, ensure_ascii=False)+"\n")
            if image_mode:
                print(json.dumps(record, ensure_ascii=False))
            if args.output:
                if image_mode:
                    if not cv2.imwrite(str(args.output), overlay):
                        raise ValueError("图片保存失败")
                else:
                    if writer is None:
                        h, w = frame.shape[:2]
                        writer = cv2.VideoWriter(str(args.output), cv2.VideoWriter_fourcc(*"MJPG"), fps, (w, h))
                        if not writer.isOpened():
                            raise ValueError("视频输出打开失败")
                    writer.write(overlay)
            if args.raw_output:
                if image_mode:
                    if not cv2.imwrite(str(args.raw_output), frame):
                        raise ValueError("原始图片保存失败")
                else:
                    if raw_writer is None:
                        h, w = frame.shape[:2]
                        raw_writer = cv2.VideoWriter(str(args.raw_output), cv2.VideoWriter_fourcc(*"MJPG"), fps, (w, h))
                        if not raw_writer.isOpened():
                            raise ValueError("原始录像输出打开失败")
                    raw_writer.write(frame)
            count += 1
            valid += int(result.valid)
            degraded += int(result.inferred_count > 0)
            references += int(result.reference_path_valid)
            modes[result.mode] = modes.get(result.mode, 0)+1
            if args.display:
                cv2.imshow("Dual-boundary vision (no motor control)", overlay)
                if cv2.waitKey(1) & 0xFF in (27, ord("q")):
                    break
        print(f"frames={count} valid={valid} inferred={degraded} references={references} modes={modes}; no motor commands sent")
        return 0
    except (OSError, ValueError, TypeError, cv2.error, yaml.YAMLError) as exc:
        parser.exit(1, f"视觉调试失败：{exc}\n")
    finally:
        if cap is not None:
            cap.release()
        if writer is not None:
            writer.release()
        if raw_writer is not None:
            raw_writer.release()
        if log is not None:
            log.close()
        if args.display:
            try:
                cv2.destroyAllWindows()
            except cv2.error:
                pass  # 无GUI的OpenCV已在imshow处给出错误。


if __name__ == "__main__":
    raise SystemExit(main())
