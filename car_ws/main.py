"""新X3应用入口；当前仅检查模块结构，不连接硬件、不启动控车。"""
import argparse
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="检查骨架文件，不打开设备")
    args = parser.parse_args()
    if args.check:
        root = Path(__file__).resolve().parent
        names = ["camera.py", "vision.py", "corner_path.py", "ground_path.py", "controller.py", "mission.py",
                 "serial_link.py", "voice.py", "debug_web.py", "config.yaml"]
        missing = [name for name in names if not (root / name).is_file()]
        if missing:
            parser.exit(1, "缺少模块：" + ", ".join(missing) + "\n")
        print("目录完整，视觉原型可独立回放；整机主循环、比赛流程、轮速协议与硬件接入尚未完成。")
        return 0
    parser.exit(1, "当前为重构骨架，尚不能控车。先运行 --check；预览见 tools/camera_preview.py。\n")


if __name__ == "__main__":
    raise SystemExit(main())
