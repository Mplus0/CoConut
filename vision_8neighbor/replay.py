"""Offline-only renderer; images/encoding are outside analyze() timings."""

import argparse
import json
from pathlib import Path
import subprocess
import time
import cv2
import numpy as np
from .vision import EightNeighborVision, load_config

ROOT = Path(__file__).resolve().parents[1]


def input_video(value=None):
    if value:
        p = Path(value)
        if not p.is_file():
            raise FileNotFoundError(p)
        return p.resolve()
    preferred = ROOT / "car_ws/data/videos/raw.avi"
    if preferred.is_file():
        return preferred
    recordings = sorted((ROOT / "car_ws/data/videos/recordings").glob("*/raw.avi"))
    if len(recordings) == 1:
        return recordings[0]
    raise FileNotFoundError(
        "Specify --input; car_ws/data/videos/raw.avi is absent and recording is not unique"
    )


def line(image, points, color, thickness=2, scale=1.0):
    if len(points) > 1:
        cv2.polylines(
            image, [np.rint(np.asarray(points) * scale).astype(np.int32)], False, color, thickness
        )


def draw(frame, r, tracker):
    black = tracker.frame_cache["black"]
    h, w = black.shape
    base = cv2.resize(frame, (w * 2, h * 2))
    boundaries = base.copy()
    detail = cv2.cvtColor(255 - tracker.frame_cache["raw"], cv2.COLOR_GRAY2BGR)
    detail = cv2.resize(detail, (w * 2, h * 2), interpolation=cv2.INTER_NEAREST)
    for side, color in (("left", (0, 0, 255)), ("right", (255, 120, 0))):
        if r[side + "_stop"] == "same_boundary_opposite_hand":
            color = (130, 130, 130)
        points = r[side + "_boundary_image"]
        line(boundaries, points, color, 2, 2.0)
        for point in points[::6]:
            cv2.circle(detail, tuple(np.rint(np.asarray(point) * 2).astype(int)), 2, color, -1)
    for q in r["corners"]:
        point = tracker.projection.to_image([q["point"]])[0] * 2
        xy = tuple(np.rint(point).astype(int))
        cv2.circle(detail, xy, 7, (0, 200, 255), 2)
        cv2.putText(detail, f"{q['angle_deg']:.0f}", xy, 0, 0.45, (0, 0, 255), 1)
    overlay = boundaries.copy()
    line(overlay, r["reference_path"], (255, 255, 0), 3, 2.0)
    for key, color in (("near_preview_mm", (0, 255, 0)), ("far_preview_mm", (255, 0, 255))):
        if r[key] is not None:
            uv = tracker.projection.to_image([r[key]])[0] * 2
            cv2.circle(overlay, tuple(np.rint(uv).astype(int)), 5, color, -1)
    text = [
        f"8N {r['mode']} valid={r['reference_path_valid']} near={r['near_valid']}",
        f"{r['boundary_mode']} L={r['left_count']} R={r['right_count']} length={r['lookahead_mm']:.0f}mm",
        f"turn={r['observed_turn'] or '-'} memory={r['turn_memory'] or '-'} finish={r['finish_confirmed']}",
        f"algorithm={r['algorithm_ms']:.2f}ms native search={r['native_trace_ms']:.2f}ms",
        f"frame={r.get('frame',0)} time={r.get('time_s',0):.2f}s; geometry ESTIMATED",
    ]
    for i, t in enumerate(text):
        cv2.putText(overlay, t, (8, 21 + 22 * i), 0, 0.48, (0, 0, 0), 3)
        cv2.putText(overlay, t, (8, 21 + 22 * i), 0, 0.48, (0, 240, 255), 1)
    projection = tracker.projection
    bird = projection.birdseye(black)
    for side, color in (("left", (0, 0, 255)), ("right", (255, 120, 0))):
        p = np.asarray(r[side + "_boundary_mm"])
        if len(p):
            line(
                bird,
                np.c_[(p[:, 0] - projection.xs[0]) / projection.grid, p[:, 1] / projection.grid],
                color,
                1,
            )
    p = np.asarray(r["ground_path_mm"])
    if len(p):
        line(
            bird,
            np.c_[(p[:, 0] - projection.xs[0]) / projection.grid, p[:, 1] / projection.grid],
            (255, 200, 0),
            2,
        )
    bird = cv2.resize(cv2.flip(bird, 0), (640, 480), interpolation=cv2.INTER_NEAREST)
    cv2.putText(bird, "ESTIMATED IPM | gray=unknown", (8, 22), 0, 0.6, (0, 0, 255), 1)
    return dict(boundaries=boundaries, corners=detail, birdseye=bird, trajectory=overlay)


def run(source, output, config=None, baseline_video=None, max_frames=0):
    cfg = config or load_config()
    tracker = EightNeighborVision(cfg)
    output = Path(output)
    output.mkdir(parents=True, exist_ok=True)
    cap = cv2.VideoCapture(str(source))
    fps = cap.get(cv2.CAP_PROP_FPS)
    if not cap.isOpened():
        raise ValueError("cannot open input")
    fps = fps if 0 < fps <= 240 else 30.0
    baseline = cv2.VideoCapture(str(baseline_video)) if baseline_video else None
    writers = {}
    records = []
    try:
        with (output / "frames.jsonl").open("w") as log:
            index = 0
            while not max_frames or index < max_frames:
                t = time.perf_counter()
                ok, frame = cap.read()
                decode = (time.perf_counter() - t) * 1000
                if not ok:
                    break
                r = tracker.analyze(frame, now=index / fps)
                r.update(frame=index, time_s=index / fps)
                t = time.perf_counter()
                views = draw(frame, r, tracker)
                draw_ms = (time.perf_counter() - t) * 1000
                if baseline is not None:
                    ok, before = baseline.read()
                    if not ok:
                        raise ValueError("baseline video is shorter")
                    before = cv2.resize(before, (640, 480))
                    views["comparison"] = np.hstack((before, views["trajectory"]))
                    cv2.putText(
                        views["comparison"], "CURRENT CAR_WS", (8, 466), 0, 0.6, (0, 255, 255), 2
                    )
                    cv2.putText(
                        views["comparison"], "EIGHT NEIGHBOUR", (650, 466), 0, 0.6, (0, 255, 255), 2
                    )
                t = time.perf_counter()
                for key, image in views.items():
                    if key not in writers:
                        writer = cv2.VideoWriter(
                            str(output / (key + ".avi")),
                            cv2.VideoWriter_fourcc(*"MJPG"),
                            fps,
                            (image.shape[1], image.shape[0]),
                        )
                        if not writer.isOpened():
                            raise ValueError("cannot encode " + key)
                        writers[key] = writer
                    writers[key].write(image)
                r["timing_ms"] = dict(
                    decode=decode,
                    algorithm=r["algorithm_ms"],
                    draw=draw_ms,
                    encode=(time.perf_counter() - t) * 1000,
                )
                records.append(r)
                log.write(json.dumps(r, ensure_ascii=False) + "\n")
                index += 1
    finally:
        cap.release()
        if baseline is not None:
            baseline.release()
        for writer in writers.values():
            writer.release()
    (output / "used-config.json").write_text(json.dumps(cfg, ensure_ascii=False, indent=2))
    return records


def mp4_exports(output):
    executable = "/usr/bin/avconvert"
    if not Path(executable).exists():
        return
    for file in Path(output).glob("*.avi"):
        subprocess.run(
            [
                executable,
                "--source",
                str(file.resolve()),
                "--output",
                str(file.with_suffix(".mp4").resolve()),
                "--preset",
                "PresetHighestQuality",
                "--replace",
            ],
            check=True,
            stdout=subprocess.DEVNULL,
        )


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--input")
    p.add_argument("--output", type=Path, default=Path(__file__).with_name("results") / "latest")
    p.add_argument("--config", type=Path)
    p.add_argument("--baseline-video", type=Path)
    p.add_argument("--max-frames", type=int, default=0)
    p.add_argument("--mp4", action="store_true")
    args = p.parse_args()
    source = input_video(args.input)
    records = run(
        source, args.output, load_config(args.config), args.baseline_video, args.max_frames
    )
    if args.mp4:
        mp4_exports(args.output)
    print(
        json.dumps(
            dict(
                input=str(source),
                frames=len(records),
                reference_frames=sum(r["reference_path_valid"] for r in records),
                output=str(args.output.resolve()),
            ),
            ensure_ascii=False,
        )
    )


if __name__ == "__main__":
    main()
