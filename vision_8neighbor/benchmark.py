"""Matched full-video comparison; baseline runs in an isolated read-only import process."""

import argparse
import csv
import hashlib
import json
import os
from pathlib import Path
import platform
import subprocess
import sys
import time
import cv2
import numpy as np
from .vision import EightNeighborVision, load_config, marker_parts
from .replay import input_video, run, mp4_exports, ROOT


def distribution(values):
    a = np.asarray(values, float)
    return (
        dict(
            count=len(a),
            mean_ms=float(a.mean()),
            p95_ms=float(np.percentile(a, 95)),
            max_ms=float(a.max()),
        )
        if len(a)
        else dict(count=0, mean_ms=None, p95_ms=None, max_ms=None)
    )


def missing_spans(records, fps=30.0):
    spans = []
    start = None
    for i, r in enumerate(records + [None]):
        if r is not None and not r["reference_path_valid"]:
            if start is None:
                start = i
        elif start is not None:
            spans.append(dict(first=start, last=i - 1, frames=i - start, seconds=(i - start) / fps))
            start = None
    return spans


def self_intersections(points):
    p = np.asarray(points, float).reshape(-1, 2)[::3]
    if len(p) < 4:
        return 0
    a = p[:-1]
    d = np.diff(p, axis=0)
    off = a[None, :, :] - a[:, None, :]
    cross = d[:, None, 0] * d[None, :, 1] - d[:, None, 1] * d[None, :, 0]
    safe = np.where(np.abs(cross) > 1e-8, cross, np.nan)
    t = (off[:, :, 0] * d[None, :, 1] - off[:, :, 1] * d[None, :, 0]) / safe
    u = (off[:, :, 0] * d[:, None, 1] - off[:, :, 1] * d[:, None, 0]) / safe
    good = (t > 1e-5) & (t < 1 - 1e-5) & (u > 1e-5) & (u < 1 - 1e-5)
    return int(np.count_nonzero(np.triu(good, 2)))


def summary(records, fps):
    spans = missing_spans(records, fps)
    first = records[0] if records else {}
    times = [r.get("algorithm_ms", r.get("timing_ms", {}).get("algorithm", 0)) for r in records]
    effective_single = [
        r for r in records if r.get("left_observed", False) != r.get("right_observed", False)
    ]
    result = dict(
        frames=len(records),
        reference_frames=sum(r["reference_path_valid"] for r in records),
        near_reference_frames=sum(r["valid"] for r in records),
        reference_ratio=sum(r["reference_path_valid"] for r in records) / max(1, len(records)),
        missing_spans=spans,
        longest_loss_frames=max((s["frames"] for s in spans), default=0),
        longest_loss_s=max((s["seconds"] for s in spans), default=0),
        algorithm=distribution(times),
        by_mode={
            key: distribution(
                [times[i] for i, r in enumerate(records) if r.get("processing_mode") == key]
            )
            for key in sorted({r.get("processing_mode", "unknown") for r in records})
        },
        single_boundary_frames=len(effective_single) if "left_observed" in first else None,
        single_boundary_reference_frames=(
            sum(r["reference_path_valid"] for r in effective_single)
            if "left_observed" in first
            else None
        ),
        right_angle_observation_frames=(
            sum(any(q["kind"] == "right_angle" for q in r.get("corners", ())) for r in records)
            if "corners" in first
            else None
        ),
        acute_observation_frames=(
            sum(any(q["kind"] == "acute" for q in r.get("corners", ())) for r in records)
            if "corners" in first
            else None
        ),
        left_direction_output_frames=sum(r.get("turn_direction") == "left" for r in records),
        right_direction_output_frames=sum(r.get("turn_direction") == "right" for r in records),
        self_intersection_frames=sum(
            self_intersections(r.get("ground_path_mm", ())) > 0 for r in records
        ),
    )
    if "boundary_ms" in first:
        result["boundary_stage"] = distribution([r["boundary_ms"] for r in records])
        result["native_trace"] = distribution([r.get("native_trace_ms", 0.0) for r in records])
    return result


def audit(source, records, baseline, output):
    """Same threshold/semantic marking proxy for both; this is not labelled ground truth."""
    cap = cv2.VideoCapture(str(source))
    finish_count = 0
    counts = {
        key: dict(raw_black_overlap_frames=0, boundary_overlap_frames=0, outside_image_frames=0)
        for key in ("eight", "baseline")
    }
    intersections = {key: [] for key in counts}
    near_x = {key: [] for key in counts}
    step_errors = []
    for i, (r, old) in enumerate(zip(records, baseline)):
        ok, frame = cap.read()
        if not ok:
            raise ValueError("audit input ended early")
        image = cv2.resize(frame, (320, 240))
        gray = cv2.GaussianBlur(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY), (3, 3), 0)
        raw = cv2.threshold(gray, 85, 255, cv2.THRESH_BINARY_INV)[1]
        candidate, paint = marker_parts(raw)
        finish_count = finish_count + 1 if candidate else 0
        semantic = raw.copy()
        if finish_count >= 3:
            semantic[paint > 0] = 0
        for key, data, scale in (("eight", r, 1.0), ("baseline", old, 0.5)):
            p = np.asarray(data["reference_path"], float).reshape(-1, 2) * scale
            if len(p) < 2:
                near_x[key].append(None)
                continue
            outside = ((p[:, 0] < 0) | (p[:, 0] >= 320) | (p[:, 1] < 0) | (p[:, 1] >= 240)).any()
            counts[key]["outside_image_frames"] += int(outside)
            drawn = np.zeros_like(raw)
            cv2.polylines(drawn, [np.rint(p).astype(np.int32)], False, 255, 1)
            raw_hit = bool(np.any((drawn > 0) & (raw > 0)))
            hit = bool(np.any((drawn > 0) & (semantic > 0)))
            counts[key]["raw_black_overlap_frames"] += int(raw_hit)
            counts[key]["boundary_overlap_frames"] += int(hit)
            if hit:
                intersections[key].append(i)
            # First ordered intersection with the same image row, not a moving path start.
            ys = p[:, 1] - 156
            cross = np.flatnonzero(ys[:-1] * ys[1:] <= 0)
            if len(cross):
                j = int(cross[0])
                t = (
                    (156 - p[j, 1]) / (p[j + 1, 1] - p[j, 1])
                    if abs(p[j + 1, 1] - p[j, 1]) > 1e-6
                    else 0.0
                )
                near_x[key].append(float(p[j, 0] + t * (p[j + 1, 0] - p[j, 0])))
            else:
                near_x[key].append(None)
        # Native raw chains must remain adjacent, even when the boundary is transverse.
        for side in ("left", "right"):
            p = np.asarray(r[side + "_boundary_image"])
            if len(p) > 1:
                step_errors.extend(np.max(np.abs(np.diff(p, axis=0)), axis=1) > 1)
    cap.release()
    for key in counts:
        values = near_x[key]
        jumps = [abs(b - a) for a, b in zip(values, values[1:]) if a is not None and b is not None]
        counts[key].update(
            jump_pairs=len(jumps),
            x_step_p95_px=float(np.percentile(jumps, 95)) if jumps else None,
            jumps_over_32px=sum(d > 32 for d in jumps),
            boundary_overlap_indices=intersections[key],
        )
    matched = []
    for i in range(1, len(records)):
        if all(near_x[key][j] is not None for key in ("eight", "baseline") for j in (i - 1, i)):
            matched.append(i)
    counts["matched_row_jumps"] = {}
    for key in ("eight", "baseline"):
        jumps = [abs(near_x[key][i] - near_x[key][i - 1]) for i in matched]
        counts["matched_row_jumps"][key] = dict(
            pairs=len(jumps),
            p95_px=float(np.percentile(jumps, 95)) if jumps else None,
            jumps_over_32px=sum(d > 32 for d in jumps),
        )
    counts["native_nonadjacent_steps"] = int(sum(step_errors))
    counts["note"] = (
        "Shared fixed-85 binary proxy; confirmed dash paint excluded. Real tape/direction correctness additionally requires video review. Raw black overlaps include traversable finish paint."
    )
    (output / "audit.json").write_text(json.dumps(counts, ensure_ascii=False, indent=2))
    return counts


def baseline_worker(source, output):
    # Running as a subprocess prevents name collisions with the new package.
    code = """
import sys,json,time,cv2,yaml,numpy as np
from pathlib import Path
from dataclasses import asdict
sys.path.insert(0,sys.argv[1])
from vision import LaneTracker,draw_result,preprocess
source,out=Path(sys.argv[2]),Path(sys.argv[3]);cfg=yaml.safe_load((Path(sys.argv[1])/'config.yaml').read_text())
tracker=LaneTracker(cfg);cap=cv2.VideoCapture(str(source));fps=cap.get(5);writers={};i=0
with (out/'baseline.jsonl').open('w') as log:
 while True:
  ok,frame=cap.read()
  if not ok:break
  t=time.perf_counter();r=tracker.analyze(frame,now=i/fps);elapsed=(time.perf_counter()-t)*1000
  record=dict(frame=i,time_s=i/fps,algorithm_ms=elapsed,**asdict(r));log.write(json.dumps(record,ensure_ascii=False)+'\\n')
  image=draw_result(frame,r,cfg)
  small=preprocess(cv2.resize(frame,(320,240)),cfg)
  mask=cv2.resize(cv2.cvtColor(255-small,cv2.COLOR_GRAY2BGR),(640,480),interpolation=cv2.INTER_NEAREST)
  planner=tracker.ground_planner
  bird=np.full((480,640,3),75,np.uint8)
  if planner is not None:
   if planner.birdseye is not None:bird=cv2.resize(planner.birdseye,(640,480),interpolation=cv2.INTER_NEAREST)
   else:
    projected=cv2.remap(small,planner.map_x,planner.map_y,cv2.INTER_NEAREST,borderValue=255)
    view=np.full((*projected.shape,3),75,np.uint8);view[planner.known&(projected==0)]=235;view[planner.known&(projected>0)]=0
    bird=cv2.resize(cv2.flip(view,0),(640,480),interpolation=cv2.INTER_NEAREST)
  if planner is not None and r.ground_path_mm:
   pts=np.asarray(r.ground_path_mm)
   coords=np.c_[(pts[:,0]-planner.xs[0])/planner.config.grid_mm*640/len(planner.xs),(len(planner.ys)-1-pts[:,1]/planner.config.grid_mm)*480/len(planner.ys)]
   cv2.polylines(bird,[np.rint(coords).astype(np.int32)],False,(255,255,0),2)
  for key,view in [('baseline',image),('baseline-mask',mask),('baseline-birdseye',bird)]:
   if key not in writers:writers[key]=cv2.VideoWriter(str(out/(key+'.avi')),cv2.VideoWriter_fourcc(*'MJPG'),fps,(view.shape[1],view.shape[0]))
   writers[key].write(view)
  i+=1
cap.release()
for writer in writers.values():writer.release()
print('baseline frames',i)
"""
    env = dict(os.environ, PYTHONDONTWRITEBYTECODE="1")
    subprocess.run(
        [sys.executable, "-c", code, str(ROOT / "car_ws"), str(source), str(output)],
        env=env,
        check=True,
    )


def sweep(source, output):
    trials = []
    for mode, value in (("fixed", 60), ("fixed", 85), ("fixed", 110), ("otsu", 0)):
        cfg = load_config()
        cfg["image"].update(threshold_mode=mode, threshold=value)
        tracker = EightNeighborVision(cfg)
        cap = cv2.VideoCapture(str(source))
        fps = cap.get(cv2.CAP_PROP_FPS) or 30.0
        rows = []
        i = 0
        while True:
            ok, image = cap.read()
            if not ok:
                break
            r = tracker.analyze(image, i / fps)
            rows.append(r)
            i += 1
        cap.release()
        stats = summary(rows, fps)
        stats.update(
            threshold_mode=mode,
            threshold=value,
            otsu_range=[
                min(r["threshold_used"] for r in rows),
                max(r["threshold_used"] for r in rows),
            ],
        )
        trials.append(stats)
    (output / "threshold-sweep.json").write_text(json.dumps(trials, ensure_ascii=False, indent=2))
    return trials


def review_assets(source, records, output):
    directory = output / "screenshots"
    directory.mkdir(exist_ok=True)
    cases = []
    for span in sorted(missing_spans(records), key=lambda q: q["frames"], reverse=True)[:3]:
        cases.append(("loss", int((span["first"] + span["last"]) / 2)))
    for kind in ("right_angle", "acute"):
        selected = [
            r["frame"]
            for r in records
            if r["reference_path_valid"]
            and any(
                q["kind"] == kind and q["outer"] and np.linalg.norm(q["point"]) < 600
                for q in r["corners"]
            )
        ]
        if selected:
            cases.append((kind, selected[len(selected) // 2]))
    single = [
        r["frame"]
        for r in records
        if r["reference_path_valid"] and r["left_observed"] != r["right_observed"]
    ]
    if single:
        cases.append(("single_boundary", single[len(single) // 2]))
    finish = [r["frame"] for r in records if r["finish_event"]]
    if finish:
        cases.append(("finish", finish[0]))
    geometric = [r["frame"] for r in records if r.get("geometry_limited")]
    if geometric:
        cases.append(("geometry_limited", geometric[0]))
    video = cv2.VideoCapture(str(output / "comparison.avi"))
    index = []
    for kind, frame in cases:
        video.set(cv2.CAP_PROP_POS_FRAMES, frame)
        ok, image = video.read()
        if not ok:
            continue
        filename = f"{kind}-{frame:04d}.png"
        cv2.imwrite(str(directory / filename), image)
        index.append(
            dict(
                kind=kind,
                frame=frame,
                file="screenshots/" + filename,
                reason=records[frame]["reason"],
            )
        )
    video.release()
    video = cv2.VideoCapture(str(output / "trajectory.avi"))
    samples = []
    for frame in np.linspace(0, len(records) - 1, min(60, len(records))).astype(int):
        video.set(cv2.CAP_PROP_POS_FRAMES, int(frame))
        ok, image = video.read()
        if not ok:
            continue
        image = cv2.resize(image, (320, 240))
        cv2.putText(image, str(frame), (260, 231), 0, 0.6, (0, 0, 255), 1)
        samples.append(image)
    video.release()
    for start in range(0, len(samples), 12):
        chunk = samples[start : start + 12]
        while len(chunk) % 4:
            chunk.append(np.zeros((240, 320, 3), np.uint8))
        sheet = np.vstack([np.hstack(chunk[i : i + 4]) for i in range(0, len(chunk), 4)])
        cv2.imwrite(str(directory / f"timeline-{start//12+1:02d}.jpg"), sheet)
    (output / "case-index.json").write_text(json.dumps(index, ensure_ascii=False, indent=2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input")
    parser.add_argument(
        "--output", type=Path, default=Path(__file__).with_name("results") / "final"
    )
    parser.add_argument("--threshold-sweep", action="store_true")
    parser.add_argument("--mp4", action="store_true")
    args = parser.parse_args()
    source = input_video(args.input)
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=True)
    baseline_worker(source, out)
    records = run(source, out, load_config(), out / "baseline.avi")
    baseline = [json.loads(line) for line in (out / "baseline.jsonl").read_text().splitlines()]
    if len(records) != len(baseline):
        raise ValueError("frame counts differ")
    probe = cv2.VideoCapture(str(source))
    fps = probe.get(cv2.CAP_PROP_FPS) or 30.0
    probe.release()
    cpu = (
        subprocess.check_output(["sysctl", "-n", "machdep.cpu.brand_string"], text=True).strip()
        if sys.platform == "darwin"
        else platform.processor()
    )
    report = dict(
        source=str(source),
        source_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
        frames=len(records),
        fps=fps,
        device=dict(
            cpu=cpu,
            platform=platform.platform(),
            python=sys.version.split()[0],
            opencv=cv2.__version__,
            numpy=np.__version__,
        ),
        eight=summary(records, fps),
        baseline=summary(baseline, fps),
        audit=audit(source, records, baseline, out),
        architecture="C++17 eight-neighbour search + OpenCV/NumPy geometry. No auxiliary planner.",
        baseline_commit=subprocess.check_output(
            ["git", "rev-parse", "HEAD"], cwd=ROOT, text=True
        ).strip(),
        timing_note="Algorithm timers exclude decode, debug rendering and encoding; first analyzed frame included. C++ library compilation and cached projection construction are startup work outside per-frame timing.",
    )
    if args.threshold_sweep:
        report["threshold_trials"] = sweep(source, out)
    (out / "report.json").write_text(json.dumps(report, ensure_ascii=False, indent=2))
    keys = (
        "frame",
        "time_s",
        "reference_path_valid",
        "valid",
        "near_valid",
        "far_valid",
        "mode",
        "boundary_mode",
        "left_count",
        "right_count",
        "left_stop",
        "right_stop",
        "observed_turn",
        "turn_memory",
        "finish_confirmed",
        "lookahead_mm",
        "confidence",
        "reason",
        "algorithm_ms",
        "boundary_ms",
    )
    with (out / "frames.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=keys)
        writer.writeheader()
        for r in records:
            writer.writerow({k: r[k] for k in keys})
    review_assets(source, records, out)
    if args.mp4:
        mp4_exports(out)
    print(
        json.dumps(
            {k: report[k] for k in ("eight", "baseline", "audit")}, ensure_ascii=False, indent=2
        )
    )


if __name__ == "__main__":
    main()
