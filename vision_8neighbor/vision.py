"""Standalone eight-neighbour pipeline; all output pixels use processing resolution."""

from pathlib import Path
import math
import time
import cv2
import numpy as np
import yaml
from .boundary import seeds, trace, ground_boundary, corners
from .geometry import Projection, arc_length, tangent
from .path import choose_reference


def load_config(path=None):
    return yaml.safe_load(Path(path or Path(__file__).with_name("config.yaml")).read_text())


def marker_parts(black):
    """Aligned internal dash components; protect continuous longitudinal tape."""
    h, w = black.shape
    _, labels, boxes, centers = cv2.connectedComponentsWithStats(black, connectivity=8)
    candidates = []
    for i in range(1, len(boxes)):
        x, y, bw, bh, area = boxes[i]
        if (
            6 <= bw <= w * 0.25
            and bh <= h * 0.06
            and bw >= 3 * bh
            and area >= 6
            and h * 0.1 < centers[i, 1] < h * 0.98
            and w * 0.08 < centers[i, 0] < w * 0.92
        ):
            candidates.append(i)
    best = []
    line = None
    for n, i in enumerate(candidates):
        for j in candidates[n + 1 :]:
            delta = centers[j] - centers[i]
            if abs(delta[0]) < w * 0.13 or abs(delta[1] / delta[0]) > 0.22:
                continue
            slope = delta[1] / delta[0]
            intercept = centers[i, 1] - slope * centers[i, 0]
            aligned = [
                k
                for k in candidates
                if abs(centers[k, 1] - slope * centers[k, 0] - intercept) < max(3, boxes[k, 3])
            ]
            xs = centers[aligned, 0]
            if (
                len(aligned) >= 2
                and xs.min() < w * 0.55
                and xs.max() > w * 0.45
                and len(aligned) > len(best)
            ):
                best, line = aligned, (slope, intercept)
    paint = np.zeros_like(black)
    if best:
        half = float(boxes[best, 3].max()) + 3
        vertical = cv2.morphologyEx(
            black, cv2.MORPH_OPEN, np.ones((int(half * 2 + 3) | 1, 1), np.uint8)
        )
        protected = cv2.dilate(vertical, np.ones((3, 3), np.uint8))
        yy, xx = np.ogrid[:h, :w]
        band = np.abs(yy - line[0] * xx - line[1]) <= half
        paint[(np.isin(labels, best)) | (band & (black > 0) & (protected == 0))] = 255
    return bool(best), paint


class EightNeighborVision:
    def __init__(self, config=None):
        self.config = config or load_config()
        self.projection = Projection(self.config)
        self.previous = ()
        self.width = float(self.config["track"]["lane_width_mm"])
        self.memory = ""
        self.pending = ""
        self.confirm = 0
        self.last_turn = None
        self.recovery = 0
        self.finish_count = 0
        self.finish_active = False
        self.finish_misses = 0
        self.frame_cache = {}

    def analyze(self, frame, now=None):
        start = time.perf_counter()
        now = time.monotonic() if now is None else float(now)
        cfg = self.config
        size = cfg["image"]
        track = cfg["track"]
        image = cv2.resize(frame, (size["width"], size["height"]), interpolation=cv2.INTER_AREA)
        gray = cv2.GaussianBlur(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY), (3, 3), 0)
        flag = cv2.THRESH_BINARY_INV | (cv2.THRESH_OTSU if size["threshold_mode"] == "otsu" else 0)
        threshold, raw = cv2.threshold(gray, size["threshold"], 255, flag)
        finish, paint = marker_parts(raw)
        was_finish = self.finish_active
        self.finish_count = self.finish_count + 1 if finish else 0
        self.finish_misses = 0 if finish else self.finish_misses + 1
        if self.finish_count >= track["finish_confirm_frames"]:
            self.finish_active = True
        if self.finish_misses >= track["finish_confirm_frames"]:
            self.finish_active = False
        black = raw.copy()
        if self.finish_active and finish:
            black[paint > 0] = 0
        h, w = black.shape
        free = (black == 0).astype(np.uint8)
        free[:2] = free[-2:] = 0
        free[:, :2] = free[:, -2:] = 0
        anchor = (w // 2, round(h * 0.94))
        road = np.zeros_like(free)
        if free[anchor[1], anchor[0]]:
            _, labels = cv2.connectedComponents(free, connectivity=4)
            road = (labels == labels[anchor[1], anchor[0]]).astype(np.uint8)
        seed_points = seeds(black, road, track["seed_rows"], self.memory)
        pre_ms = (time.perf_counter() - start) * 1000
        traces = {}
        boundaries = {side: np.empty((0, 2)) for side in ("left", "right")}
        features = []
        begin = time.perf_counter()
        for side, seed in seed_points.items():
            edge = trace(np.ascontiguousarray(black), road, seed, side, track["max_trace_points"])
            edge["raw_count"] = len(edge["points"])
            points = (
                edge["points"][:-20]
                if edge["stop"] == "tape_tip" and len(edge["points"]) > 24
                else edge["points"]
            )
            edge["points"] = points
            traces[side] = edge
            boundaries[side] = ground_boundary(points, self.projection, cfg)

        duplicate = False
        if len(traces) == 2:
            a = traces["left"]["points"]
            b = traces["right"]["points"]
            shared = np.intersect1d(
                a[:, 1].astype(int) * w + a[:, 0], b[:, 1].astype(int) * w + b[:, 0]
            ).size
            if shared > min(len(a), len(b)) * 0.25:
                duplicate = True
                discard = (
                    "right" if traces["left"]["seed"][1] >= traces["right"]["seed"][1] else "left"
                )
                boundaries[discard] = np.empty((0, 2))
                traces[discard]["stop"] = "same_boundary_opposite_hand"
        for side in ("left", "right"):
            features.extend([dict(q, side=side) for q in corners(boundaries[side], side)])
        trace_ms = (time.perf_counter() - begin) * 1000
        observed = {q["direction"] for q in features if q["outer"]}
        turn = next(iter(observed)) if len(observed) == 1 else ""
        if turn:
            self.confirm = self.confirm + 1 if self.pending == turn else 1
            self.pending = turn
            if self.confirm >= track["confirm_frames"]:
                self.memory = turn
                self.last_turn = now
        else:
            self.pending = ""
            self.confirm = 0
        begin = time.perf_counter()
        # Collision mask is semantic tape plus a pixel margin; no unknown region is free.
        collision = cv2.dilate(black, np.ones((3, 3), np.uint8))
        result = choose_reference(
            boundaries,
            self.projection,
            collision,
            road,
            self.width,
            self.previous,
            self.memory,
            track["max_reference_mm"],
        )
        if track["learn_width"] and result.get("measured_width"):
            measured = float(result["measured_width"])
            if 0.5 * track["lane_width_mm"] < measured < 1.5 * track["lane_width_mm"]:
                self.width = 0.7 * self.width + 0.3 * measured
        path = result.get("path", np.empty((0, 2)))
        uv = result.get("image_path", np.empty((0, 2)))
        valid = bool(result["valid"])
        length = result.get("length", 0.0)
        arc = arc_length(path)
        near_indices = (
            np.flatnonzero((uv[:, 1] >= 0.55 * (h - 1)) & (uv[:, 1] <= 0.78 * (h - 1)))
            if valid
            else np.empty(0, int)
        )
        near_valid = bool(
            len(near_indices) >= 2 and arc[near_indices[-1]] - arc[near_indices[0]] >= 8.0
        )
        near_distance = track["near_lookahead_mm"]
        far_distance = (
            track["curve_lookahead_mm"] if turn or self.memory else track["far_lookahead_mm"]
        )

        def preview(distance):
            if not valid or length < distance:
                return None
            return [float(np.interp(distance, arc, path[:, axis])) for axis in (0, 1)]

        near, far = preview(near_distance), preview(far_distance)
        heading = None
        curvature = None
        if valid:
            unit = tangent(path)
            headings = np.unwrap(np.arctan2(unit[:, 0], unit[:, 1]))
            heading = float(np.degrees(headings[0]))
            curvature = float(
                (headings[min(len(headings) - 1, 15)] - headings[0])
                / max(1.0, arc[min(len(arc) - 1, 15)])
            )
            self.previous = path.tolist()
            straight = not turn and abs(float(headings[-1] - headings[0])) < math.radians(12)
            self.recovery = self.recovery + 1 if straight else 0
            if self.recovery >= 4:
                self.memory = ""
        if self.last_turn is not None and now - self.last_turn > track["memory_s"] and not turn:
            self.memory = ""
        turning = (
            valid
            and self.memory
            and (turn or abs(curvature or 0.0) > 0.002 or abs(heading or 0.0) > 20)
        )
        mode = (
            ("turn_" + self.memory if turning else "recovery" if self.memory else "tracking")
            if valid
            else "lost"
        )
        if self.finish_active and valid and not turn:
            mode = "tracking"
        path_ms = (time.perf_counter() - begin) * 1000
        record = dict(
            reference_path_valid=valid,
            valid=valid and near_valid,
            near_valid=near_valid,
            far_valid=far is not None,
            reference_path=uv.tolist(),
            ground_path_mm=path.tolist(),
            near_preview_mm=near,
            far_preview_mm=far,
            near_preview_distance_mm=near_distance,
            far_preview_distance_mm=far_distance,
            lookahead_mm=length if near_valid else 0.0,
            observed_length_mm=length,
            start_gap_mm=(
                float(np.linalg.norm(path[0] - self.projection.to_ground([anchor])[0]))
                if valid
                else None
            ),
            confidence=result.get("confidence", 0.0),
            reason=result["reason"],
            mode=mode,
            boundary_mode=result.get("source", "none"),
            left_count=len(traces.get("left", {}).get("points", ())),
            right_count=len(traces.get("right", {}).get("points", ())),
            left_stop=traces.get("left", {}).get("stop", "no_seed"),
            right_stop=traces.get("right", {}).get("stop", "no_seed"),
            left_boundary_image=traces.get("left", {}).get("points", np.empty((0, 2))).tolist(),
            right_boundary_image=traces.get("right", {}).get("points", np.empty((0, 2))).tolist(),
            left_boundary_mm=boundaries["left"].tolist(),
            right_boundary_mm=boundaries["right"].tolist(),
            left_observed=len(boundaries["left"]) >= 3,
            right_observed=len(boundaries["right"]) >= 3,
            duplicate_boundary=duplicate,
            corners=features,
            observed_turn=turn,
            turn_memory=self.memory,
            turn_direction=self.memory if mode.startswith("turn_") else "",
            finish_candidate=finish,
            finish_confirmed=self.finish_active,
            finish_event=self.finish_active and not was_finish,
            threshold_used=float(threshold),
            lane_width_estimate_mm=self.width,
            geometry_approximate=self.projection.approximate,
            curvature_per_mm=curvature,
            path_heading_deg=heading,
            prefix_truncated=result.get("truncated", False),
            geometry_limited=result.get("geometry_limited", False),
            processing_mode="corner" if features or self.memory else "normal",
            preprocessing_ms=pre_ms,
            boundary_ms=trace_ms,
            path_ms=path_ms,
            native_trace_ms=sum(edge["native_ms"] for edge in traces.values()),
        )
        # Debug data is exposed but rendered only after the algorithm timer stops.
        self.frame_cache = dict(
            raw=raw, black=black, road=road, traces=traces, boundaries=boundaries
        )
        record["algorithm_ms"] = (time.perf_counter() - start) * 1000
        return record
