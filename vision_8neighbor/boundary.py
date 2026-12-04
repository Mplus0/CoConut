"""Independent left/right seeds and C++ eight-neighbour wall followers."""

import ctypes
import time
import cv2
import numpy as np
from .build import build
from .geometry import resample, smooth, arc_length

_LIBRARY = ctypes.CDLL(str(build()))
_ARRAY = np.ctypeslib.ndpointer(dtype=np.uint8, flags="C_CONTIGUOUS")
_LIBRARY.trace_edge.argtypes = (
    [_ARRAY, _ARRAY]
    + [ctypes.c_int] * 7
    + [ctypes.c_void_p, ctypes.c_void_p, ctypes.POINTER(ctypes.c_int)]
)
_LIBRARY.trace_edge.restype = ctypes.c_int
_LIBRARY.first_self_crossing.argtypes = [
    np.ctypeslib.ndpointer(dtype=np.float64, flags="C_CONTIGUOUS"),
    ctypes.c_int,
]
_LIBRARY.first_self_crossing.restype = ctypes.c_int


def first_self_crossing(points):
    p = np.ascontiguousarray(points, dtype=np.float64)
    return _LIBRARY.first_self_crossing(p, len(p))


_REASONS = ["point_limit", "image_edge", "gap_or_unknown", "repeated_state", "tape_tip"]


def seeds(black, road, rows, turn_memory=""):
    h, w = black.shape
    found = {}
    # A few horizontal probes acquire seeds only; they do not extract the boundary.
    for ratio in rows:
        y = round(ratio * (h - 1))
        center = w // 2
        if not road[y, center]:
            continue
        left = np.flatnonzero((road[y, 1:] > 0) & (black[y, :-1] > 0)) + 1
        right = np.flatnonzero((road[y, :-1] > 0) & (black[y, 1:] > 0))
        left = left[(left <= center) & (left >= 2)]
        right = right[(right >= center) & (right < w - 2)]
        if "left" not in found and len(left):
            x = int(left[-1])
            if black[y, x - 2]:
                found["left"] = (x, y, 6)
        if "right" not in found and len(right):
            x = int(right[0])
            if black[y, x + 2]:
                found["right"] = (x, y, 2)
        if len(found) == 2:
            break
    # When a transverse outer boundary is all that remains visible, its handedness
    # needs an already observed turn; a bare horizontal line cannot decide left/right.
    if not found and turn_memory:
        side = "left" if turn_memory == "right" else "right"
        for x in (w // 2, round(w * 0.35), round(w * 0.65)):
            for y in range(round(h * 0.94), 3, -1):
                if road[y, x] and black[y - 1, x] and black[y - 2, x]:
                    found[side] = (x, y, 0)
                    break
            if found:
                break
    return found


def trace(black, road, seed, side, maximum):
    points = np.empty((maximum, 2), np.int16)
    directions = np.zeros(maximum, np.uint8)
    reason = ctypes.c_int()
    x, y, back = seed
    started = time.perf_counter()
    n = _LIBRARY.trace_edge(
        black,
        road,
        black.shape[1],
        black.shape[0],
        x,
        y,
        back,
        1 if side == "left" else -1,
        maximum,
        points.ctypes.data,
        directions.ctypes.data,
        ctypes.byref(reason),
    )
    native_ms = (time.perf_counter() - started) * 1000
    return dict(
        points=points[:n].copy(),
        directions=directions[:n].copy(),
        stop=_REASONS[reason.value],
        seed=(x, y),
        native_ms=native_ms,
    )


def ground_boundary(pixel_points, projection, config):
    p = np.asarray(pixel_points)
    if len(p) < 3:
        return np.empty((0, 2))
    # A median removes single-pixel contour teeth before IPM magnifies them.
    filtered = p.astype(float)
    if len(p) >= 5:
        filtered[2:-2] = np.median(np.lib.stride_tricks.sliding_window_view(p, 5, axis=0), axis=-1)
    q = projection.to_ground(filtered[::2])
    distance = np.linalg.norm(np.diff(q, axis=0), axis=1)
    bad = np.flatnonzero(
        (~np.isfinite(q).all(axis=1)) | (q[:, 1] < 0) | (q[:, 1] > config["ground"]["forward_mm"])
    )
    n = int(bad[0]) if len(bad) else len(q)
    gaps = np.flatnonzero(distance[: max(0, n - 1)] > 60)
    if len(gaps):
        n = min(n, int(gaps[0]) + 1)
    q = q[:n]
    if len(q) < 2:
        return np.empty((0, 2))
    q = resample(q, config["track"]["resample_mm"])
    q = smooth(q)
    s = arc_length(q)
    return q[s <= config["track"]["max_ground_length_mm"]]


def corners(points, side):
    if len(points) < 9:
        return []
    span = 3
    found = []
    for i in range(span, len(points) - span):
        a = points[i] - points[i - span]
        b = points[i + span] - points[i]
        if min(np.linalg.norm(a), np.linalg.norm(b)) < 15:
            continue
        angle = float(np.degrees(np.arctan2(a[1] * b[0] - a[0] * b[1], np.dot(a, b))))
        if 45 <= abs(angle) <= 145:
            found.append((i, angle))
    # Nonmaximum suppression over neighbouring equal-distance samples.
    selected = []
    for i, angle in sorted(found, key=lambda q: abs(q[1]), reverse=True):
        if all(abs(i - j) > 6 for j, _ in selected):
            selected.append((i, angle))
    return [
        dict(
            index=i,
            point=points[i].tolist(),
            angle_deg=angle,
            kind=(
                "right_angle"
                if 75 <= abs(angle) <= 105
                else "acute" if abs(angle) > 105 else "bend"
            ),
            direction="right" if angle > 0 else "left",
            outer=(side == "left" and angle > 0) or (side == "right" and angle < 0),
        )
        for i, angle in sorted(selected)
    ]
