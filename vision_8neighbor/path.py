"""Reference paths directly from ordered boundary geometry; no local planner."""

import math
import cv2
import numpy as np
from .geometry import resample, smooth, tangent, arc_length
from .boundary import first_self_crossing


def offset_polyline(boundary, distance, side):
    if len(boundary) < 2:
        return np.empty((0, 2))
    # Piecewise offsets retain a corner instead of fitting x(y) across a transverse leg.
    poly = cv2.approxPolyDP(np.asarray(boundary, np.float32).reshape(-1, 1, 2), 12.0, False)[
        :, 0
    ].astype(float)
    d = np.diff(poly, axis=0)
    d /= np.maximum(np.linalg.norm(d, axis=1)[:, None], 1e-6)
    normal = np.c_[d[:, 1], -d[:, 0]] * (1 if side == "left" else -1)
    shifted = [poly[0] + distance * normal[0]]
    for i in range(1, len(poly) - 1):
        total = normal[i - 1] + normal[i]
        denominator = 1 + float(np.dot(normal[i - 1], normal[i]))
        delta = distance * total / max(0.01, denominator)
        if np.linalg.norm(delta) > distance * 2.5:
            shifted.extend([poly[i] + distance * normal[i - 1], poly[i] + distance * normal[i]])
        else:
            shifted.append(poly[i] + delta)
    shifted.append(poly[-1] + distance * normal[-1])
    shifted = np.asarray(shifted)
    # Inward offsets can put an intersection behind the first visible segment.
    # Remove that geometric reversal before clipping visibility; never emit a hairpin.
    while len(shifted) > 2 and np.dot(shifted[1] - shifted[0], d[0]) <= 0:
        shifted = shifted[1:]
        d = d[1:]
    return round_corners(shifted)


def round_corners(points):
    if len(points) < 3:
        return resample(points, 4.0)
    rounded = [points[0]]
    for i in range(1, len(points) - 1):
        before = points[i] - points[i - 1]
        after = points[i + 1] - points[i]
        length_a, length_b = np.linalg.norm(before), np.linalg.norm(after)
        cut = min(60.0, length_a * 0.3, length_b * 0.3)
        if cut < 4:
            rounded.append(points[i])
            continue
        a = points[i] - before / max(length_a, 1e-6) * cut
        b = points[i] + after / max(length_b, 1e-6) * cut
        t = np.linspace(0, 1, 9)[:, None]
        curve = (1 - t) ** 2 * a + 2 * (1 - t) * t * points[i] + t * t * b
        rounded.extend(curve)
    rounded.append(points[-1])
    return resample(rounded, 4.0)


def pair_boundaries(left, right, width):
    if len(left) < 3 or len(right) < 3:
        return np.empty((0, 2)), None
    unit = tangent(left)
    normals = np.c_[unit[:, 1], -unit[:, 0]]
    seg = np.diff(right, axis=0)
    offset = right[:-1][None, :, :] - left[:, None, :]
    cross = normals[:, None, 0] * seg[None, :, 1] - normals[:, None, 1] * seg[None, :, 0]
    safe = np.where(np.abs(cross) > 1e-6, cross, np.nan)
    distances = (offset[:, :, 0] * seg[None, :, 1] - offset[:, :, 1] * seg[None, :, 0]) / safe
    fraction = (
        offset[:, :, 0] * normals[:, None, 1] - offset[:, :, 1] * normals[:, None, 0]
    ) / safe
    good = (fraction >= 0) & (fraction <= 1) & (distances > width * 0.5) & (distances < width * 1.5)
    distances = np.where(good, distances, np.inf)
    nearest = distances.min(axis=1)
    observed = np.isfinite(nearest)
    if observed.sum() < 4:
        return np.empty((0, 2)), None
    median = float(np.median(nearest[observed]))
    observed &= np.abs(nearest - median) < median * 0.2
    if observed.sum() < 4:
        return np.empty((0, 2)), None
    groups = np.split(
        np.flatnonzero(observed), np.flatnonzero(np.diff(np.flatnonzero(observed)) > 1) + 1
    )
    group = groups[0]  # Never join a later matched section across an unobserved gap.
    if len(group) < 4:
        return np.empty((0, 2)), median
    mid = left[group] + normals[group] * nearest[group, None] / 2
    return resample(smooth(mid), 4.0), median


def prefix(path, projection, black, road):
    """Clip at first collision/unknown, including every connecting segment.

    A centerline may begin below the camera: only its leading out-of-view part
    is cropped, and no bridge from the vehicle to that visible section is invented.
    """
    p = np.asarray(path, float).reshape(-1, 2)
    if len(p) < 2:
        return np.empty((0, 2)), np.empty((0, 2)), False
    uv = projection.to_image(p)
    h, w = black.shape
    inside = (
        np.isfinite(uv).all(axis=1)
        & (uv[:, 0] >= 2)
        & (uv[:, 0] < w - 2)
        & (uv[:, 1] >= 2)
        & (uv[:, 1] < h - 2)
    )
    indices = np.flatnonzero(inside)
    if not len(indices):
        return np.empty((0, 2)), np.empty((0, 2)), True
    start = int(indices[0])
    p, uv, inside = p[start:], uv[start:], inside[start:]
    pixels = np.rint(uv).astype(int)
    good = (
        inside
        & (black[np.clip(pixels[:, 1], 0, h - 1), np.clip(pixels[:, 0], 0, w - 1)] == 0)
        & (road[np.clip(pixels[:, 1], 0, h - 1), np.clip(pixels[:, 0], 0, w - 1)] > 0)
    )
    bad = np.flatnonzero(~good)
    n = int(bad[0]) if len(bad) else len(p)
    p, uv = p[:n], uv[:n]
    if len(p) < 2:
        return np.empty((0, 2)), np.empty((0, 2)), True
    # Exact rasterized segments are tested; a single bad segment ends the prefix.
    lengths = np.maximum(1, np.ceil(np.max(np.abs(np.diff(uv, axis=0)), axis=1) * 2).astype(int))
    owners = np.repeat(np.arange(len(uv) - 1), lengths)
    starts = np.repeat(np.r_[0, np.cumsum(lengths)[:-1]], lengths)
    t = (np.arange(len(owners)) - starts) / lengths[owners]
    q = np.rint(uv[owners] + t[:, None] * (uv[owners + 1] - uv[owners])).astype(int)
    good = (black[q[:, 1], q[:, 0]] == 0) & (road[q[:, 1], q[:, 0]] > 0)
    bad = np.flatnonzero(~good)
    if len(bad):
        n = int(owners[bad[0]]) + int(t[bad[0]] > 0)
        p, uv = p[:n], uv[:n]
    return p, uv, start > 0 or len(p) < len(path)


def choose_reference(
    boundaries, projection, black, road, width, previous, turn_memory, maximum=600.0
):
    candidates = []
    pair, measured = pair_boundaries(boundaries["left"], boundaries["right"], width)
    if len(pair):
        # At low camera height, paired observations often begin farther away.
        # Extend them with the observed single-edge normal reference, not a fake row.
        near = offset_polyline(boundaries["left"], (measured or width) / 2, "left")
        if len(near) > 2:
            distances = np.linalg.norm(near - pair[0], axis=1)
            j = int(np.argmin(distances))
            aligned = np.dot(tangent(near)[j], tangent(pair)[0]) > 0.5
            if j > 0 and distances[j] < 60 and aligned:
                pair = resample(smooth(np.vstack((near[: j + 1], pair))), 4.0)
        candidates.append(("dual", pair, 0.85))
    for side in ("left", "right"):
        if len(boundaries[side]) >= 3:
            candidates.append(
                (
                    "single_" + side,
                    offset_polyline(boundaries[side], (measured or width) / 2, side),
                    0.6,
                )
            )
    choices = []
    for source, full, confidence in candidates:
        p, uv, truncated = prefix(full, projection, black, road)
        if len(p) > 1:
            keep = arc_length(p) <= maximum
            if not keep.all():
                p, uv, truncated = p[keep], uv[keep], True
        n = first_self_crossing(p)
        geometry_limited = n < len(p)
        if geometry_limited:
            p, uv, truncated = p[:n], uv[:n], True
        length = arc_length(p)[-1] if len(p) > 1 else 0.0
        if length < 60:
            continue
        # Both observations and near continuity matter; length alone cannot validate a road.
        score = min(length, 600.0) + (80 if source == "dual" else 0)
        if uv[:, 1].max() >= projection.h * 0.75 and uv[:, 1].min() < projection.h * 0.7:
            score += 120
        if len(previous) > 1:
            sample = p[:: max(1, len(p) // 30)]
            distance = float(
                np.median(
                    np.linalg.norm(
                        sample[:, None, :] - np.asarray(previous)[None, :, :], axis=2
                    ).min(axis=1)
                )
            )
            score -= min(150, distance)
        heading = math.atan2(p[-1, 0] - p[0, 0], p[-1, 1] - p[0, 1])
        if turn_memory and abs(heading) > 0.4 and ((heading > 0) != (turn_memory == "right")):
            score -= 150
        choices.append(
            (
                score,
                source,
                p,
                uv,
                confidence * (0.7 if geometry_limited else 1.0),
                length,
                truncated,
                geometry_limited,
            )
        )
    if not choices:
        return dict(valid=False, reason="no_verified_boundary_reference", measured_width=measured)
    _, source, p, uv, confidence, length, truncated, geometry_limited = max(
        choices, key=lambda q: q[0]
    )
    return dict(
        valid=True,
        source=source,
        path=p,
        image_path=uv,
        confidence=confidence * min(1, length / 180),
        length=length,
        truncated=truncated,
        geometry_limited=geometry_limited,
        measured_width=measured,
        reason="observed_" + source + ("_geometric_prefix" if geometry_limited else ""),
    )
