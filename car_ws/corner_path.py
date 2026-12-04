"""小规模预计算局部候选与当前图像证据；路径可用不等于出口确认。"""
import math
import cv2
import numpy as np


def candidate_paths(config):
    step = config.grid_mm/3
    y = np.arange(0., config.max_path_mm+step/2, step)
    paths = [('straight', np.c_[np.zeros_like(y), y])]
    for radius in (40., 60., 100., 160., 240., 360.):
        for lead in (0., 60., 120.):
            arc = min(config.max_path_mm-lead, radius*math.radians(115))
            t = np.linspace(0, arc/radius, int(arc/step)+2)
            entry_y = np.arange(0., lead, step)
            entry = np.c_[np.zeros_like(entry_y), entry_y]
            for sign, direction in ((-1, 'left'), (1, 'right')):
                curve = np.c_[sign*radius*(1-np.cos(t)), lead+radius*np.sin(t)]
                paths.append((direction, np.vstack((entry, curve))))
    return tuple(paths)


def image_prefix(mask, path):
    """仅保留从起点连续可见的无黑区前缀，逐段稠密采样含点间连线。"""
    p = np.asarray(path, float).reshape(-1, 2)
    if len(p) < 2 or not np.isfinite(p).all():
        return 0
    h, w = mask.shape
    lengths = np.maximum(1, np.ceil(np.max(np.abs(np.diff(p, axis=0)), axis=1)*2).astype(int))
    owners = np.repeat(np.arange(len(p)-1), lengths)
    starts = np.repeat(np.r_[0, np.cumsum(lengths)[:-1]], lengths)
    t = (np.arange(len(owners))-starts)/lengths[owners]
    q = p[owners]+t[:, None]*(p[owners+1]-p[owners])
    pixels = np.rint(q).astype(int)
    inside = (pixels[:, 0] >= 0) & (pixels[:, 0] < w) & (pixels[:, 1] >= 0) & (pixels[:, 1] < h)
    good = inside & (mask[np.clip(pixels[:, 1], 0, h-1), np.clip(pixels[:, 0], 0, w-1)] == 0)
    bad = np.flatnonzero(~good)
    if len(bad):
        return int(owners[bad[0]])+int(t[bad[0]] > 0)
    last = np.rint(p[-1]).astype(int)
    return len(p) if 0 <= last[0] < w and 0 <= last[1] < h and not mask[last[1], last[0]] else len(p)-1


def clear_image_path(mask, path):
    return len(path) >= 2 and image_prefix(mask, path) == len(path)


def finish_markings(mask):
    """识别规则对齐的内部短条，允许首尾短条接在侧边上。

    paint包含短条及同排的附着短横段，纵向持续的侧边受保护；绝不整行擦除。
    """
    h, w = mask.shape
    _, labels, stats, centers = cv2.connectedComponentsWithStats(mask, connectivity=8)
    ids = np.arange(1, len(stats))
    boxes, xy = stats[1:], centers[1:]
    widths, heights = boxes[:, cv2.CC_STAT_WIDTH], boxes[:, cv2.CC_STAT_HEIGHT]
    bars = ((widths >= w*.018) & (widths <= w*.25) & (heights <= h*.06) &
            (widths >= heights*3) & (boxes[:, cv2.CC_STAT_AREA] >= 6) &
            (xy[:, 1] > h*.1) & (xy[:, 1] < h*.98) &
            (xy[:, 0] > w*.08) & (xy[:, 0] < w*.92))
    ids, xy, widths, heights = ids[bars], xy[bars], widths[bars], heights[bars]
    empty = dict(candidate=False, paint=np.zeros_like(mask), line=None, half_band=0., bar_width=0.)
    if len(ids) < 2:
        return empty
    order = np.argsort(xy[:, 0])
    ids, xy, widths, heights = ids[order], xy[order], widths[order], heights[order]
    best = None
    for i in range(len(ids)-1):
        for j in range(i+1, len(ids)):
            dx, dy = xy[j]-xy[i]
            if dx < w*.13 or abs(dy/dx) > .22:
                continue
            slope = dy/dx
            intercept = xy[i, 1]-slope*xy[i, 0]
            aligned = np.abs(xy[:, 1]-(slope*xy[:, 0]+intercept)) <= max(2., float(np.median(heights)))
            x = xy[aligned, 0]
            sizes = widths[aligned]
            if len(x) < 2 or x[0] > w*.55 or x[-1] < w*.45:
                continue
            gaps = np.diff(x)-(sizes[:-1]+sizes[1:])/2
            if (gaps < 3).any() or (gaps > np.median(sizes)*2.5).any() or sizes.max() > sizes.min()*2:
                continue
            score = len(x)*w+np.ptp(x)
            if best is None or score > best[0]:
                best = (score, aligned, slope, intercept)
    if best is None:
        return empty
    _, active, slope, intercept = best
    half_band = float(np.max(heights[active]))+3.
    # 附着在侧边上的短横段也属于同一标线；用纵向持续性保护连续侧边。
    # 仅在已检测到规则短条的窄带内分离标线，不擦除整行黑区。
    kernel_height = int(half_band*2+3) | 1
    longitudinal = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((kernel_height, 1), np.uint8))
    protected = cv2.dilate(longitudinal, np.ones((3, 3), np.uint8))
    yy, xx = np.ogrid[:h, :w]
    band = np.abs(yy-(slope*xx+intercept)) <= half_band
    paint = np.isin(labels, ids[active]) | (band & (mask > 0) & (protected == 0))
    return dict(candidate=True, paint=paint.astype(np.uint8)*255,
                line=(float(slope), float(intercept)), half_band=half_band,
                bar_width=float(np.median(widths[active])))


def finish_evidence(mask):
    return finish_markings(mask)['candidate']


def path_shape(path, window_mm=100.):
    """固定近距离弧长窗口的方向/曲率描述，和候选总长度无关。"""
    p = np.asarray(path, float).reshape(-1, 2)
    if len(p) < 2:
        return 0., 0.
    arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))]
    distance = min(window_mm, arc[-1])
    if distance < 1e-6:
        return 0., 0.
    query = np.array([0., distance/2, distance])
    q = np.c_[np.interp(query, arc, p[:, 0]), np.interp(query, arc, p[:, 1])]
    d = np.diff(q, axis=0)
    angles = np.arctan2(d[:, 0], d[:, 1])
    turn = math.atan2(math.sin(angles[1]-angles[0]), math.cos(angles[1]-angles[0]))
    return float(angles[0]), float(turn/(distance/2))


def handoff_path(path, previous, heading_change):
    """仅在来源切换时修正近段方向/曲率；100mm后完全回到当前帧轨迹。"""
    p = np.asarray(path, float)
    angle, curvature = path_shape(p)
    old_angle, old_curvature = path_shape(previous)
    difference = old_angle+heading_change-angle
    difference = math.atan2(math.sin(difference), math.cos(difference))
    if abs(difference) < math.radians(4) and abs(old_curvature-curvature) < .0015:
        return p, False
    arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))]
    window = min(100., arc[-1])
    taper = np.maximum(0., 1-arc/window)**2
    direction = math.tan(float(np.clip(difference, -math.pi/6, math.pi/6)))*.5
    bend = float(np.clip(old_curvature-curvature, -.01, .01))*.5
    shift = taper*(direction*arc+.5*bend*arc*arc)
    normal = np.array([math.cos(angle), -math.sin(angle)])
    return p+shift[:, None]*normal, True


def corner_evidence(mask, seeds, projector, anchor, heading, markings=None):
    """连续横向边界与连接到已跟踪侧边的折角。方向证据与可行轨迹分开。"""
    h, w = mask.shape
    origin = np.asarray(anchor, float)
    forward = np.array([math.sin(heading), math.cos(heading)])
    wall_distance = float('inf')
    roi = mask.copy()
    roi[round(h*.93):] = 0
    lines = cv2.HoughLinesP(roi, 1, np.pi/180, 30, minLineLength=round(w*.23), maxLineGap=3)
    if lines is not None:
        segments = projector.image_to_ground(lines[:, 0].reshape(-1, 2)).reshape(-1, 2, 2)
        for a, b in segments:
            delta = b-a
            length = np.linalg.norm(delta)
            cross = forward[0]*delta[1]-forward[1]*delta[0]
            if not np.isfinite(length) or length < 80 or abs(cross) < length*.65:
                continue
            offset = a-origin
            distance = (offset[0]*delta[1]-offset[1]*delta[0])/cross
            fraction = (offset[0]*forward[1]-offset[1]*forward[0])/cross
            if 25 < distance < 650 and -.05 <= fraction <= 1.05:
                wall_distance = min(wall_distance, float(distance))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    hints = []
    for side, seed in seeds:
        if len(seed) < 2:
            continue
        target = np.asarray(seed[0])
        matches = []
        for contour in contours:
            p = contour[:, 0]
            if len(p) < 20:
                continue
            distances = np.linalg.norm(p-target, axis=1)
            i = int(np.argmin(distances))
            if distances[i] <= 4:
                matches.append((distances[i], p, i))
        if not matches:
            continue
        _, p, i = min(matches, key=lambda q: q[0])
        n, probe = len(p), 6
        direction = min((-1, 1), key=lambda d: p[(i+d*probe) % n, 1])
        chain = p[(i+direction*np.arange(n)) % n]
        k = np.arange(n)
        end = ((chain[:, 0] <= 1) | (chain[:, 0] >= w-2) | (chain[:, 1] <= 1) |
               (chain[:, 1] > target[1]+5)) & (k > 12)
        ends = np.flatnonzero(end)
        if len(ends):
            chain = chain[:ends[0]+1]
        poly = cv2.approxPolyDP(chain.astype(np.float32).reshape(-1, 1, 2), 2.5, False)[:, 0]
        if len(poly) < 3:
            continue
        ground = projector.image_to_ground(poly)
        delta = np.diff(ground, axis=0)
        lengths = np.linalg.norm(delta, axis=1)
        for j in range(1, len(delta)):
            if markings is not None and markings['line'] is not None:
                slope, intercept = markings['line']
                # 只忽略短的、与已确认虚线同排的边界附着横段；长连续转弯边不受影响。
                on_marking = abs(poly[j, 1]-(slope*poly[j, 0]+intercept)) <= markings['half_band']
                short_spur = np.linalg.norm(poly[j+1]-poly[j]) <= markings['bar_width']*2.5
                if on_marking and short_spur:
                    continue
            if min(lengths[j-1], lengths[j]) < 35 or np.linalg.norm(poly[j+1]-poly[j]) < w*.10:
                continue
            before, after = np.arctan2(delta[j-1, 0], delta[j-1, 1]), np.arctan2(delta[j, 0], delta[j, 1])
            angle = math.atan2(math.sin(after-before), math.cos(after-before))
            if (side == 'left' and angle > math.radians(35)) or (side == 'right' and angle < -math.radians(35)):
                distance = float(np.dot(ground[j]-origin, forward))
                if -30 < distance < 650:
                    hints.append(('right' if angle > 0 else 'left', abs(angle), distance))
                    break
    directions = {q[0] for q in hints}
    if len(directions) == 1:
        hint = max(hints, key=lambda q: q[1])
        return dict(direction=hint[0], strength=.85, wall_mm=wall_distance,
                    bend_mm=hint[2], angle_deg=math.degrees(hint[1]))
    return dict(direction='', strength=0., wall_mm=wall_distance, bend_mm=float('inf'), angle_deg=0.)
