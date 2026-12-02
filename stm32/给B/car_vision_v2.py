#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
椰椰杯 · 视觉端参考实现 v2（成员B 参考，不要直接整体替换你的代码）

相比 v1 改了 8 处，每处都标了 [P0-x] / [P1-x]，对应《视觉代码评审_给B.md》：
  [P0-2][P0-3] 丢线发哨兵 0x7FFF，不再发 last_error 蒙混过关
  [P1-1]      双边界模式：左右两组轮廓各取质心，用中点（单线模式固定跟一条边）
  [P1-2]      目标点改成 TARGET_X_RATIO，不再强求黑线跑到画面正中
  [P1-3]      定步长节流，真正跑满目标频率
  [P1-4]      死区 + 一阶低通，质心抖动不进舵机
  [P1-5]      轮廓面积/长宽比/位置合理性检查，挡掉阴影和桌角
  [v5-P0-1]   只看得到一侧边界时，用"半车道偏移"估出虚拟车道中心，
              而不是把那条边界拉到画面正中（否则等于贴着边界开，锐角弯必出界）
  [v5-P0-2]   终点线：只扫 ROI 下半部 + 连续 3 帧确认 + 起步 3 秒内不判；
              确认后发 02 并**停止发传感器帧**（STM32 侧 02 是锁存的）
  另外：网页推流（Flask MJPEG）**保留**，但它是旁路线程，没人看网页也照常控制。

协议（与成员A 的 robot_config.h 严格一致，v2 = 6 字节帧）：
  传感器帧  AA + err高8位 + err低8位 + head高8位 + head低8位 + 55
            err 为 int16，量程 ±320；head = int(角度 × 100)（2650 = 26.50°）
  丢线哨兵  AA 7F FF 7F FF 55（偏差和航向都填 0x7FFF），表示"我没看到线"
  指令帧    AB + cmd + (~cmd & 0xFF) + 55        cmd: 01 起步 / 02 停车
  上行帧    BB + state + vl高 + vl低 + vr高 + vr低 + 55    （可选读取，调试用）

【航向角的注意】成员A 的 STM32 只取 |head| 参与降速，不拿它做转向，
因为 cv2.minAreaRect 的角度约定随 OpenCV 版本变（4.5+ 返回 [0,90) 无符号），
左倾右倾可能算成同一个数。本文件 dual 模式下用左右两条边质心连线算角度，
那个是真正带符号的；single 模式退化成 minAreaRect，符号不可信，只能看绝对值。
"""

import math
import struct
import sys
import threading
import time

import cv2

# ============================ 配置区 ============================
SERIAL_PORT = "/dev/ttyUSB0"
BAUD_RATE   = 115200

CAMERA_INDEX = 8
FRAME_W, FRAME_H = 640, 480

THRESHOLD_VALUE = 60        # 固定阈值；换场地必须重新标定，或用 --otsu 对照
ROI_Y_START     = 240       # 只看下半部分（越靠下越近，转弯信息在近处）
MIN_AREA        = 100       # 最小轮廓面积（像素）
MAX_AREA_RATIO  = 0.45      # 轮廓不能大到吃掉半个画面

# 循迹模式：
#   "edge"   —— **单边循迹（默认，推荐）**：只认一条边（内侧那条），
#               再把"车道中心"假设在它内侧 EDGE_HALF_LANE_PX 处。
#               优点：低机位也稳，不会被另一条边突然消失搞乱；
#               代价：半车道宽度必须量准，否则整圈都会偏一侧。
#   "dual"   —— 双边：左右各取一条，用中点当车道路径。机位高、两条边都在画面里时才用。
#   "single" —— 单条黑线循迹（赛道只有一条线、没有白路面时才用）
FOLLOW_MODE = "edge"

# 单边模式跟哪一侧：
#   'left'  = 跟**外侧**边（顺时针绕圈时，外侧在左手边）—— 推荐
#   'right' = 跟内侧边
# 为什么跟外侧：急弯处**内侧边会先从画面里消失**，外侧边一直连续到弯顶，
# 而且外侧边的直角折点正好就是"该打方向了"的位置。
EDGE_SIDE = "left"

# 单边模式下，"看到的这条边"到"车道中心"的像素距离（= 白道宽度的一半，按画面底部标定）
EDGE_HALF_LANE_PX = 150

# 单边模式的"跳变护栏"：一帧里测到的中心位置比上一帧跳超过这么多像素，
# 说明看到的已经不是刚才那条边（急弯处内侧边消失、外侧边跳进来），
# 这种值必须丢掉 —— 否则 300 像素的跳变会让车瞬间"急打方向"甚至原地打转。
EDGE_JUMP_LIMIT_PX = 80

# ---- 直角检测（单边模式）----
# 在外侧边上找一个 75~105 度的折点 = 赛道的直角弯。
# 折点"到车跟前"时不再慢慢跟线，而是直接给一个固定的转向量冲过去。
# 这是"看到直角才转"的落地方式：靠事件（检测到角）而不是靠偏差慢慢累积。
CORNER_ENABLE       = True
CORNER_ANGLE_MIN    = 75.0     # 小于这个角度算锐角（也可能是轮廓毛刺，宁可不认）
CORNER_ANGLE_MAX    = 105.0
CORNER_NEAR_RATIO   = 0.45     # 折点在 ROI 高度的这个比例以下才算"已到跟前"
CORNER_KICK_PX      = 180      # 冲过弯道时给的偏差量（相当于固定打舵）
CORNER_HOLD_FRAMES  = 6        # 检测到之后持续这么多帧（约 200ms），防止一帧抖动就退出

# 单边模式的丢线帧数：比 LOST_FRAMES(2) 长得多。
# 急弯里内侧边从画面消失是正常的，这时候正确做法是"保持上一次的偏差继续打方向"滑过去，
# 而不是立刻报丢线让 STM32 进找线模式（那会原地打转）。
EDGE_LOST_FRAMES = 6

TARGET_X_RATIO = 0.5        # 希望"线"出现在画面宽度哪个比例处（0.5 = 正中）
DEADBAND_PX    = 8          # 死区，偏差小于这个值不修正
EMA_ALPHA      = 0.6        # 一阶低通系数，越大越信任当前帧

TARGET_HZ      = 30.0       # 发送频率（成员A 要求 ≥20Hz）
LOST_SENTINEL  = 0x7FFF     # 丢线哨兵（deviation 字段）
LOST_FRAMES    = 2          # 连续多少帧找不到才判"丢线"；2 帧 ≈ 60~100ms

END_LINE_RATIO = 0.60       # 终点线：某一行 60% 以上是黑的就认为到终点
END_LINE_ROW_FROM = 0.55    # 只从 ROI 高度的 55% 往下扫：线必须在"车跟前"，远处看到的不算
END_LINE_CONFIRM = 3        # 连续命中 3 帧才认（单帧误判 = 半场就停车）
END_LINE_MIN_RUN_S = 3.0    # 起步后至少跑 3 秒才允许判终点

# ---- 网页推流（默认开着，用浏览器看画面，不需要板子接显示器）----
# 推流是"旁路"：视觉循环把最新 JPEG 丢进槽里，Flask 线程自己去取。
# 也就是说没人看网页时控制循环照常跑——这和老版本"控制写在生成器里"是本质区别。
WEB_ENABLE  = True
WEB_PORT    = 5000
WEB_QUALITY = 70            # JPEG 质量，70 足够看，再高只是费 CPU

# ---- 单边界退化 ----
# dual 模式只看到一侧时（锐角弯很常见），不能把那条边拉到画面正中（那是贴着线开），
# 要假设"车道中心"在它内侧这么远的地方。
SINGLE_SIDE_HALF_LANE_PX = 160

DEBUG_SHOW     = False      # 有显示器时想用 imshow 再打开；无头设备会崩，网页推流才是主通道
# ===============================================================


def open_camera():
    cap = cv2.VideoCapture(CAMERA_INDEX, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, FRAME_W)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, FRAME_H)
    # MJPG 通常能把 USB 摄像头的实际帧率翻倍（YUYV 在 USB2 上带宽吃紧）
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FPS, 30)
    if not cap.isOpened():
        return None
    return cap


def open_serial():
    try:
        import serial
    except ImportError:
        print("⚠️ 没装 pyserial：pip install pyserial")
        return None
    try:
        s = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=0.01)
        print(f"✅ 串口 {SERIAL_PORT} 已连接")
        return s
    except Exception as e:                       # [P2] 别用裸 except，至少把原因打出来
        print(f"⚠️ 串口打不开（{e}），进入纯视觉调试模式")
        return None


def find_contours(binary):
    """兼容 OpenCV 4（返回 2 个值）；4 和 5 的调用签名差异这里抹平。"""
    res = cv2.findContours(binary, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    return res[0]


def pick_blob(contours, roi_area):
    """在轮廓里挑一个"最像赛道"的，返回 (cx, cy, contour) 或 None。"""
    best, best_score = None, 0.0
    for c in contours:
        area = cv2.contourArea(c)
        if area < MIN_AREA:
            continue
        if area / roi_area > MAX_AREA_RATIO:      # [P1-5] 太大 = 把地面/阴影吃进来了
            continue
        x, y, w, h = cv2.boundingRect(c)
        if h <= 0 or w / float(h) < 0.15:         # [P1-5] 细长竖条，不像边界
            continue
        m = cv2.moments(c)
        if m["m00"] <= 0:
            continue
        cx = m["m10"] / m["m00"]
        cy = m["m01"] / m["m00"]
        if area > best_score:
            best_score = area
            best = (cx, cy, c)
    return best


def pick_pair(contours, roi_area, center_x):
    """双边界模式：按质心 x 是否在画面中心左边，分成左右两组各取一个。"""
    left = right = None
    for c in contours:
        area = cv2.contourArea(c)
        if area < MIN_AREA or area / roi_area > MAX_AREA_RATIO:
            continue
        m = cv2.moments(c)
        if m["m00"] <= 0:
            continue
        cx = m["m10"] / m["m00"]
        cy = m["m01"] / m["m00"]
        if cx < center_x:
            if left is None or area > left[2]:
                left = (cx, cy, area)
        else:
            if right is None or area > right[2]:
                right = (cx, cy, area)
    return left, right


def pick_side(contours, roi_area, side, center_x):
    """单边模式：只挑指定那一侧的边界轮廓，返回 (cx, cy, contour) 或 None。"""
    best, best_area = None, 0.0
    for c in contours:
        area = cv2.contourArea(c)
        if area < MIN_AREA or area / roi_area > MAX_AREA_RATIO:
            continue
        m = cv2.moments(c)
        if m["m00"] <= 0:
            continue
        cx = m["m10"] / m["m00"]
        cy = m["m01"] / m["m00"]
        on_side = (cx < center_x) if side == "left" else (cx >= center_x)
        if on_side and area > best_area:
            best_area = area
            best = (cx, cy, c)
    return best


def detect_corner(contour, roi_h, side):
    """在这条边界轮廓上找"直角折点"，返回 (顶点x, 顶点y, 角度) 或 None。

    原理：把轮廓多边形化，看每个顶点的转角。赛道拐弯处外侧边一定有接近 90 度的折点，
    而直道、缓慢弯道的折点在 120 度以上。再要求折点已经"到车跟前"（y 足够大），
    这样远处弯道不会让我们提前打方向。
    """
    peri = cv2.arcLength(contour, True)
    if peri < 40:
        return None
    approx = cv2.approxPolyDP(contour, 0.02 * peri, True)
    pts = approx.reshape(-1, 2)
    n = len(pts)
    if n < 3:
        return None
    best = None
    for i in range(n):
        p = pts[i].astype(float)
        v1 = pts[i - 1].astype(float) - p
        v2 = pts[(i + 1) % n].astype(float) - p
        n1 = float(np.hypot(v1[0], v1[1]))
        n2 = float(np.hypot(v2[0], v2[1]))
        if n1 < 6.0 or n2 < 6.0:          # 太短的边不可信（毛刺）
            continue
        cosv = float((v1[0] * v2[0] + v1[1] * v2[1]) / (n1 * n2))
        cosv = max(-1.0, min(1.0, cosv))
        ang = math.degrees(math.acos(cosv))
        if ang < CORNER_ANGLE_MIN or ang > CORNER_ANGLE_MAX:
            continue
        if p[1] < roi_h * CORNER_NEAR_RATIO:   # 折点还在远处
            continue
        if best is None or p[1] > best[1]:     # 取离车最近的那个折点
            best = (p[0], p[1], ang)
    return best


def end_line_detected(binary, roi_w):
    """终点线检测：某一行 60% 以上是黑的。返回 True/False。

    只看 ROI 下半部（END_LINE_ROW_FROM 以下）：终点线必须已经到车跟前了，
    远处弯道边线收拢、地上一道阴影都会误判，那都是"提前半米停车"的根源。

    实现细节：以前是 `for y in range(y0, h, 6)` 隔行扫，1~2 像素宽的终点横线
    可能整条都落在采样间隔里被漏掉（实测过，会时灵时不灵）。这里改成整段向量化，
    不跳行，代价只是一次 sum(axis=1)，在 640×100 上不到 0.1ms。
    """
    h = binary.shape[0]
    y0 = int(h * END_LINE_ROW_FROM)
    band = binary[y0:h]
    if band.size == 0:
        return False
    black_per_row = (band > 0).sum(axis=1)
    return bool((black_per_row > roi_w * END_LINE_RATIO).any())


# ============================ 网页推流（旁路） ============================
# 结构：控制循环只管算 + 发串口 + 把 JPEG 丢进槽；Flask 在另一个线程里读槽。
# 这样"有没有人看网页"完全不影响控制——这是 v1 那个致命 bug 的修法。
_web_lock = threading.Lock()
_web_jpeg = None


def web_publish(img_bgr):
    """把一帧存成 JPEG 放进槽里（供 Flask 线程取）。失败只打一次警告，不影响控制。"""
    global _web_jpeg
    ok, buf = cv2.imencode(".jpg", img_bgr,
                           [int(cv2.IMWRITE_JPEG_QUALITY), WEB_QUALITY])
    if not ok:
        return
    with _web_lock:
        _web_jpeg = buf.tobytes()


def web_start():
    """起 Flask 线程。没装 flask 就只打印提示，控制功能照常。"""
    try:
        from flask import Flask, Response
    except ImportError:
        print("⚠️ 没装 flask：网页推流关闭（sudo pip3 install flask），控制照常")
        return None

    app = Flask(__name__)

    def gen():
        while True:
            with _web_lock:
                buf = _web_jpeg
            if buf is None:
                time.sleep(0.05)
                continue
            yield (b"--frame\r\n"
                   b"Content-Type: image/jpeg\r\n\r\n" + buf + b"\r\n")

    @app.route("/")
    def index():
        return Response(gen(), mimetype="multipart/x-mixed-replace; boundary=frame")

    @app.route("/snap")
    def snap():
        with _web_lock:
            buf = _web_jpeg
        if buf is None:
            return "no frame yet", 503
        return Response(buf, mimetype="image/jpeg")

    def run():
        app.run(host="0.0.0.0", port=WEB_PORT, threaded=True, use_reloader=False)

    threading.Thread(target=run, daemon=True).start()
    print(f"🌐 网页看画面: http://<板子IP>:{WEB_PORT}/   （单张快照 /snap）")
    print("   RTSP 插件里看不到 UDP 时，用浏览器直接开这个地址最省事")
    return app
# =========================================================================


def _i16(v):
    """截到 int16 范围，再按无符号打包，避免负数写出 0xFFFFxxxx。"""
    return max(-32768, min(32767, int(v)))


def send_sensor(ser, err, heading_deg=0.0):
    """发送 6 字节传感器帧：AA err(2) head(2) 55。

    err 除了哨兵 0x7FFF 之外，取值范围应在 ±320；
    heading_deg 单位是度，内部 ×100 变成 int16（范围 ±327°，足够）。
    """
    e = _i16(err)
    h = _i16(round(heading_deg * 100.0))
    ser.write(bytes([0xAA,
                     (e >> 8) & 0xFF, e & 0xFF,
                     (h >> 8) & 0xFF, h & 0xFF,
                     0x55]))


def send_lost(ser):
    """丢线哨兵：偏差和航向两个字段全填 0x7FFF（6 字节整帧）。"""
    ser.write(bytes([0xAA, 0x7F, 0xFF, 0x7F, 0xFF, 0x55]))


def heading_from_pair(left, right):
    """dual 模式：左右两条边质心连线的倾角（度）。

    车正对赛道时两条边在同一个高度 -> dy ≈ 0 -> 0°；
    车头左偏时画面里的赛道整体旋转，连线出现倾角。
    这个角度是**真的带符号**的（不会像 minAreaRect 那样左右不分）。
    left/right 都是 (cx, cy, ...) 形式。
    """
    dx = right[0] - left[0]
    dy = right[1] - left[1]
    if abs(dx) < 1e-6:
        return 0.0
    ang = math.degrees(math.atan2(dy, dx))
    # 只关心"相对水平线的倾斜"，90° 以上等价于负的倾斜
    if ang > 90.0:
        ang -= 180.0
    if ang < -90.0:
        ang += 180.0
    return ang


def heading_from_contour(c):
    """single 模式：用 fitLine 拟合黑块的主方向，算它相对**竖直方向**歪了多少度。

    为什么不用 minAreaRect 的 rect[2]：
      那是"长轴与水平轴的夹角"，OpenCV 4.5 前后约定还会变（直道可能读 0，
      也可能读 90），再叠加摄像头俯角，"直道读数"到底是多少根本没法保证。
      fitLine 给的是方向向量本身，没有版本约定问题：
        vx = 每往上走一个像素，横向偏移多少
        车头正对赛道时边界线竖直 → vx ≈ 0 → 0°
        车头右偏 → 线在画面里向右倒 → vx > 0 → 正角度
    返回值单位是度，**带符号**（左偏为负、右偏为正）。
    注意俯角会带来一个固定偏移（俯角越大越明显），这个偏移要靠 STM32 那边
    的 HEADING_ZERO_DEG 标定掉，不是一个"理论上等于 0"的量。
    """
    vx, vy, _x0, _y0 = cv2.fitLine(c, cv2.DIST_L2, 0, 0.01, 0.01).ravel()
    # 统一成"朝上"的方向：画面 y 轴朝下，所以向上 = -vy
    if vy > 0:
        vx, vy = -vx, -vy
    ang = math.degrees(math.atan2(vx, -vy))
    return ang


def send_cmd(ser, cmd):
    ser.write(bytes([0xAB, cmd & 0xFF, (~cmd) & 0xFF, 0x55]))


def drain_telemetry(ser, buf):
    """非阻塞读上行帧，打印底盘状态。不读也不会阻塞，只是看不到。"""
    data = ser.read(64)
    if data:
        buf.extend(data)
    while True:
        if 0xBB not in buf:
            buf.clear()
            return
        i = buf.index(0xBB)
        if len(buf) < i + 7:
            del buf[:i]
            return
        chunk = bytes(buf[i:i + 7])
        if chunk[6] != 0x55:
            del buf[:i + 1]
            continue
        state = chunk[1]
        vl = struct.unpack(">h", chunk[2:4])[0]
        vr = struct.unpack(">h", chunk[4:6])[0]
        del buf[:i + 7]
        names = {0: "IDLE", 1: "RUN", 2: "FAULT"}
        print(f"   底盘: {names.get(state, state):5s} 左={vl:4d} 右={vr:4d} mm/s")


def main():
    ser = open_serial()
    cap = open_camera()
    if cap is None:
        sys.exit("❌ 摄像头打开失败，检查 CAMERA_INDEX 和 v4l2-ctl --list-devices")

    period = 1.0 / TARGET_HZ
    next_t = time.perf_counter()
    next_stat = time.perf_counter()
    frames = 0
    t_start = time.perf_counter()   # 起步计时，用来给终点线判定设"至少跑几秒"
    end_hits = 0                    # 终点线连续命中帧数

    if WEB_ENABLE:
        web_start()                 # 旁路线程：不影响下面这个循环

    last_error = 0.0        # 低通后的偏差
    last_meas = None        # 上一次有效的"车道中心"像素位置（用于跳变护栏）
    corner_hold = 0         # 直角折点的保持帧数（>0 表示正在冲弯）
    corner_dir = 0          # +1 = 向右过弯，-1 = 向左过弯
    corner_seen = 0         # 本帧是否检测到折点（只为调试显示）
    lost_frames = 0
    telemetry_buf = bytearray()
    stop_sent = False

    print("🚀 视觉程序已启动（Ctrl+C 退出）")

    try:
        while True:
            ret, frame = cap.read()
            if not ret:
                time.sleep(0.01)              # [P2] 别忙等烧 CPU
                continue

            h, w = frame.shape[:2]
            roi = frame[ROI_Y_START:h, 0:w]
            roi_area = float(roi.shape[0] * roi.shape[1])

            gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
            blurred = cv2.GaussianBlur(gray, (5, 5), 0)
            _, binary = cv2.threshold(blurred, THRESHOLD_VALUE, 255,
                                      cv2.THRESH_BINARY_INV)

            contours = find_contours(binary)
            target_x = w * TARGET_X_RATIO

            meas = None          # 本帧测到的"线"位置
            heading_deg = 0.0    # 本帧的航向角（度），0 = 看起来是正的
            if FOLLOW_MODE == "edge":
                # ---- 单边循迹：只认 EDGE_SIDE 那一条边（默认外侧边）----
                # 绝不拿另一侧的边来顶替：两条边相距一整个车道，换边 = 中心位置瞬间跳 300 像素，
                # 车会以为"严重跑偏"而急打方向，现场表现就是过弯原地打转。
                roi_h = roi.shape[0]
                edge = pick_side(contours, roi_area, EDGE_SIDE, w / 2.0)
                if edge is not None:
                    if EDGE_SIDE == "left":
                        base_meas = edge[0] + EDGE_HALF_LANE_PX   # 看到左边界 -> 中心在它右边
                    else:
                        base_meas = edge[0] - EDGE_HALF_LANE_PX   # 看到右边界 -> 中心在它左边

                    # ---- 直角检测：看到 90 度折点到了跟前，就直接打方向冲过去 ----
                    corner_seen = 0
                    if CORNER_ENABLE:
                        corner = detect_corner(edge[2], roi_h, EDGE_SIDE)
                        if corner is not None:
                            corner_seen = 1
                            corner_dir = 1 if corner[0] > w * TARGET_X_RATIO else -1
                            corner_hold = CORNER_HOLD_FRAMES

                    if corner_hold > 0:
                        # 冲弯：不看线了，直接给一个固定偏差（相当于"打满舵"过直角）
                        meas = target_x + corner_dir * CORNER_KICK_PX
                        last_meas = None
                        corner_hold -= 1
                    else:
                        meas = base_meas
                        # 跳变护栏：和上一次有效测量差太多，就当这一帧没看见
                        if last_meas is not None and abs(meas - last_meas) > EDGE_JUMP_LIMIT_PX:
                            meas = None
                        else:
                            last_meas = meas
            elif FOLLOW_MODE == "dual":
                left, right = pick_pair(contours, roi_area, w / 2.0)
                if left and right:
                    meas = (left[0] + right[0]) / 2.0
                    heading_deg = heading_from_pair(left, right)
                elif left or right:
                    # 只看到一侧（过锐角弯很常见）。**不能**把这条边拉到画面正中：
                    # 那样等于"贴着线开"，紧接着就压线出去了。
                    # 正确做法是假设车道中心在这条边内侧 HALF_LANE 处，把它当虚拟中心。
                    if left:
                        meas = left[0] + SINGLE_SIDE_HALF_LANE_PX    # 看到左边界 -> 中心在它右边
                    else:
                        meas = right[0] - SINGLE_SIDE_HALF_LANE_PX   # 看到右边界 -> 中心在它左边
            else:
                blob = pick_blob(contours, roi_area)
                if blob is not None:
                    meas = blob[0]
                    heading_deg = heading_from_contour(blob[2])

            lost_limit = EDGE_LOST_FRAMES if FOLLOW_MODE == "edge" else LOST_FRAMES
            was_lost = (lost_frames >= lost_limit)
            if meas is None:
                lost_frames += 1
            else:
                lost_frames = 0
                if was_lost:
                    # [v2-P1-1] 刚重新捕获：滤波状态是丢线前的旧值，
                    # 不清掉的话前几帧会把车往旧位置拉，等于刚看到线就打错舵。
                    last_error = 0.0

            # [P0-2][P0-3] 丢线：短暂丢线保持上次值，长时间丢线发哨兵
            if lost_frames >= lost_limit:
                err = LOST_SENTINEL
            else:
                raw_err = 0.0 if meas is None else (target_x - meas)
                if abs(raw_err) < DEADBAND_PX:      # [P1-4] 死区
                    raw_err = 0.0
                last_error = EMA_ALPHA * raw_err + (1.0 - EMA_ALPHA) * last_error
                err = int(last_error)

            # 终点线：连续命中 END_LINE_CONFIRM 帧、且已经跑够 END_LINE_MIN_RUN_S 才认。
            # 认了之后只发一条 02，然后**停止发传感器帧**：02 在 STM32 那边是锁存的
            # （不加锁的话下一帧偏差数据又会把车放跑，这是"冲过终点线接着跑一圈"的根源）。
            if not stop_sent and (time.perf_counter() - t_start) >= END_LINE_MIN_RUN_S:
                if end_line_detected(binary, w):
                    end_hits += 1
                else:
                    end_hits = 0
                if end_hits >= END_LINE_CONFIRM:
                    if ser is not None:
                        send_cmd(ser, 0x02)
                    print("🏁 终点线确认，已发停车指令（之后不再发传感器帧）")
                    stop_sent = True

            if ser is not None and not stop_sent:
                if err == LOST_SENTINEL:
                    send_lost(ser)                  # 整帧哨兵：AA 7F FF 7F FF 55
                else:
                    send_sensor(ser, err, heading_deg)   # 6 字节：AA err(2) head(2) 55
            if ser is not None:
                drain_telemetry(ser, telemetry_buf)

            if WEB_ENABLE or DEBUG_SHOW:
                dbg = roi.copy()
                cv2.line(dbg, (int(target_x), 0), (int(target_x), dbg.shape[0]),
                         (0, 255, 0), 2)
                # 绿线 = 期望的"车道中心"位置；黄点 = 本帧实际算出来的中心
                if meas is not None:
                    cv2.circle(dbg, (int(meas), dbg.shape[0] // 2), 6, (0, 255, 255), -1)
                # 调试标注：这一帧到底看到几条边、是否正在冲弯。
                # L/R 表示"画面左右两半各有没有找到边界"，与 EDGE_SIDE 无关：
                #   L=1 R=1 = 两条边都在；只有一个 1 = 另一条被面积/长宽比筛掉，或两条粘成了一条
                dbg_l = pick_side(contours, roi_area, "left", w / 2.0)
                dbg_r = pick_side(contours, roi_area, "right", w / 2.0)
                for one, color in ((dbg_l, (255, 128, 0)), (dbg_r, (0, 128, 255))):
                    if one is not None:
                        cv2.circle(dbg, (int(one[0]), int(one[1])), 8, color, 2)
                cv2.putText(dbg, "err=%d hdg=%+.1f" % (err, heading_deg), (10, 30),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
                cv2.putText(dbg, "L=%d R=%d corner=%d hold=%d" %
                            (1 if dbg_l else 0, 1 if dbg_r else 0, corner_seen, corner_hold),
                            (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
                if stop_sent:
                    cv2.putText(dbg, "STOP SENT", (10, 92),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
                if WEB_ENABLE:
                    web_publish(dbg)
                if DEBUG_SHOW:
                    try:
                        cv2.imshow("vision", dbg)
                        if cv2.waitKey(1) & 0xFF == 27:   # ESC 退出
                            break
                    except cv2.error:
                        print("⚠️ imshow 不可用（无显示器），已跳过；改用网页推流看画面")
                        globals()["DEBUG_SHOW"] = False

            frames += 1
            now = time.perf_counter()
            if now - next_stat > 1.0:
                print(f"fps={frames / (now - next_stat):5.1f}  "
                      f"err={err:6d}  hdg={heading_deg:+6.1f}  lost={lost_frames}")
                frames = 0
                next_stat = now

            # [P1-3] 定步长：欠账就重新对齐，不累积
            next_t += period
            dt = next_t - time.perf_counter()
            if dt > 0:
                time.sleep(dt)
            else:
                next_t = time.perf_counter()

    except KeyboardInterrupt:
        print("\n退出，发一次停车指令")
        if ser is not None:
            send_cmd(ser, 0x02)
    finally:
        cap.release()
        if DEBUG_SHOW:
            cv2.destroyAllWindows()
        if ser is not None:
            ser.close()


if __name__ == "__main__":
    main()
