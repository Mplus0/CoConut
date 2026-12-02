import cv2
import serial
import time
import numpy as np
from flask import Flask, Response

app = Flask(__name__)

# ================= 配置区 =================
THRESHOLD_VALUE = 60    
ROI_Y_START = 240       
MIN_AREA = 100          
SERIAL_PORT = '/dev/ttyUSB0'
BAUD_RATE = 115200

# 【防转圈限幅】
MAX_TURN = 200     # 限制发给A的最大转向力（如果还转圈，改成 100）
# ==========================================

try:
    ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=0.1)
except:
    ser = None

cap = cv2.VideoCapture(8, cv2.CAP_V4L2)
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

last_turn = 0
right_angle_counter = 0 

def generate_frames():
    global last_turn, right_angle_counter
    
    while True:
        ret, frame = cap.read()
        if not ret: continue

        height, width = frame.shape[:2]
        CENTER_X = width // 2
        roi = frame[ROI_Y_START:height, 0:width]

        gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
        blurred = cv2.GaussianBlur(gray, (5, 5), 0)
        _, thresh = cv2.threshold(blurred, THRESHOLD_VALUE, 255, cv2.THRESH_BINARY_INV)
        contours, _ = cv2.findContours(thresh, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        is_right_angle = False
        current_turn = 0

        if contours:
            largest_contour = max(contours, key=cv2.contourArea)
            M = cv2.moments(largest_contour)
            
            if M["m00"] > MIN_AREA:
                x, y, w, h = cv2.boundingRect(largest_contour)
                area = w * h
                ratio = float(w) / h if h > 0 else 0

                # 🚨 严判直角弯：必须面积大、极其扁平、且连续3帧
                if area > 4000 and ratio > 3.0:
                    right_angle_counter += 1
                else:
                    right_angle_counter = 0

                if right_angle_counter >= 3:
                    is_right_angle = True
                else:
                    # 🚀 正常单边线：算线的重心 X 坐标
                    cx = int(M["m10"] / M["m00"])
                    
                    # 如果左边线在画面左边，cx 小，偏差为正；在画面右边，cx 大，偏差为负
                    # 假设你追踪的是左边线，理想情况线应该在图左侧偏边缘。
                    # 我们设定一个期望位置（比如画面左侧 1/4 处）
                    TARGET_X = width // 4
                    
                    current_turn = TARGET_X - cx
                    
                    # 限幅，防止瞬间打满
                    current_turn = max(min(current_turn, MAX_TURN), -MAX_TURN)
                    
                    # 平滑滤波
                    last_turn = int(current_turn * 0.7 + last_turn * 0.3)

                # 画图展示
                if is_right_angle:
                    cv2.rectangle(roi, (x, y), (x+w, y+h), (0, 0, 255), 2)
                    cv2.putText(roi, "RIGHT ANGLE!", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
                else:
                    cv2.rectangle(roi, (x, y), (x+w, y+h), (0, 255, 0), 2)
                    cv2.putText(roi, f"Turn: {last_turn}", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
                    # 画出期望的目标垂直线
                    cv2.line(roi, (TARGET_X, 0), (TARGET_X, height-ROI_Y_START), (255, 0, 0), 2)

        # 没看到线，保持上次
        if not contours or M["m00"] <= MIN_AREA:
            current_turn = last_turn
            right_angle_counter = 0

        # ================= 打包发送 =================
        if ser is not None:
            if is_right_angle:
                send_val = 888
            else:
                # 如果方向反了，就在这里加负号
                send_val = last_turn 

            val_int = int(send_val)
            if val_int < 0: val_int += 65536
            
            tx_data = bytes([
                0xAA, 
                (val_int >> 8) & 0xFF, val_int & 0xFF, 
                0, 0, 
                0x55
            ])
            ser.write(tx_data)

        ret, buffer = cv2.imencode('.jpg', roi)
        yield (b'--frame\r\n' b'Content-Type: image/jpeg\r\n\r\n' + buffer.tobytes() + b'\r\n')

@app.route('/')
def video_feed():
    return Response(generate_frames(), mimetype='multipart/x-mixed-replace; boundary=frame')

if __name__ == '__main__':
    app.run(host='0.0.0.0', port=5000)

