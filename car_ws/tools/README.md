# 开发工具

本目录保存开发和调试工具。

## 摄像头原始画面预览

camera_stream.py 将完整摄像头画面以 MJPEG 视频流转发到浏览器。
不裁剪、不二值化、不绘制标记、不发送串口或电机指令。“原始画面”指未做巡线处理的画面，传输时仍会 JPEG 压缩，不是传感器 RAW 数据。

依赖使用项目根目录 requirements.txt 中已有的 OpenCV 和 Flask，无需增加依赖。不提供 Bash 启动脚本。

在项目根目录执行：

```sh
python3 tools/camera_stream.py
```

浏览器打开 http://10.119.47.141:5001/ ，独立视频流地址为 /video。
默认摄像头编号 8、请求分辨率 640×480、20 帧/秒、JPEG 质量 85。
实际分辨率取决于摄像头支持，启动时会打印采集到的尺寸。

可指定参数：

```sh
python3 tools/camera_stream.py --camera 8 --port 5001 --width 640 --height 480 --fps 20 --quality 85
python3 tools/camera_stream.py --camera /dev/video8
python3 tools/camera_stream.py --help
```

--host 默认 0.0.0.0，允许局域网访问。Ctrl+C 退出。
多个浏览器共享同一个采集线程，不会各自打开摄像头。

使用前先在原巡线程序所在终端退出该程序，确认车辆停止后再运行本工具，避免同时占用同一摄像头。当前巡线程序使用 5000 端口，本工具使用 5001；端口不同并不能消除摄像头争用。

摄像头打不开或初始化无法读取图像时会报错退出；连续读帧失败会停止视频流，需要检查设备后重启工具。
