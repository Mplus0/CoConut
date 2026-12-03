# X3 调试工具

- `vision_acceptance.py`：浏览器人工验收，原图/标注/二值图、实时状态和同帧截图；默认5002端口。详见[验收步骤与标准](../../docs/vision_acceptance.md)。
- `camera_preview.py`：原camera_stream.py重命名，独立采集摄像头并提供MJPEG预览；不做视觉识别、不发送串口。
- `replay.py`：已实现图片/录像/摄像头独立视觉检查，可同时保存原始/叠加图像、AVI和逐帧JSONL；不连接底盘。
- `serial_test.py`：待实现，验证新轮速协议、状态和停止；先在台架验收。

```sh
python3 tools/camera_preview.py --camera 8 --port 5001 --width 640 --height 480 --fps 20
```

浏览器访问`http://<X3-IP>:5001/`，Ctrl+C退出。源可为编号或/dev/video路径。
多个浏览器共享单个采集线程；摄像头失败会报告错误并退出或停止流。
预览与未来主程序不能同时占用同一摄像头，端口不同不能消除争用。

视觉参数与示例见[视觉开发说明](../../docs/vision.md)。摄像头预览和视觉检查一次只运行一个，避免争用设备。
