# RDK X3 上位机

这是普通Python工程，不使用ROS。X3负责视觉、语音、比赛状态机、目标轮速和调试。

## 模块

| 文件 | 内容 | 状态 |
|---|---|---|
| `main.py` | 组装与主循环 | 占位，仅--check可执行，无硬件操作 |
| `config.yaml` | 设备、视觉、控制参数 | 视觉配置加载/校验已实现；其余配置仍待接入 |
| `camera.py` | 后台最新原始画面与时间戳 | 接口占位 |
| `vision.py` | 近/远车道、方向趋势、终点候选 | 连续双边内沿跟踪、中线点列已实现，实车待标定 |
| `controller.py` | 偏差转左右轮速 | 数据接口与实现占位 |
| `mission.py` | 起步、行驶、接管、冲线、停车 | 状态枚举与实现占位 |
| `serial_link.py` | 底盘新轮速协议 | 接口占位 |
| `voice.py` | 语音模块通信与事件 | 原AA55命令协议编解码可用；串口/播报映射待接 |
| `debug_web.py` | 最新快照旁路展示 | 接口占位 |
| `speech/` | 后续ASR、LLM意图、TTS扩展位置 | 仅职责说明，本次不实现 |
| `tools/vision_acceptance.py` | 浏览器视觉人工验收 | 已实现三路画面、状态、统计、截图 |
| `tools/camera_preview.py` | 独立MJPEG预览 | 原camera_stream工具重命名，逻辑保留 |
| `tools/replay.py` | 图片/视频回放、相机独立视觉检查 | 已实现叠加图/AVI/JSONL输出，不连接底盘 |
| `tools/serial_test.py` | 新底盘协议测试 | 占位 |

未实现接口显式抛出NotImplementedError，不默认生成正常识别或已执行状态。
LaneTracker已实现由下向上连续跟踪两侧内沿、输出中线点列和近远偏差，包含单侧推算有效期、空间/时间约束与长缺口停止。旧轮廓函数保留供比较，不用于主检测流程。锐角通过、真实位姿、终点确认和整车控制尚未实现。

## 命令

```sh
python3 main.py --check
python3 -m pip install -r requirements.txt
python3 tools/camera_preview.py --camera 8 --port 5001
```

预览地址：`http://<X3-IP>:5001/`。预览不发串口；正式采集接入后不要让预览与主程序争用摄像头。
默认运行`python3 main.py`会明确退出，当前没有可用控车命令。
依赖沿用原X3的直接依赖，新增PyYAML用于视觉配置加载；本机不代表已复现板端环境。

## 接入约定

- 摄像头后台线程、主控制循环、调试网页分开；浏览器断开不影响控制。
- 只有main创建硬件对象；导入任何模块都不打开摄像头或串口。
- mission是唯一任务决策入口，voice只产生语音事件和执行播报。
- 语音串口与底盘串口分别配置；原语音04=变速跑、05=龟速，不能直接当作恢复巡航。
- 未来LLM输出受限意图交给mission，模型等待不阻塞控车，不直接输出PWM。
- 原car_vision_web.py及整机视觉参考脚本已拆分，旧控车入口不保留。

## 双边界视觉独立开发

使用方式、结果字段和限制见[视觉开发说明](../docs/vision.md)。

```sh
python3 tools/replay.py --input data/videos/test.mp4 --output data/videos/overlay.avi --jsonl data/logs/vision.jsonl
python3 tools/replay.py --camera 8 --max-frames 600 --output data/videos/overlay.avi --raw-output data/videos/raw.avi --jsonl data/logs/vision.jsonl
python3 -m unittest discover -s tests -v
```

不加--display也能处理并保存画面；带桌面OpenCV时可加--display，按q退出。

浏览器人工验收：`python3 tools/vision_acceptance.py --camera 8 --port 5002`，打开`http://<X3-IP>:5002/`。[场景与通过标准](../docs/vision_acceptance.md)。
