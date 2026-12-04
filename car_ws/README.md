# RDK X3 上位机

这是普通Python工程，不使用ROS。X3负责视觉、语音、比赛状态机、目标轮速和调试。

## 模块

| 文件 | 内容 | 状态 |
|---|---|---|
| `main.py` | 组装与主循环 | 占位，仅--check可执行，无硬件操作 |
| `config.yaml` | 设备、视觉、控制参数 | 视觉配置加载/校验已实现；其余配置仍待接入 |
| `camera.py` | 后台最新原始画面与时间戳 | 接口占位 |
| `vision.py` | 近/远车道、方向趋势、终点候选 | 连续双边内沿跟踪、中线点列已实现，实车待标定 |
| `ground_path.py` | 地面投影与统一候选路径 | 默认启用；单边/双边/转弯共用地面可达区和圆弧候选，内参待标定 |
| `corner_path.py` | 横向弯角与图像内候选路径 | 沿已跟踪内沿追踪连接横线，识别左右出口并检查参考线是否碰黑区；未接控车 |
| `controller.py` | 偏差转左右轮速 | 数据接口与实现占位 |
| `mission.py` | 起步、行驶、接管、冲线、停车 | 状态枚举与实现占位 |
| `serial_link.py` | 底盘新轮速协议 | 接口占位 |
| `voice.py` | 语音模块通信与事件 | 原AA55命令协议编解码可用；串口/播报映射待接 |
| `debug_web.py` | 最新快照旁路展示 | 接口占位 |
| `speech/` | 后续ASR、LLM意图、TTS扩展位置 | 仅职责说明，本次不实现 |
| `tools/vision_acceptance.py` | 浏览器视觉人工验收 | 原图/标注/二值/鸟瞰四路画面、状态、统计、截图 |
| `tools/camera_preview.py` | 独立MJPEG预览 | 原camera_stream工具重命名，逻辑保留 |
| `tools/replay.py` | 图片/视频回放、相机独立视觉检查 | 已实现叠加图/AVI/JSONL输出，不连接底盘 |
| `tools/serial_test.py` | 新底盘协议测试 | 占位 |

未实现接口显式抛出NotImplementedError，不默认生成正常识别或已执行状态。

当前默认`ground.enabled=true`：相机光心离地200mm，相对水平面向下60度（相对竖直向下偏30度）。无内参时按70度水平视场角、中心主点、方形像素估计，界面明确标注未标定。二值黑区投影到地面后，在相机实际可见且与起点连通的白色区域中比较直行、左右圆弧及转后直行候选；不依赖旧近区种子或持续向上的轮廓。青线由地面候选反投影回原图，鸟瞰灰区为不可见。

高度/角度已按用户输入设置，视场角、内参、最小半径和车身尺寸尚未标定。25mm只约束候选中心线与黑区的距离，不是整车安全间距；60mm最小半径以旧轮距115mm的一半为初值。路径原点为相机垂足，不是后轴中心；尚未做镜头畸变矫正、相机到车轴偏移或整车包络校验，不能直接控车。毫米坐标在估计内参下也是估计值。

`reference_path_valid`表示候选通过当前图像与栅格检查，`ground_path_mm`给出右/前毫米点列。旧控制字段`valid=false`，避免未接入控制器误用。没有足够可见空间或出口歧义时返回ground_unknown，不沿用旧轨迹。配置和标定说明见`../docs/vision.md`。

以下为`ground.enabled=false`时的旧图像诊断分支；默认地面模式不会并行运行这些旧规划规则：
LaneTracker已实现由下向上连续跟踪两侧内沿、输出中线点列和近远偏差，包含单侧推算有效期、空间/时间约束与长缺口停止。独立单边跟踪可在冷启动或宽度过期后显示实际边界；有同一扫描行实测双边宽度时，默认不按时间限制单边中线推算；重新观测双边会更新宽度，重置/分辨率变化/时间倒退会清除宽度。无宽度时显示SINGLE_SIDE且valid=false，不把单边走向当作可靠中线。旧轮廓函数保留供比较，不用于主检测流程。锐角通过、真实位姿、终点确认和整车控制尚未实现。

针对实拍右转L形边界，新增紫色弯角内沿及青色转弯参考路径。横向线仍不直接冒充左右边界配对，但其原始mask会交给独立弯角模块。检测到弯角时取消旧直行推算结果；corner_reference表示图像参考线可显示，corner_unknown表示路径被挡/出口不确定，二者valid均为false，不能由旧控制器继续按中线直行。当前只处理连接当前边界且延伸至图像侧边的明确出口，像素留白不等于整车碰撞包络。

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
