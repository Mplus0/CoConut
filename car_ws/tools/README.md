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


### 二轮局部路径回放与耗时

`replay.py` 保留原入口，增加独立统计和并排输出：

```bash
python3 tools/replay.py --input data/videos/raw.avi \
  --output data/videos/after.avi --jsonl data/logs/after.jsonl \
  --summary data/logs/after-summary.json \
  --before-video data/videos/before.avi --comparison data/videos/comparison.avi
```

省略 `--max-frames` 会处理到视频结束，`--start-frame` 可定位短片段。
前后视频必须同源、同尺寸、同帧率且帧对齐；对比视频只参与绘制，不影响算法。
JSONL 的 `timing_ms` 分开记录解码、`LaneTracker.analyze`、叠加绘制和单路输出编码。
并排视频的解码/合成/编码不计入这四项，JSON序列化也不计入算法耗时。
`summary` 按实际是否调用局部规划区分快速/复杂帧，给出平均、P95、最大耗时（含首帧）及设备信息。
`fast_ms` 包括预处理、稀疏拟合和弯道证据，`corner_ms` 仅为局部规划；鸟瞰预览按需在算法外绘制。

`reference_path_valid` 只表示当前连续、观测到且二值图碰撞检查通过的参考段；
`valid` 还要求该段覆盖近区。`reference_scope=local_prefix` 不代表出口已确认。
`turn_memory` 与当前路径是否有效分开，`observed_turn` 仅为本帧边界证据。
不输出路径时 `reason` / `planner_reason` 记录原因，绝不复用旧轨迹伪造当前可通行路径。


### 阶段收尾：终点信号与控制参考契约

继续使用320×240、12条扫描行与缓存投影。规则对齐的内部短条连续确认后，
仅将已分类的标线短段作为可跨越标记，保护纵向持续侧边。终点确认不禁止独立的真实弯道规划。
`finish_candidate` 为本帧观测，`finish_confirmed` 为连续确认（短暂缺测最多保持2帧），
`finish_event` 为确认上升沿的一次性事件；`finish_tracking` 表示当前稳定双边参考支持正常循迹。
这些信号均不直接控制停车，也不把历史转向记忆当作当前转向命令。

| 字段 | 含义 |
| --- | --- |
| `reference_path_valid` | 存在当前可观测且经语义边界碰撞检查通过的连续参考段 |
| `near_valid` / `far_valid` | 该段覆盖对应图像区域，至少2点且区内连续弧长不少于8mm |
| `valid` | 兼容旧接口：`reference_path_valid and near_valid`，不表示控制参考充分 |
| `control_reference_valid` | 同时有近远区域参考、有效前视不少于配置120mm、可靠性至少0.5 |
| `effective_lookahead_mm` | 从路径首次进入近区的锚点到连续已知路径终点的弧长；没有近区则为0 |
| `reference_reliability` | 结合观测置信度及可观测长度的启发式质量0～1，不是标定概率 |
| `reference_status` | `invalid` / `local_only` / `near_only` / `short_lookahead` / `low_reliability` / `control_ready` |
| `ground_curvature_per_mm` | 输出路径近100mm内的有符号曲率估计，右正；无路径为null |
| `reference_source` / `handoff_adjusted` | 路径来自快速拟合或局部候选；是否在本次来源交接微调近段 |

近段方向、曲率软约束只影响当前已验证候选的评分。交接微调只使用上一帧，
100mm以外保持当前路径，并重新检查可观测范围和边界；校验失败则采用当前未微调轨迹。
毫米尺度仍受相机标定影响。实车控制需结合前视、可靠性及控制参考标志，不能只判断路径存在。
