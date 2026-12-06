# RDK X3 视觉与STM32控制接入

普通Python工程，不使用ROS。正式链路为：最新摄像头帧 → 八邻域算法 → 控制参考适配层 → 差速轮速 → 底盘9字节协议 → STM32前馈/PI。默认不打开设备、不起步；本轮只做本地实现与模拟验证，未部署或实车调参。八邻域原算法与实时对比程序保留；主程序默认使用 eight_neighbor 后端。

## 运行入口

从仓库根目录执行：

```bash
# 不打开任何设备：配置/模块/协议检查
python3 car_ws/main.py --check

# 只采集与计算参考轮速；不打开串口、不发送数据
python3 car_ws/main.py --dry-run --camera 8 --duration 10

# 接线核对后：连接底盘，先发送STOP并确认，保持待机
python3 car_ws/main.py --drive --port /dev/ttyUSB0

# 显式请求起步：先STOP确认，等有效视觉和反馈，再START确认，才发送轮速
python3 car_ws/main.py --drive --start --port /dev/ttyUSB0 --duration 3
```

最后一条会使车辆运动，本阶段未执行。Ctrl+C、SIGTERM、运行期限结束及异常退出均优先尝试STOP，再关闭视觉和采集；无法通信时由STM32本地300ms超时兜底。直接断电或强制SIGKILL无法执行Python清理。

`--drive`不带`--start`只停车待机；不会自动恢复行驶。起步等待最多5秒，失败、丢线或故障后不会自动重发START，需要退出后新的显式起步命令。CLI当前未接语音设备，语音模块文件保持原状；任务类支持独立START/STOP/TAKEOVER事件，不能将网页浏览行为当作运动命令。

终端每0.5秒输出JSON：路径状态、有效前视、图像年龄、算法耗时、模拟/实际目标、底盘反馈及状态原因。日志在独立线程打印，终端阻塞不拖住控制循环。此入口不编码图像、不运行双算法对比，也不依赖浏览器。

部署需要整个`car_ws/`及`stm32/tools/protocol_codec.py`，编码器复用这一唯一实现，不复制两套协议。板端按`requirements.txt`准备依赖；仅运行`--check`或`--dry-run`不需要打开串口。已有相机网页会占用同一设备，运行正式采集前应停止相机对比服务。

## 模块与调度

| 模块 | 职责 |
|---|---|
| `camera.py` | V4L2采集线程；请求640×480/MJPG/25fps和单帧缓冲，仅保留最新图 |
| `vision.py`、`ground_path.py`、`corner_path.py` | 保留现有320×240正式视觉及缓存投影/候选轨迹，本轮未改算法 |
| `runtime.py` | 最新帧视觉线程；独立控制会话，先停车确认再起步 |
| `controller.py` | 近区横移+远近方向偏差转左右轮速；前进限幅，比例缩放 |
| `serial_link.py` | 非阻塞、独占串口；有界读取、反馈新鲜度、帧编码与退出停车 |
| `mission.py` | 起步确认、丢线/故障锁存、终点和STM32本地减速事件 |
| `main.py` | 设备所有权、5ms轮询、40ms发送调度、终端旁路输出和退出清理 |

OpenCV工作线程限制为1，避免低功耗CPU过度争用；图像只在最新槽传递，不积压每帧队列。控制循环不等待视觉计算、不调用绘制/编码，不在应用层做逐像素搜索。本轮控制/协议逻辑很轻，保持Python；C++只用于独立八邻域边界搜索，未因语言选择改变正式视觉架构。

40ms是目标发送周期，不代表视觉25fps。允许短时间复用同一有效帧，但从该帧采集完成时刻计龄，绝不因串口重发而刷新视觉年龄。`captured_at`为OpenCV read返回时刻，不是传感器曝光时刻；驱动缓冲和真实相机延迟须在X3核验。

## 控制与保护条件

- 上层只发送物理左右轮mm/s，不发送像素偏差或PWM，不重复交换STM32已适配的左右侧。
- `reference_path_valid`只说明路径存在；还要求`near_valid`、至少60mm有效前视及可靠性≥0.25。只看见远段或历史方向时不产生运动目标。
- 完整`control_reference_valid`按巡航/弯道速度行驶；只有短近段时降为不可靠速度。`far_valid=false`不使用远偏差。
- 统一按320px宽计算：`turn=kp_near*near + kp_far*(far-near)`，`left=base+turn`、`right=base-turn`。远项仅在有效时使用。转向量受基础速度比例约束，超轮速上限时同比缩放，不产生负轮速。
- 新鲜画面无可靠近段时先发送零目标；连续160ms后STOP锁存。画面/视觉年龄超过200ms、反馈超过300ms、运行中底盘故障、控制调度间隔超过100ms时STOP锁存。
- START必须收到新的RUN/START反馈后才开始轮速，确认期限200ms；STOP等待新反馈并有限重发，未确认不进入起步。坏帧、噪声或仅串口有字节不能刷新反馈状态。
- 终点必须先观察3个不同的无终点帧，离开起点标记后才启用；运行至少3秒再接受确认终点。默认`finish_crossing_distance_mm=null`，确认后即停车，不自行猜冲线距离。填写正值后按新轮速反馈积分追加距离；这是编码器近似，仍需实测。
- TAKEOVER交给STM32的2600ms本地减速，不再持续发送轮速；反馈失联或故障仍请求立即STOP。CLI暂未接语音/远程事件入口。

`config.yaml`中150/80/40mm/s、0.45/0.20增益和期限均是联调起点，未经实车验证。相机200mm/40°、350mm净宽与70°视场估计不等于已标定；单边偏移、相机到轮轴位置、车身包络、最小转弯半径、左右轮方向和低速闭环需要实测。当前固件禁止负轮速，不能原地反转过弯。

协议与接线分别见[protocol.md](../docs/protocol.md)、[wiring.md](../docs/wiring.md)。本轮不修改STM32、语音或八邻域算法。

## 本地验证

```bash
python3 -m unittest discover -s car_ws/tests -p 'test_control_link.py' -v
python3 -m unittest discover -s car_ws/tests -p 'test_vision_round*.py' -v
python3 stm32/tests/run_host_tests.py
```

模拟串口验证实际协议字节、分片/噪声、STOP→START→RUN→轮速、图像过期/丢线、故障锁存、调度停顿、起步失败取消、终点离开起点/去重和反馈里程。另用实拍原视频短片段验证正式视觉结果可转换为前进轮速；无硬件测试不能替代实车验收。

## 视觉独立工具

原有回放与验收入口保留：

```bash
python3 car_ws/tools/replay.py --input car_ws/data/videos/raw.avi
python3 car_ws/tools/vision_acceptance.py --camera 8 --port 5002
```

这些入口不发送轮速。八邻域实验见`vision_8neighbor/README.md`。


## 八邻域主程序接入（2026-12-06）

默认 `visual_backend.name: eight_neighbor`；`vision_adapter.py` 加载同级
`vision_8neighbor/config.yaml`，保留八邻域源码、阈值、相机投影和预瞄规则。
该配置独立于 `car_ws/config.yaml` 中旧算法的 ground/vision 参数，修改旧投影参数不会改变八邻域投影。
`legacy` 可显式选择保留的原算法。部署需额外包含整个 `vision_8neighbor/`，在 X3 本地构建原生库。

适配层把毫米预瞄点投回处理图，再换算到输入图像像素，供控制器统一按320px归一化；
不把毫米直接当像素。有效前视从路径首次进入近区起算，保留八邻域已包含长度折扣的 confidence，
完整参考要求远预瞄存在、有效前视至少120mm和可靠性至少0.5；不足时沿用低速/零速策略。
无近预瞄、非有限几何或近端间隔超过 `visual_backend.max_start_gap_mm: 120` 时不允许运动。
该间隔是八邻域路径到图像底部白区锚点的距离，不是到轮轴的距离；120mm为待验收的保守起点。
日志额外输出 `visual_backend`、`reference_reason`、`start_gap_mm`。

`python3 -m unittest discover -s car_ws/tests -p 'test_*control*.py' -v`
覆盖适配后的坐标/转向、无效参考、终点透传，以及真实协议字节的模拟启停和过期停车。
软件测试不代表车辆轨迹与机械停车验收通过。验收清单见 `../docs/eight_control_acceptance.md`。
