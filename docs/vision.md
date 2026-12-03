# 双边界视觉原型

## 适用范围

面向车载前下视相机，两侧深色边界、浅色路面。当前仅开发视觉，不连接电机，不改STM32。
输出是图像中车道的横向偏差与近远方向趋势，不是全局定位或真实车体航向。
相机须固定、无镜像且朝向前方；分辨率改变后像素增益需重新标定。

## 方法

1. 灰度化、5×5模糊、反向二值化；fixed或Otsu可配置，不假定某一种阈值适合所有光照。
2. 从画面下方向上搜索近处双黑边起点，使用相向内沿围成的白色走廊。初始候选靠近相机参考中心；没有近处起点时不跳到远处其它道路重新选线。
3. 由下向上按小步长连续跟踪。当前行同时受本帧前两条有效行预测、上一帧同一行位置与宽度约束；左右边界不必各占图像一半。默认480高图像每6行检测一次，可配置为每行检测。
4. 短缺口不补造观测点；连续缺口超过max_gap_steps停止向上跟踪。较宽暗区保留为隔断，不删除后跨接成白色路面。
5. 双边都有效时中线=(左内沿+右内沿)/2；单边时只使用同一行最近真实双边宽度推算，权重0.35，默认250ms过期。推算不能续期，也不能用邻行宽度替代本行宽度。
6. 得到从下到上的完整中线点列，再分别汇总近/远区域。各区至少min_band_samples条有效行，取加权中位数，降低异常行影响。

valid要求近区域有效；远区缺失或有单侧推算则为degraded。双侧全丢为lost。direction_error_px=远偏差−近偏差，仅在两个区域都有效时可用。
近区0.72～0.92、远区0.45～0.65、扫描范围0.35～0.94都是图像高度比例起点，不是实车标定值。
相机画面左右与车身一致（用户已确认无镜像），道路在图像右侧时偏差为正。

## 调用

```python
from vision import LaneTracker, draw_result
tracker = LaneTracker(config)  # 根配置字典、vision字典或VisionConfig
result = tracker.analyze(frame, now=timestamp_s)
overlay = draw_result(frame, result, tracker.config)
```

视频流复用同一tracker；now是单调秒数，离线录像用帧号/帧率。重新摆车、换视频或移动相机后调用reset。分辨率变化、时间倒退会自动清历史。
单帧analyze(frame, config)便捷入口不保留历史，不能测试连续丢线降级。
相机冻结/旧帧须由采集与主流程检测；视觉模块收到同一张图无法独立证明相机仍在更新。

| 输出 | 解释 |
|---|---|
| valid / near_valid | 近区域是否有足够有效扫描 |
| far_valid | 远区域是否有效；为false时忽略far_error_px，不能把它当成直行 |
| near_error_px / far_error_px | 中心减相机光轴x，右侧为正，像素单位 |
| mode | both双侧 / degraded单侧推算或远区缺失 / lost近区无效 |
| confidence | 实测行按1、推算行按0.35除以总扫描行数；近区无效时为0，不是概率 |
| corner | 转弯/大偏差候选，不能据此认定锐角角度 |
| finish_candidate | 简单横向黑色占比候选，未完成虚线专门检测/一圈确认 |
| samples | 下→上的完整点列：左右内沿、中心、左右各自是否实测；缺口不造点 |
| direction_error_px | 远偏差减近偏差；两个区域有效时才使用，不是航向角 |
| both_count / inferred_count | 真实双边行数 / 单侧推算行数 |

控制模块尚未接入。接入时必须先看valid和mode，degraded应限速；far_valid=false不可把远偏差0当可信值。

## 浏览器人工验收

在X3上运行`python3 tools/vision_acceptance.py --camera 8 --port 5002`，浏览器打开`http://<X3-IP>:5002/`，可同时看原图、识别标记和二值图。完整流程及通过标准见[视觉人工验收](vision_acceptance.md)。

## 独立检查

在car_ws目录安装requirements.txt后：

```sh
python3 tools/replay.py --input data/videos/test.mp4 --output data/videos/overlay.avi --jsonl data/logs/vision.jsonl
python3 tools/replay.py --input frame.jpg --output data/videos/frame-overlay.png
python3 tools/replay.py --camera 8 --max-frames 600 --output data/videos/overlay.avi --raw-output data/videos/raw.avi --jsonl data/logs/vision.jsonl
python3 -m unittest discover -s tests -v
```

默认无桌面窗口；有桌面OpenCV时可加--display。红点为左实测边、蓝点为右实测边、绿色为双边中线、橙色为推算；灰色竖线是相机参考中心。中线缺口保留，不跨越长缺口画线。输出先看内沿是否正确，再看中心是否稳定，最后才调控制。
录像回放按帧率计算时间，不因电脑处理速度快而延长记忆期限。摄像头模式按单调时钟；分辨率/帧率按config.camera请求，设备可能不接受。raw-output保存未叠加画面（MJPEG重编码，并非传感器RAW），文件帧率为设备报告值，分析实际节拍应使用JSONL时间戳。

## 本轮验证和限制

合成图验证：直道、左右偏移、曲线、方向趋势、场外黑带、短暂单边缺失、记忆过期、双侧丢失、短缺口跨越、长缺口不重新选远处道路、宽暗区拒绝、位置突跳和历史重置。
这不代表真实赛道通过；未接真实摄像头，未进行Webots闭环或实车试跑。
初次出现多个相似白色走廊时仍可能选错；小车严重偏出、弯道边界横向延伸、反光或阴影也可能失败，需要真实录像确认并调整。
终点暂时只给简单候选，细虚线可能漏检，急弯也可能触发；不能接为直接停车条件。
当前不实现相机标定/透视矫正；强畸变或需要毫米/角度输出时再增加。

## 需要实车配合

先保持电机停止，用固定机位录制直道居中、偏左/偏右、左右转弯（含锐角）、终点附近画面。建议每种场景5～10秒，缓慢推车即可。
优先提供未标注的raw.avi，同时附带overlay.avi和vision.jsonl，便于定位阈值、区域、搜索窗口和单边推算问题。保持拍摄时摄像头安装角度不变。
没有真实录像前只能确认软件逻辑，不能确认实际循迹精度或锐角通过能力。此工具无串口逻辑；车上独立运行的旧控车程序需要先停止，避免摄像头争用或其它程序驱动车辆。

## 参考与实现边界

参考下列公开项目的算法组织方式，独立实现当前Python接口，没有复制其源码、旧标定参数或硬件控制：

- [Sata](https://github.com/Xiao-171-11/Sata)：边界起点、逐行中线、单边降低权重。
- [visial-line](https://github.com/drinkwat/visial-line)：左右边界局部窗口与中心偏差。
- [Loongson_SmartCar_2026](https://github.com/Loren-zzi/Loongson_SmartCar_2026)：左右边界点列及有效性划分。

本版采用扫描带连续跟踪，不是八邻域轮廓爬线；不引入上述项目的ROS、逆透视或全局曲线拟合。


用户提供的Webots仓库只供场地结构参考：https://github.com/lqx6688/yeyebei-webots 。本轮检查提交e49e69502ca6efcaafa751470fdb1f869d7a3d22；其中360mm车道及50mm黑边不作为实车标定值。未复制仿真资产、安装Webots或添加小车模型。
OpenCV二值化：https://docs.opencv.org/4.x/d7/d4d/tutorial_py_thresholding.html 。
