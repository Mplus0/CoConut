# 地面投影与车道视觉

## 当前默认：统一地面候选路径

`config.yaml`中ground.enabled=true。相机光心离地200mm、相对水平面向下60度，由用户给出的“偏离竖直向下30度”换算。相机无滚转/偏航、地面平坦；这些是当前模型假设。

无内参时水平视场角暂估70度，fx=图宽/(2*tan(FOV/2))，fy=fx，主点取中心。`fx/fy/cx/cy`可在ground配置中填写，以reference_width/reference_height对应的分辨率为基准，图像尺寸变化自动缩放。内参未齐全时ground_geometry_approximate=true，界面显示估计状态。尚未实施镜头畸变矫正。

地面坐标X向右、Y向前、单位mm，原点为相机垂足。高度h、俯角a时，地面点的相机深度Z=h*sin(a)+Y*cos(a)，u=fx*X/Z+cx，v=fy*(h*cos(a)-Y*sin(a))/Z+cy。逐栅格反向采样构成平面透视投影；无相机视野的区域保持未知，不当作白路面。

所有可见黑线，包括横向边界和图像中部边界，直接参与投影，不再要求先找到近区纵向种子。起点取光轴方向最近的可见地面，候选只在与该起点连通的可见白区内前进。单边/双边/弯道统一比较直行、左右定曲率圆弧、90度后沿切线继续的候选；按前进距离、边界间距和转向量评分。前方被挡时，要求候选能转向清晰的可见范围边缘，不能把停在另一黑边前的弧线当作出口。左右出口分数接近则拒绝定向。

路径在地面栅格检查后再次反投影，在原始二值图上稠密连线检查穿黑；只保留可观测前缀。lanewidth默认500mm仅作为间距评分上限，单边时不声称已恢复不可见另一边或精确道路中心。默认boundary_clearance_mm=25是参考中心线留白，min_turn_radius_mm=60是旧轮距115mm一半附近的初值，均需标定。它们不是车身包络、实际可行最小转弯半径或完整比赛轨迹的验证。

`mode=ground_reference`与`reference_path_valid=true`表示当前视觉候选可显示，青线为其反投影，ground_path_mm为毫米点列、ground_curvature_per_mm为选中弧段曲率。旧valid/near_valid/far_valid为false、samples为空；控制器尚未接入，不得把候选当启动许可。ground_unknown时没有可用路径。无黑边、起点被挡、空间不足、方向歧义均不沿用历史直行轨迹。

新增鸟瞰画面：前方朝上，黑色观测黑区、白色观测空白区、灰色未知区域，青色路径。显示裁剪到可见区域附近；底层grid_mm默认4mm，half_width_mm=500、forward_mm=800只是最大栅格范围，不代表相机真能看见800mm。强俯视下有效前视距离较短，以灰白分界为准。

## 标定与接入前的必要补全

固定机位后用棋盘格获取内参及畸变，填写fx/fy/cx/cy；在地面摆已知距离点核对投影比例、60度俯角和200mm光心高度。再量相机到车轴位置、实际车宽、轮距及最小转弯半径，把车辆包络、速度和停车距离加入控制约束。当前没有这些参数，不能将估计的毫米点列直接发给电机。

以下记录`ground.enabled=false`时的旧图像分支，保留用于诊断对比；默认模式不使用旧像素宽度或拐角曲线来规划。

## 适用范围

面向车载前下视相机，两侧深色边界、浅色路面。当前仅开发视觉，不连接电机，不改STM32。
输出是图像中车道的横向偏差与近远方向趋势，不是全局定位或真实车体航向。
相机须固定、无镜像且朝向前方；分辨率改变后像素增益需重新标定。

## 方法

1. 灰度化、5×5模糊、反向二值化；fixed或Otsu可配置，不假定某一种阈值适合所有光照。
2. 从画面下方向上搜索近处双黑边起点，使用相向内沿围成的白色走廊。初始候选靠近相机参考中心；没有近处起点时不跳到远处其它道路重新选线。
3. 由下向上按小步长连续跟踪。当前行同时受本帧前两条有效行预测、上一帧同一行位置与宽度约束；左右边界不必各占图像一半。默认480高图像每6行检测一次，可配置为每行检测。
4. 短缺口不补造观测点；连续缺口超过max_gap_steps停止向上跟踪。较宽暗区保留为隔断，不删除后跨接成白色路面。
5. 双边都有效时中线=(左内沿+右内沿)/2。旧位置约束默认250ms；独立单边跟踪从近处唯一窄黑带沿内沿向上搜索，不依赖已经看到双边。只有中央孤立黑带、多个候选或宽暗区时拒绝冷启动单边判断。
6. 单边推算使用同一扫描行最近真实双边宽度，single_side_memory_ms默认null，不按时间过期；设为正数时仍可启用毫秒期限。推算权重0.35，不能续期、不能跨行套用宽度。右/左缺失分别向道路内侧补宽度，画面外的缺失边界仍是推算。
7. 得到从下到上的完整中线点列，再分别汇总近/远区域。各区至少min_band_samples条有效行，取加权中位数，降低异常行影响。

valid要求近区域中线有效；远区缺失或有单侧推算则为degraded。只有单边但无近期双边宽度时为single_side，boundary_valid=true、valid=false；双侧全丢为lost。direction_error_px=远偏差−近偏差，仅在两个区域都有效时可用。
近区0.72～0.92、远区0.45～0.65、扫描范围0.30～0.97都是图像高度比例起点，不是实车标定值。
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
| mode | both双侧 / degraded有中线但降级 / single_side仅边界可用 / lost |
| boundary_valid / single_side / boundary_samples | 独立单边观测是否有效、left/right及实际内沿点列；不代表中线可靠 |
| boundary_direction_px | 可见边界远区减近区，仅两区有足够观测时有数值；否则null，不是中线偏差或转向命令 |
| width_age_ms | 独立单边推算使用的最旧宽度年龄；没有使用则null |
| turn_direction / turn_boundary | right/left/unknown及连接当前内沿的弯角点列；紫色显示 |
| reference_path / reference_path_valid / path_reason | 青色图像参考点列、是否通过像素黑区间隙检查及原因；不是实车可执行轨迹 |
| confidence | 实测行按1、推算行按0.35除以总扫描行数；近区无效时为0，不是概率 |
| corner | 转弯/大偏差候选，不能据此认定锐角角度 |
| finish_candidate | 简单横向黑色占比候选，未完成虚线专门检测/一圈确认 |
| samples | 下→上的完整点列：左右内沿、中心、左右各自是否实测；缺口不造点 |
| direction_error_px | 远偏差减近偏差；两个区域有效时才使用，不是航向角 |
| both_count / inferred_count | 真实双边行数 / 单侧推算行数 |

控制模块尚未接入。接入时必须先看valid和mode，degraded应限速；single_side只供观测，不得凭它继续发轮速。far_valid=false不可把远偏差0当可信值。相机固定、先在双边路段建立宽度再推过弯道；改变机位后重置。宽度默认不按时间过期，但仍须有当前单边观测；双侧全丢立即无效。保留宽度不能替代透视标定，改变机位必须重置。

## 浏览器人工验收

在X3上运行`python3 tools/vision_acceptance.py --camera 8 --port 5002`，浏览器打开`http://<X3-IP>:5002/`，可同时看原图、识别标记和二值图。完整流程及通过标准见[视觉人工验收](vision_acceptance.md)。

## 横向弯角与参考路径

逐行配对对宽黑段的拒绝只用于车道左右配对，不再代表丢弃其全部语义。corner_path使用完整二值图，从当前实测内沿种子所在连通黑带向前跟踪轮廓，在侧边出口结束；不会连接分离的前方横线。需要足够的近处入弯高度、横向出口长度及相符的道路内侧方向。

明确L形出口产生corner_reference；紫线为实际弯角内沿，青线为从画面底部相机参考中心平滑转向侧边的三次曲线。corner_path_clearance_ratio默认0.10，表示参考终点与前方黑边的图像间距约为图宽10%；不表示实际车道宽度或实车安全距离。整条曲线稠密检查黑区距离，路径被挡、空间不足、方向冲突时只输出corner_unknown，不画可用路径。

弯角结果不会再保留旧的直行samples，valid、near_valid、far_valid为false；reference_path_valid仅表示图像参考线通过检查。控制器仍未接入，不能将此字段直接作为电机启动许可。没有延伸至侧边的明确出口、完整发夹弯、交叉路口、车身位姿和毫米尺度规划仍未实现。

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
这不代表真实赛道通过；2026-12-03增加X3保存的一张左单边拐角证据离线回放，提取41个左内沿点，未进行闭环或实车试跑。单帧证据不能证明动态过直角/锐角能力。
初次出现多个相似白色走廊时仍可能选错；小车严重偏出、弯道边界横向延伸、反光或阴影也可能失败，需要真实录像确认并调整。
终点暂时只给简单候选，细虚线可能漏检，急弯也可能触发；不能接为直接停车条件。
旧图像分支不做透视矫正；当前默认地面分支已加入平面投影，仍需内参与畸变标定，不能将估计毫米尺度当作实测。

## 需要实车配合

先保持电机停止，用固定机位录制直道居中、偏左/偏右、左右转弯（含锐角）、终点附近画面。建议每种场景5～10秒，缓慢推车即可。
优先提供未标注的raw.avi，同时附带overlay.avi和vision.jsonl，便于定位阈值、区域、搜索窗口和单边推算问题。保持拍摄时摄像头安装角度不变。
没有真实录像前只能确认软件逻辑，不能确认实际循迹精度或锐角通过能力。此工具无串口逻辑；车上独立运行的旧控车程序需要先停止，避免摄像头争用或其它程序驱动车辆。

## 参考与实现边界

参考下列公开项目的算法组织方式，独立实现当前Python接口，没有复制其源码、旧标定参数或硬件控制：

- [Sata](https://github.com/Xiao-171-11/Sata)：边界起点、逐行中线、单边降低权重。
- [visial-line](https://github.com/drinkwat/visial-line)：左右边界局部窗口与中心偏差。
- [Loongson_SmartCar_2026](https://github.com/Loren-zzi/Loongson_SmartCar_2026)：左右边界点列及有效性划分。

直道仍采用扫描带连续跟踪；横向弯角另用OpenCV连通轮廓追踪，不引入上述项目的ROS、逆透视或全局曲线拟合。


用户提供的Webots仓库只供场地结构参考：https://github.com/lqx6688/yeyebei-webots 。本轮检查提交e49e69502ca6efcaafa751470fdb1f869d7a3d22；其中360mm车道及50mm黑边不作为实车标定值。未复制仿真资产、安装Webots或添加小车模型。
OpenCV二值化：https://docs.opencv.org/4.x/d7/d4d/tutorial_py_thresholding.html 。
