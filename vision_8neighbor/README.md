# 八邻域视觉循迹独立实验

结论：**暂不建议替换正式算法**。本实验的 C++ 八邻域边界搜索很快，能够连续跟踪横向/斜向边界；但低机位、急弯近端中心线出画及偏移几何限制仍造成明显丢线。保留实验代码，后续可考虑将边界提取模块用于正式算法的可选观测源，不能把这次结果当成实车验收通过。

所有代码、验收程序和结果均在本目录。`car_ws` 仅作为只读对照；既有文件的内容哈希已核对未变。不新建分支，不连接底盘。

## 运行

在 Coconut 根目录执行，要求 Python 3.9+、C++17 编译器。C++ 核心不依赖 OpenCV C++ SDK，也不依赖 Python 开发头文件。

```bash
python3 -m pip install -r vision_8neighbor/requirements.txt
python3 -m vision_8neighbor.build
python3 -m unittest discover -s vision_8neighbor/tests -v

# 完整600帧、新旧算法、四种阈值、全部视频和统计
PYTHONDONTWRITEBYTECODE=1 python3 -m vision_8neighbor.benchmark \
  --output vision_8neighbor/results/final --threshold-sweep --mp4

# 只运行新算法
python3 -m vision_8neighbor.replay --output vision_8neighbor/results/eight --mp4
```

默认直接读取 `car_ws/data/videos/raw.avi`。该路径在本工作区不存在，本次实际读取唯一的 `car_ws/data/videos/recordings/capture-20261204-001057-407883/raw.avi`（600帧、30 FPS）；未复制原始视频。可用 `--input /完整路径/raw.avi` 明确指定。来源及 SHA-256 写入 `report.json`。

RDK X3 可用 `CXX=g++ python3 -m vision_8neighbor.build`。动态库在 `_native/` 本地生成；不要把 Mac 二进制复制到 X3，复制源码后重新编译。首次构建和固定投影缓存构建是启动工作，不包含在每帧耗时中。

macOS 的 `--mp4` 使用系统 `avconvert`。其他系统保留 MJPEG AVI；可自行转码 MP4。验收页没有 MP4 时仍可逐帧查看，并提供5fps JPEG抽样播放。

## 浏览器验收：两份独立入口，共用同步对比页

```bash
# 八邻域，默认5010端口
python3 -m vision_8neighbor.acceptance_eight
# 正式算法，默认5011端口，读取独立进程生成的对照结果，不改car_ws
python3 -m vision_8neighbor.acceptance_current
```

- 八邻域：`http://127.0.0.1:5010/eight`
- 正式算法：`http://127.0.0.1:5011/current`
- 同步对比：`http://127.0.0.1:5010/both`（任一入口也都提供三个页面）。

页面支持同步播放、精确帧号/时间定位、左右键逐帧、连续丢线路段跳转、原图、边界、拐点、鸟瞰、逐帧状态、性能统计及人工备注。暂停时使用原视频对应帧的 JPEG，避免播放器关键帧定位影响验收。备注只追加在 `results/final/manual-review.jsonl`，可在页面导出。

在小车主机启动时可加 `--host 0.0.0.0`，浏览器访问 `http://<小车IP>:5010`。也可保留本地绑定，在电脑运行：

```bash
ssh -N -L 5010:127.0.0.1:5010 -L 5011:127.0.0.1:5011 <用户名>@<小车IP>
```

两个程序验收的是已生成的离线结果，耗时来自生成阶段；浏览器解码、绘制、网络转发不计入算法耗时。

## 摄像头实时验收（只做视觉）

```bash
python3 -m vision_8neighbor.live --source 8 --host 0.0.0.0 --port 5010
```

访问 `http://<小车IP>:5010/`。左侧原图、中间正式算法、右侧八邻域，共用同一摄像头帧；采集只保留最新帧，不积压浏览器请求。页面显示路径/近远有效性、终点、实际算法耗时及最近500帧统计；绘制编码不计入算法耗时。相机或处理失败会显示错误，超过3秒未更新会标记过期。程序仅导入视觉模块，不导入串口、底盘或电机控制。

正式算法默认只读加载同级 `car_ws`；可用 `--baseline-dir <目录>` 指向指定版本的 `vision.py`、`ground_path.py`、`corner_path.py`、`config.yaml`。小车本次使用 `results/live-baseline/` 中的 `f4be321` 视觉快照，以保留原有小车项目和配置。实时对比两侧均使用200mm/40°/350mm估计几何参数，不代表已完成实车标定。实时入口无需离线视频或验收结果。

## 实现流程

1. OpenCV 缩放320×240、3×3轻量模糊、固定阈值/Otsu；不对整幅图做破坏性形态学处理。
2. 独立识别规则终点短条，连续3帧确认。仅分离确认过的标线，保留纵向持续的赛道边界；输出独立终点事件。
3. 由近处已观测白区建立连通区域；6条横向探测线只用于找种子，不用于逐行提取边界。左右种子独立成立。
4. **C++17 Moore 八邻域左右手寻线**：保留墙在对应一侧，逐点输出白路面内沿。点数上限768；图像边缘、未知邻点、重复状态和胶带端头均终止。单侧结束不阻塞另一侧。
5. 近处无侧边时，继续向上找种子；只有之前已观测并确认转向时，才允许纵向种子续接横向外边界。单独横线不会冷启动猜方向。
6. 中值去像素齿、缓存逆投影、地面10mm等距重采样、轻量滤波和局部方向角/NMS拐点检测。重合较多的左右轨迹判为同一条边，剔除重复一侧。
7. 双边按法线与对侧线段相交配对；近处只有单侧时，用单侧法向偏移补到双边可见部分。单边按局部法向偏移，不做逐行横向平移。角点采用偏移线交点和短距离圆滑；偏移反向或自交时截断。
8. 最终路径逐段稠密检查语义边界、已观测连通白区和图像范围，只保留首段连续有效前缀。参考长度上限600mm；无车身锚点补线、无远端外推。
9. 转向方向连续确认、短时记忆和稳定方向恢复。近/远预瞄按已观测路径弧长取60/180mm；明确弯道的远预瞄缩至120mm。不足长度时返回null，不伪造远点。

`reference_path_valid` 只表示当前存在不少于60mm的验证参考段；`valid` 还要求覆盖与正式算法相同的近区图像带。`near_preview_mm`/`far_preview_mm` 从首个已观测参考点起算，**不是**从不可见的车身原点起算；`start_gap_mm` 明确记录这段间隔，不能当作可直接控车的路径。配置350mm为净宽起点；可关闭 `learn_width`。开启时只使用双边观测估计投影宽度，并明确输出估计值。

相机高200mm、下倾40°、视场角70°为初值。未提供完整内参时 `geometry_approximate=true`；毫米尺度、角度与分类均不是标定测量结果。

本版本先实际测试了纯边界方案，没有再堆叠旧算法或辅助规划。急弯中心线出画时保守拒绝；不借用正式算法的路径提高显示率。

## 源码职责

| 文件 | 职责 |
|---|---|
| `boundary_native.cpp` | C++八邻域搜索、端头/重复保护、自交前缀检测 |
| `boundary.py` | ctypes、种子、边界点处理与拐点 |
| `geometry.py` | 独立针孔/IPM、缓存映射、滤波及重采样 |
| `path.py` | 法线配对、偏移、角点处理及逐段验证 |
| `vision.py` | 统一入口、转向与终点状态；不依赖car_ws模块 |
| `replay.py` | 独立输出四路可视化及对比视频 |
| `benchmark.py` | 只读进程运行正式算法、阈值比较、同口径统计和审查截图 |
| `acceptance*.py`、`templates/` | 两套浏览器验收与同步对比 |
| `tests/` | 原生左右手追踪、端头、锐角、投影、配对、未知区、碰撞和Web契约 |

## 开源源码调研与许可证

已阅读核心源码，未只看 README；固定到以下提交。完整文件哈希、源码行范围见 `references.json`。

- **HaliFax-Desk / SmartCar21-Loongson**：`FixStartRow.cpp` 的 `get_start_point`、`search_l_r`（276–555行）展示黑白跳变种子、双手邻域次序、上限和停滞保护。注意 `HALF_8Area.py` 虽名为8Area，其主要路径实际逐行取白色范围，未将它当作本实验核心。`Turing_point.py` 的逐行跳变角点仅作局限性参考。
  [八邻域核心](https://github.com/HaliFax-Desk/SmartCar21-Loongson/blob/c5aecf69b44dd5525ccc8a2fe9a0d6d008db0dc1/LineDetect/Cpp_Code/FixStartRow.cpp#L276-L555)
- **Loren-zzi / Loongson_SmartCar_2026**：阅读 `image_test.cpp` 的种子/独立活跃标志、`smooth_and_resample_ipm_points`、`build_ipm_offset_midline`，以及 `car_control.cpp` 的预瞄选点与连续段处理。采用连续点集、法向偏移和分场景预瞄思想；未引入环岛/障碍FSM、车身锚点强连或末端外推。
  [寻线与IPM](https://github.com/Loren-zzi/Loongson_SmartCar_2026/blob/03d5bfe4612dbbfd1a14f4825e9b1ceab4614103/project/code/image_test.cpp#L774-L1045) · [预瞄实现](https://github.com/Loren-zzi/Loongson_SmartCar_2026/blob/03d5bfe4612dbbfd1a14f4825e9b1ceab4614103/project/code/car_control.cpp#L469-L708)
- **xuxwww / smtcgo**：阅读 `get_start_point.cpp` 的横纵种子搜索、`skeleton.cpp` 的8邻居查表骨架化。借鉴种子搜索思路，未采用全图反复细化，也未把缺失边界替换为图像边框。
  [种子源码](https://github.com/xuxwww/smtcgo/blob/9cbc77dcd7040fe116c470d6572a731839bc1da2/src/find_line_lib/get_start_point.cpp) · [骨架源码](https://github.com/xuxwww/smtcgo/blob/9cbc77dcd7040fe116c470d6572a731839bc1da2/src/find_line_lib/skeleton.cpp)
- **LeviKing98 / SmartCar**：阅读 C# `ImageProcess.cs` 的 `Initial_Seed_Find`、`EightRegionScan_1_NC/SC`、`Traverse_Agl_1/2` 和反向检测。参考方向状态、点数上限及有序角点的思路，未迁移双车、斑马线竞赛状态机。
  [核心C#源码](https://github.com/LeviKing98/SmartCar/blob/d443a2dae9dcf2f29031e7da05f1dc87f2bb3c25/ImageProcess.cs)

四个仓库均未发现适用于这些核心寻线源码的明确统一许可证。Loren 的 README 也明确没有新增统一许可证；仓库中第三方库许可证不代表核心代码授权。本目录为独立实现，未复制这些仓库的核心代码或移入整个工程。

## 本次实拍结果

本机：Apple M5 / macOS 26.6 / Python3.9.6 / OpenCV4.11 / NumPy1.26.4。相同600帧、30 FPS，正式算法单独子进程实跑，算法计时不含视频解码、绘制及编码；首帧保留。模式分类依据不同，不应直接把“普通/弯道帧数”当作等价真值。

| 指标 | 八邻域 | 当前正式算法 |
|---|---:|---:|
| 有参考路径 | 532/600 (88.67%) | 597/600 (99.50%) |
| 近区有效 | 502 | 584 |
| 最长连续丢失 | 25帧 / 0.833s | 3帧 / 0.100s |
| 平均算法耗时 | 1.80ms | 4.40ms |
| P95 | 2.30ms | 9.14ms |
| 最大 | 21.23ms | 11.21ms |

八邻域普通帧：2.17/2.38/21.23；弯道帧：1.55/2.28/13.40（平均/P95/最大，ms）。原生C++追踪：0.03/0.05/0.09。普通模式最大值存在超过13ms的耗时尖峰，不能宣称所有帧达标；X3尚未实测。

可用单边观测的194帧中，126帧有参考；缺失集中在急弯深处。正式算法未暴露同定义的连续边界观测标志，因此对照列为N/A，不用0伪装成功率。

共同覆盖的430个帧对、统一320px坐标/固定检查行上，位置步进P95：八邻域11.80px，正式算法7.92px；超过32px的跳变分别1/7次。不能只看单个跳变计数断定更稳定。

参考路径与语义二值黑区重叠、自交及越出图像均为0帧；这是自动代理检查，不等于真实赛道边界人工标注的零穿越证明。全部原生点的相邻步长均满足八邻域，未发现跳点。

固定60、85、110与Otsu均跑满600帧：

| 阈值 | 有参考帧 | 近区有效帧 |
|---|---:|---:|
| fixed 60 | 526 | 491 |
| fixed 85 | 532 | 502 |
| fixed 110 | 533 | 492 |
| otsu  | 531 | 503 |

默认保留85：比60更能保留反光胶带连续性，比110少引入背景暗区。各方案仅差少量帧，未按最高显示率选阈值。对比图保存为 `results/final/threshold-comparison.jpg`。

## 视频复核、失败与整合建议

已检查生成视频的等间隔60帧时间线，另复核三个长丢线段及端头、单边、终点/转弯片段；截图与记录见 `screenshots/`、`case-index.json`、`visual-review.json`。早期纯实现出现过内偏移折返和端头外沿回绕，已通过几何处理、原生端头保护和自交前缀截断修正，未用提高可用率作为唯一优化目标。

剩余主要丢失区间：5.87–6.50s（20帧）、12.60–13.40s（25帧）、17.40–17.90s（16帧）。这些场景仍能看到连续横向边界，但正常法向偏移中心线落到视野外，或剩余可验证前缀不足60mm；保留拒绝输出，不强行填充。少量单双边切换仍有位置跳变，受估计相机参数和宽度估计影响。

终点区可持续循迹，未确认输出左转；但本视频没有逐帧转向/物理角度真值。可靠端头过滤后，>105°“锐角”观测为0；不能把原先端头产生的锐角假象算作能力。135°转向的有序边界只通过了合成单元测试，极锐实拍能力仍待专门数据与标定验证。

因此**不建议把当前纯八邻域方案直接整合成正式参考路径算法**。它的边界提取低耗时且横向连续性有价值，但本轮失效时间与控制参考覆盖明显落后于正式算法。下一步若继续，应先标定、补充极锐数据，再单独比较“八邻域观测 + 原有局部规划”的收益；本次没有未经验证地叠加这条路线。

## 产物

`results/final/` 包含：

- `boundaries.avi/mp4`：左右边界，灰色为剔除的重复同边。
- `corners.avi/mp4`：八邻域点与估计拐点。
- `birdseye.avi/mp4`：鸟瞰与中心线，灰色未知区。
- `trajectory.avi/mp4`：最终参考与近远预瞄点。
- `baseline*.avi/mp4`、`comparison.avi/mp4`：正式算法及左右同步对照。
- `frames.jsonl/csv`、`baseline.jsonl`、`report.json`、`audit.json`、`threshold-sweep.json`。
- 典型失败截图、60帧时间线和人工复核记录。

`results/` 与本机动态库不纳入Git。代码和配置已独立保留，可重复运行。
