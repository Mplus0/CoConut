# 串口在线轮速 PID 调参

本功能需要烧录本仓库的 STM32 **9字节协议固件**。2026-12-06实车仍返回旧版 `BB ... 55`，不是这个固件；不能直接对旧固件在线调参。尚未在Keil完整编译、烧录或实车验收，主机测试不替代这些步骤。

## 烧录一次，之后不必反复编译

1. 在Windows电脑拉取本次main，使用Keil打开 `stm32/Project.uvprojx`；沿用工程的ARM Compiler 5 / SPL，执行Rebuild。
2. 先保存现有可恢复固件和硬件参数，架空车轮，烧录新HEX。初次烧录会同时切换为v9协议和本仓库底盘实现，应重新核对电机/编码器方向、逻辑左右、启停与保护。运行期只读工具不代表实车验收通过。
3. X3或电脑安装 `python3 -m pip install -r stm32/tools/requirements.txt`。只运行一个占用底盘串口的程序。
4. 先运行get确认新接口，再开始参数调整。Windows把端口改为COM编号。

```bash
# 不发启停命令，读回两轮Kp/Ki/Kd
python3 stm32/tools/pid_tune.py --port /dev/ttyUSB0 get

# 自动STOP并等待新鲜反馈、轮速低于8mm/s，再改一个参数并读回核对
python3 stm32/tools/pid_tune.py --port /dev/ttyUSB0 set --side left --coefficient p --value 2.2
python3 stm32/tools/pid_tune.py --port /dev/ttyUSB0 set --side left --coefficient i --value 0.5
python3 stm32/tools/pid_tune.py --port /dev/ttyUSB0 set --side left --coefficient d --value 0

# 此命令会转轮：固定目标，默认3秒，结束STOP。CSV路径必须尚不存在。
python3 stm32/tools/pid_tune.py --port /dev/ttyUSB0 run --left 80 --right 80 --duration 3 --csv run-001.csv
```

`--side right`调整右轮。左右参数独立；固件启动默认均为2.2/0.5/0。
参数在RAM内，STOP/START保留，断电/复位恢复 `app_config.h` 默认值。调好后将两轮结果记录；当前默认宏为两轮共用，若两轮最终需要不同值，应另行固化两套默认值。

CSV保存板端毫秒时间戳（uint32会回绕）、斜坡后的两轮目标/实测速度、实际逻辑左右PWM、状态/故障、用户给定目标以及本次运行读回的六个PID系数。
工具请求25Hz采样，底盘普通反馈仍为10Hz；实际频率和传输延迟需实测。丢失/顺序错误的采样组不会复用上一组的值。测试最长30秒，反馈失联、底盘非RUN、控制调度超过100ms、Ctrl+C、SIGTERM或异常时退出并尽力STOP；进程被强杀/断线仍依靠STM32本地300ms超时。

## 调试顺序

先调左右轮速度内环，再调地面循迹转向外环。架空可观察起步、抖动、超调和静态误差，地面负载下必须复核。每次只改一个系数并保存独立CSV；先保持D=0，以P调整响应，再用I消除持续偏差。前馈、最小占空比、速度滤波和加减速斜坡也会影响响应，不能把所有误差都归到PID。运行中改参数会被固件拒绝，先停车。

## 扩展协议

保持原9字节格式 `AA 55 TYPE D0 D1 D2 D3 XOR 0D`，多字节小端，校验覆盖TYPE和4字节正文。

| TYPE | 内容 |
| --- | --- |
| 03 PID_SET | side, coefficient, value低, value高 |
| 04 PID_GET | side, coefficient, 0, 0 |
| 05 SAMPLE | 0,0,0,0；最多每40ms响应一组，不续期轮速命令、不启动运动 |
| 83 PID_ACK | 成功应用的side, coefficient, value低, value高 |
| 84 PID_VALUE | 当前side, coefficient, value低, value高 |
| 85 PID_ERROR | 原请求TYPE, side, coefficient, reason |
| 86 SAMPLE_TARGETS | 左右斜坡目标，各int16 mm/s |
| 87 SAMPLE_DUTY | 左右实际输出，各uint16 PWM计数0～3599 |
| 88 SAMPLE_TIME | 本组采集时的uint32毫秒时间戳，作为组结束标记 |

side=0逻辑左、1逻辑右，coefficient=0(P)、1(I)、2(D)。value为系数×1000的uint16整数，分辨率0.001；允许P=0～20、I=0～50、D=0～2。这些是协议边界，不是建议增益。
PID_ERROR的reason=1参数/保留字节非法、2未停车（含非IDLE或任一实测速度绝对值≥8）。故障状态不允许改参数。有效SET才回复ACK并清该轮积分/微分历史，GET不改变参数或运动许可。

每组SAMPLE按顺序输出：81 SPEEDS、82 STATE、86 TARGETS、87 DUTY、88 TIME。100ms普通81/82反馈保持不变。采样请求限频，防止持续请求拖住10ms控制；PID读写、采样均不刷新300ms轮速超时，也不修改last_command。

## 自动验证

```bash
python3 stm32/tests/run_host_tests.py --sanitize
python3 -m unittest discover -s stm32/tests -p 'test_*.py' -v
```

测试包含真实C控制/协议/PID的参数隔离、范围校验、运行/故障/滑行拒绝、参数影响输出、START保留/复位恢复、采样限频和UART故障停车，以及Python编解码、读写核对、缺帧、启停顺序、响应超时不启动与退出停车。

本次主机验证：10组真实C逻辑测试（含ASan/UBSan）通过，9项STM32 Python测试通过，当前控制链/八邻域相关测试通过。全量car_ws测试仍有17项失败、6项错误；在本次修改前的main基线复现相同结果，属于保留的旧视觉测试与旧接口不匹配，未通过删除/跳过测试掩盖。
