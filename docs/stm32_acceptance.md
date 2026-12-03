# STM32 底盘台架验收

本次软件已实现轮速闭环和协议，尚未烧录。先用原固件备份准备好恢复路径，再使用Keil全量编译生成新HEX。测试时车轮架空；只运行一个占用底盘串口的程序，旧X3控车程序先停止。

## 首轮硬件核对

1. 核对board_config.h：A/B通道与物理左右是否一致，电机和编码器前进方向是否一致。当前MOTOR_SIDE_SWAP=1、MOTOR_L_INVERT=1、MOTOR_R_INVERT=0仍为旧实车值。
2. 手动转轮，看编码器累计值和反馈方向；无需启动电机。
3. 核实TB6612的STBY高。Motor_Stop已改成IN1=IN2高、PWM=0的明确短路制动，参考[厂商真值表第4页](https://toshiba.semicon-storage.com/info/datasheet_en_20141001.pdf?did=10660)。这是电平逻辑，实际停稳时间必须观察。
4. 若仍有通道单向异常，先修硬件，不通过取消编码器保护或允许反转掩盖。当前协议拒绝负目标。

## PC或X3测试命令

在仓库根目录安装工具依赖并执行；Windows将端口换成COM5等：

```sh
python3 -m pip install -r stm32/tools/requirements.txt
python3 stm32/tools/motor_test.py --port /dev/ttyUSB0 monitor --duration 10
python3 stm32/tools/motor_test.py --port /dev/ttyUSB0 run --left 80 --right 0 --duration 2
python3 stm32/tools/motor_test.py --port /dev/ttyUSB0 run --left 0 --right 80 --duration 2
python3 stm32/tools/motor_test.py --port /dev/ttyUSB0 run --left 100 --right 100 --duration 3
python3 stm32/tools/motor_test.py --port /dev/ttyUSB0 stop
```

monitor完全只读；run先STOP确认，再START确认，周期发目标；结束、异常或Ctrl+C尽力发送STOP。程序崩溃/拔线则由STM32本地超时停车。工具run不会自动请求TAKEOVER，接管功能需在单一串口控制程序的运行流程中调用/测试，不要同时打开两个工具争用串口。

## 通过标准

| 测试 | 通过标准 |
|---|---|
| 仅上电/只monitor | 不转；反馈IDLE，无故障 |
| 单轮目标 | 只有指定物理轮前进，另一轮停止；反馈左右对应且正号正确 |
| 80/100/150mm/s稳态 | 实测能跟随；初始目标为稳态1秒均值误差≤20mm/s，无持续抖动/反转。需后续采样统计，不仅凭瞬时一行 |
| 目标0/STOP | 能实际停住；STOP之后再来的轮速不重新起步 |
| 拔线/停止发送 | 最后一条有效速度后约300ms进入FAULT并制动；恢复速度帧不自行走，必须新START |
| 无效帧/越界目标 | 拒绝且不续期；未知命令不能启动 |
| 重新START | 清旧目标，等待新的轮速，不恢复故障前速度 |
| TAKEOVER | 接管后目标平滑减小，本地2600ms结束并锁存；从发令到机械停稳≤3秒，轮速反馈只作辅助 |
| 编码器异常 | 正向目标却持续负反馈报故障4；持续无速度报故障5。断编码器只作短时架空测试，不长时间堵转 |
| 主循环/时基卡死 | 独立看门狗复位，随后不自动起步；需实物调试确认 |

状态0待机、1运行、2接管减速、3故障；故障码见protocol.md。遇到fault4/5先检查线序、编码器电源与计数，再调PI。

## 参数与当前限制

轮径/CPR/减速比决定速度换算；前馈830mm/s、PI 2.2/0.5、死区300均继承旧参数，未对新控制流程实测标定。微小目标可能受静摩擦限制，先从80～100mm/s架空测试。
本版不能替代X3的丢线判断；X3不能用过期画面持续生成新轮速。X3整车通信、控制器和任务状态机仍待接入，独立视觉验收工具不会让车运动。
