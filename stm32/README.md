# STM32 下位机

沿用STM32F103C8、Keil MDK 5、ARM Compiler 5 V5.06 update 5 build 528与SPL。STM32执行轮速和本地保护，不处理视觉/语音。

## 当前实现

| 文件 | 内容 |
|---|---|
| Hardware/board_config.h | 原实车引脚、方向、45mm轮径/20减速比/52CPR；待核对 |
| Hardware/motor.c/.h | 20kHz PWM与方向；零占空比默认IN1=IN2高短路制动 |
| Hardware/encoder.c/.h | TIM3/TIM4增量编码器，方向和累计计数 |
| Hardware/timebase.c/.h | 1ms时基，原子取走10ms/100ms节拍 |
| Hardware/uart.c/.h | 115200串口、环形缓冲、硬件错误计数与有界发送 |
| App/pid.c/.h | 左右独立PI（保留PID接口，KD=0） |
| App/chassis.c/.h | 前馈+PI、死区补偿、轮速斜坡、左右交换、状态机、超时与编码器保护 |
| App/protocol.c/.h | 9字节轮速协议、启停、接管与反馈 |
| App/app_config.h | 控制参数与保护门限；APP_MOTION_READY=1，仍要求明确START |
| User/main.c | 10ms控制、100ms反馈；仅在控制任务后喂独立看门狗 |
| tools/protocol_codec.py | 纯Python编解码，无硬件副作用 |
| tools/motor_test.py | 只读监视、固定轮速、停车、接管台架工具 |
| tests/ | 真实应用C逻辑主机测试与Python协议测试，不参与Keil工程 |

上电不转，START后必须有新轮速；STOP/故障后轮速不会自动解锁。软件已经接通底盘流程，但未完成实车标定，不能据此认定整车可比赛。

控制周期以实际毫秒间隔计算；运行时超过50ms未执行控制进入故障。有效轮速超时300ms停车。接管本地2600ms降目标并制动，实际3秒机械停稳需测量。
目标≥80mm/s时，持续负反馈超过100ms报方向故障；持续低于10mm/s达1秒报堵转/无编码器故障。运动与测速都按MOTOR_SIDE_SWAP换成逻辑左右。

独立看门狗LSI/64、重装250，典型约400ms但受芯片LSI公差影响；主循环或时基停止喂狗后复位，上电仍停车。调试断点可能触发复位，不把软件测试当看门狗硬件验收。

## 构建与验证

打开Project.uvprojx，头文件目录Start;Library;User;Hardware;App。未更换编译器或迁移HAL/RTOS。
当前环境通过Clang严格C99语法和主机逻辑测试，**没有Keil完整编译、HEX、烧录或实车验证**。

仓库根目录可运行：

```sh
python3 stm32/tests/run_host_tests.py --sanitize
python3 -m unittest discover -s stm32/tests -p 'test_*.py' -v
```

主机测试使用stubs替换外设，覆盖启停、映射、斜坡、超时、半帧/坏帧、STOP优先、接管、计时回绕、UART故障、编码器反向和无反馈。它不模拟电机动力学，也不验证GPIO电平或物理刹车。

接下来按[台架验收](../docs/stm32_acceptance.md)操作；协议见[protocol.md](../docs/protocol.md)。替换固件前先准备已验证的原版本HEX与参数，以便恢复。

## 串口在线 PID 调参

已新增停车设置/读回左右轮PID及25Hz请求采样工具；需要先烧录本仓库v9固件。参数暂存RAM，复位恢复默认值。详见[在线调参步骤与协议](../docs/pid_tuning.md)。尚未Keil完整编译或实车验证。
