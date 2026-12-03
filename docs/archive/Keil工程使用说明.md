> 历史资料：路径、参数、协议和STM32语音分工可能已失效。当前设计见 [项目入口](../../README.md)。

# Keil5 工程已生成 —— 使用与搭建说明

工程位置：`Project.uvprojx`（双击即可用 Keil5 打开）

历史版本曾编译通过（0 Error，0 Warning）；下文大小数据属于历史记录。当前工程使用 **ARM Compiler 5 V5.06 update 5 build 528**，需单独安装该编译器；本次整理未完成固件重编译，详见 [整理记录.md](整理记录.md)。

---

## 1. 现在目录长什么样

```
stm32\
├── Project.uvprojx          ← Keil 工程（就是它）
├── Project.uvoptx           ← 共享工程选项/调试配置
├── Start\                   ← 启动文件 + CMSIS（从江协模板复制）
│   ├── startup_stm32f10x_md.s
│   ├── stm32f10x.h  core_cm3.c/.h  system_stm32f10x.c/.h
├── Library\                 ← 标准外设库 FWLib（从江协模板复制，全量）
├── User\
│   ├── main.c               ← 你写的主函数（已含注释）
│   ├── stm32f10x_it.c/.h    ← 中断入口文件（模板原样，见第 4 节注意事项）
│   └── stm32f10x_conf.h
├── Hardware\                ← 自定义驱动模块（已含注释）
│   ├── robot_config.h  bsp_time.c/.h  motor.c/.h
│   ├── encoder.c/.h  pid.c/.h  chassis.c/.h  link.c/.h  voice.c/.h
├── Objects\                 ← 编译产物（yeye_car.axf / yeye_car.hex）
├── Listings\                ← 编译清单、map 文件
├── DebugConfig\
├── 代码讲解.md  对接清单与话术.md  与C的对接清单.md  视觉代码评审_给B.md
└── tools\ 给B\              ← Python 上位机模拟器 / 给 B 的代码
```

工程里四个分组（打开左侧 Project 窗口就能看到）：

| 分组 | 文件 | 作用 |
|---|---|---|
| **Start** | `startup_stm32f10x_md.s`、`system_stm32f10x.c`、`core_cm3.c`、头文件 | 启动、时钟、内核 |
| **Library** | FWLib 全部 .c/.h（misc、gpio、rcc、tim、usart、adc…） | 标准外设库 |
| **User** | `main.c`、`stm32f10x_it.c` | 主程序、中断文件 |
| **Hardware** | `bsp_time.c`、`motor.c`、`encoder.c`、`pid.c`、`chassis.c`、`link.c`、`voice.c` 及其头文件 | **你自己写的全部模块** |

> `Library` 分组里带着整个 FWLib 是江协模板的原样做法。你实际只用到 `misc / gpio / rcc / tim / usart`，其余的编译进去也只是多花一两秒，**不用删**（删了以后要用 ADC/EXTI 还得加回来）。真要精简，只保留这 5 个 .c 也能编译通过。

---

## 2. 工程里已经设好的东西（换电脑重建时照这个核对）

| 项目 | 值 | 在哪看 |
|---|---|---|
| 芯片 | STM32F103C8（STMicroelectronics，DFP 2.2.0） | Options → Device |
| 编译模式 | **C99** 勾选 | Options → C/C++ → 勾 `C99 Mode` |
| 预处理宏 | `USE_STDPERIPH_DRIVER` | Options → C/C++ → Define |
| 头文件路径 | `.\Start;.\Library;.\User;.\Hardware` | Options → C/C++ → Include Paths |
| 输出名 | `yeye_car` | Options → Output → Name of Executable |
| 生成 HEX | 已勾选 | Options → Output → Create HEX File |
| 输出目录 | `.\Objects\`，清单 `.\Listings\` | Options → Output / Listing |
| 优化等级 | 模板默认（Level 0 / 不优化最好调试） | Options → C/C++ → Optimization |

`.\Hardware` 这条路径**必须**在，否则 `#include "robot_config.h"` 之类全部找不到。

---

## 3. 怎么用（编译 / 下载 / 看结果）

**编译**：打开 `Project.uvprojx` → 按 `F7`（或工具栏 Rebuild）。第一次编译约 5~10 秒，全量 FWLib 需要编一遍；之后只编改动的文件。
产物在 `Objects\`：`yeye_car.axf`（调试用）、`yeye_car.hex`（烧录用）。

**下载有两种方式**：

1. **ST-Link / DAP-Link（推荐）**
   - Options → Debug → 选 `ST-Link Debugger` 或 `CMSIS-DAP Debugger`
   - 点旁边的 `Settings` → Flash Download 页 → 确认有 `STM32F10x Med-density Flash` 算法（工程里已配好 `STM32F10x_128.FLM`）
   - 勾 `Reset and Run`，这样下载完自动运行
   - 接线：SWDIO / SWCLK / GND / 3.3V（**不要接 5V**）

2. **串口 ISP（没有下载器时）**
   - BOOT0 跳线到 1，复位 → 用 FlyMcu / STM32CubeProgrammer 选 `yeye_car.hex`，DTR/RTS 勾"校验""编程后执行" → 下载完 BOOT0 跳回 0 再复位
   - 注意：**下载用的串口和 B 的视觉串口是同一个 USART1**，别同时占用

**看运行状态**：进 Debug（Ctrl+F5）→ Watch 窗口添加这几个变量最有用：

| 变量 | 看什么 |
|---|---|
| `g_link_fps` | B 实际发帧率（正常 20 左右；掉到 0 = 串口没数据） |
| `g_voice_frames` | 语音模块收到的合法帧数（说一句就加 1；不动 = 波特率/接线错） |
| `g_voice_errors` | 语音帧校验错误次数（一直涨 = 模块发的不是 HEX 或帧头不对） |
| `s_error` | 当前视觉偏差（正负号是否正确，见下） |
| `s_heading` | 航向角×100；等于 `0x7FFE`(-32770 显示为 32766/0x7FFE) 说明这一帧航向无效 |
| `s_stop_latch` | 1 = 被停车指令锁住（收到过 02 或找线超时）。车"有数据却不动"先看这个 |
| `s_err_d` | 偏差微分（抗画龙 D 项），正常应跟着偏差过零、有界；长期打满 ±2000 说明 B 的偏差在跳 |
| `s_speed_l` / `s_speed_r` | 左右实际速度（mm/s） |
| `chassis.c` 里的 `s_state` | 0=IDLE 1=RUN 2=FAULT |
| `s_lost` | 1 = 正在找线 |

---

## 4. 三个必须知道的注意点

**① `stm32f10x_it.c` 里不要加 `USART1_IRQHandler` 和 `TIM1_UP_IRQHandler`。**
我已经确认模板这个文件里**没有**这两个函数（只有一个注释掉的 `PPP_IRQHandler` 示例），所以不会冲突。因为这两个中断服务函数写在你自己的代码里：
- `link.c` 里的 `USART1_IRQHandler`（串口收字节）
- `bsp_time.c` 里的 `TIM1_UP_IRQHandler`（1ms 时基）

如果哪天在 `stm32f10x_it.c` 里又补一遍，编译会报 **`L6200E: Symbol xxx multiply defined`**，删掉其中一份即可。

**② 绝对不要开 printf 重定向到 USART1。**
江协教程里有一段 `fputc` 重定向，作用是让 `printf` 从串口打印。你的 USART1 是**二进制协议通道**，printf 会往帧流里灌 ASCII 字符，B 那边直接解析错乱、车乱跑。要打印调试信息：用 Keil 的 Debug Watch / 逻辑分析仪，或者临时改用 USART3（PB10/PB11，预留给语音的那组）。

**③ 第一次上电先架空车轮。**
烧进去以后车会**自动起步**（`LINK_AUTO_START = 1`，收到第一帧有效偏差就开跑）。第一次测试务必把车架起来（轮子悬空），确认：
- 轮子转向和"前进"一致（不一致就改 `motor.c` 里的 `MOTOR_LEFT_INVERT` / `MOTOR_RIGHT_INVERT`）
- 给一个正偏差，车该往左偏（不对就改 `robot_config.h` 的 `STEER_SIGN`）
- 拔掉串口线 0.5 秒内应自动停车

---

## 5. 常见报错对照表

| 报错 | 原因 | 怎么修 |
|---|---|---|
| `cannot open source input file "stm32f10x.h"` | 头文件路径没配 | Options → C/C++ → Include Paths 补 `.\Start;.\Library` |
| `L6200E: Symbol USART1_IRQHandler multiply defined` | 中断函数定义了两份 | 删掉 `stm32f10x_it.c` 里那份（见注意事项①） |
| `error: #268: declaration may not appear after executable statement in block` | 没开 C99 | Options → C/C++ → 勾 `C99 Mode` |
| `Undefined symbol SystemInit` | 少了 `system_stm32f10x.c` 或启动文件不是 `_md` | 检查 Start 分组；C8T6 必须用 `startup_stm32f10x_md.s` |
| `No ST-LINK detected` | 驱动 / 接线 | 装 ST-Link 驱动，查 SWDIO/SWCLK/GND/3.3V |
| `Cannot Load Flash Programming Algorithm` | 下载算法没配 | Options → Debug → Settings → Flash Download → Add → `STM32F10x Med-density Flash` |
| 中文注释乱码 | 文件编码和 Keil 设置不一致 | Edit → Configuration → Encoding 选 `UTF-8`（本工程文件都是 UTF-8） |
| 编译报 `#5: cannot open source input file "robot_config.h"` | 少了 `.\Hardware` 路径 | Include Paths 加上 `.\Hardware` |
| `Error: L6218E: Undefined symbol ...` 指向某个 `Motor_xxx` | 某个 .c 没加进 Hardware 分组 | 右键分组 → Add Existing Files |

---

## 6. 换电脑 / 重装 Keil 时怎么从零重建（备用）

工程文件 `Project.uvprojx` 是文本文件，可以直接拷走用，但换电脑要保证两件事：**Keil5 装了 `Keil.STM32F1xx_DFP` 包**、**目录相对位置不变**。如果非要重新建：

1. Keil → Project → New uVision Project → 选目录 `仓库根目录` → 芯片选 `STM32F103C8`
2. 弹出 **Manage Run-Time Environment 时点 Cancel**（关键！点了 OK 会引入 CMSIS 组件，和标准库打架）
3. 把江协模板里的 `Start`、`Library` 两个文件夹整个复制进来（本仓库已包含，无需依赖原电脑上的模板目录）
4. 建四个分组：`Start` / `Library` / `User` / `Hardware`，分别 Add Existing Files
5. Options → C/C++：Define 填 `USE_STDPERIPH_DRIVER`，Include Paths 填 `.\Start;.\Library;.\User;.\Hardware`，勾 C99
6. Options → Output：勾 Create HEX File，输出名 `yeye_car`
7. F7 编译

---

## 7. 实测编译结果（2026-11 更新：6 字节协议 + 航向 + D 项）

```
Program Size: Code=9700  RO-data=268  RW-data=116  ZI-data=1764
".\Objects\yeye_car.axf" - 0 Error(s), 0 Warning(s).
```

- Code 9700 字节 / Flash 64KB → 占用 15%
- RW + ZI = 116 + 1764 = 1880 字节 / RAM 20KB → 占用 9%
- （4 字节协议那一版是 Code=9180 / RW=96 / ZI=1760；加航向解析、偏差微分、停车锁存多用了 520 字节）
- 余量很大，后面加 OLED 显示、语音模块、ADC 电池检测都够用
