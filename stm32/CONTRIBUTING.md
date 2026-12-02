# 协作开发说明（GitHub）

本仓库是 **椰椰杯成员A · STM32F103C8T6 运动控制** 的固件工程，可直接用 Keil MDK 打开编译。

## 1. 仓库结构

| 路径 | 内容 | 是否需要改 |
|---|---|---|
| `Project.uvprojx` | Keil 工程文件（双击打开） | 加文件时才改 |
| `User/` | `main.c` 主循环、中断入口、库配置 | 加功能时改 |
| `Hardware/` | 底盘、电机、编码器、PID、串口协议、语音等自写驱动 | **日常主要改这里** |
| `Project.uvoptx` / `DebugConfig/` | 共享调试配置（个人界面布局另行忽略） | 调试配置有意变更时改 |
| `Start/` | 启动文件 + CMSIS（ST 官方） | 不动 |
| `Library/` | STM32F10x 标准外设库（ST 官方） | 不动 |
| `tools/vision_sim.py` | 无硬件时的视觉/串口模拟器 | 联调时用 |
| `给B/car_vision_v2.py` | 给成员B的视觉参考实现（仅参考） | 不动 |
| `*.md` | 接线、协议、调试、代码讲解等文档 | 协议变更时同步 |

## 2. 开发环境

- **Keil MDK 5.x + ARM Compiler 5 V5.06 update 5 build 528**；当前工程不是 ARM Compiler 6 配置。
- 器件包：`Keil.STM32F1xx_DFP.2.2.0`
- 芯片：`STM32F103C8`（Cortex-M3，64KB Flash / 20KB RAM）
- 下载器：ST-Link V2
- 编译：打开 `Project.uvprojx` → `F7`。产物在 `Objects/yeye_car.hex`（已被 `.gitignore` 忽略）

> 固件二进制不发仓库；要发版本请用 GitHub **Releases** 附上 hex。

## 3. 分支与提交

- `main`：始终保持可编译、可上车。
- 开发分支：`feature/xxx`、`fix/xxx`，通过 Pull Request 合并。
- 提交信息：`模块: 做了什么`，例如 `chassis: 修正差速限幅`、`link: 增加航向字段校验`。
- 合并前自检：
  1. Keil 全量编译 **0 Error 0 Warning**；
  2. `git status` 里没有 `Objects/`、`Listings/`、`*.uvguix.*`、`*.hex`；
  3. 改动涉及协议时，README 第 4 节已同步。

## 4. 改代码的约定

- **引脚、参数、功能开关只改 `Hardware/robot_config.h`**，其它 `.c` 不要散落魔数。
- 中断服务函数里只做收字节/置标志，**不做浮点和长逻辑**（解析放主循环）。
- 注释保持中文、函数头写清“功能/参数/返回/注意事项”（江协风格）。
- 协议帧格式改动必须：改 `link.c` → 改 README 第 4 节 → 通知成员B，三者缺一不可。
- 不要整体替换 `Hardware/` 下的文件，按函数/模块小步改，方便 review。

## 5. 容易冲突的文件

- `Project.uvprojx` / `Project.uvoptx`：两人同时“Add Existing Files”必冲突。加文件前先在群里说一声，由一人操作。
- `Project.uvguix.*`：每个人自己的窗口布局，已在 `.gitignore` 中忽略，**不要提交**。
- 构建 hex 和视频等产物不入库；发布固件使用 Releases。
- `Library/`、`Start/` 保留原始版权声明；项目尚未指定统一开源许可证。

## 6. 首次上传到 GitHub

```bash
cd <本地路径>/stm32
# 本次整理已初始化 main 分支；新复制目录尚未初始化时再运行 git init
git status --short
git add .
git diff --cached --stat
git commit -m "init: STM32F103 运动控制工程"
git branch -M main
git remote add origin https://github.com/<你的用户名>/<仓库名>.git
git push -u origin main
```

队友克隆后直接双击 `Project.uvprojx` 即可编译；目录结构不要改，工程内全部是相对路径。
