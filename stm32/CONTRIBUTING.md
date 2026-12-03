# 开发约定

- `Start/`、`Library/`保留第三方版权声明，不改动标准库。
- 硬件配置集中在`Hardware/board_config.h`，控制参数集中在`App/app_config.h`。
- 协议唯一说明为`../docs/protocol.md`；修改协议时同步X3与STM32，不能混用旧偏差帧。
- STM32不添加语音词条、视觉偏差或终点识别逻辑。
- 中断只做短操作；业务处理放主循环，禁止在底盘UART上混入printf。
- 新文件同步加入`Project.uvprojx`与`Project.uvoptx`，不提交Objects、Listings或HEX。
- 占位接口须明确拒绝或报未实现，不能伪装成执行成功。
- 完成模块时同步README状态；可烧录版本需完整编译和台架验证。
