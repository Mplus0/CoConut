"""TODO: X3与STM32新轮速协议；唯一规范见docs/protocol.md。

115200 8N1，不发送旧AA偏差帧。导入不打开设备。
实现时处理校验、反馈、超时、停车锁存和异常退出。
"""


class SerialLink:
    def open(self, port, baudrate=115200):
        raise NotImplementedError("新轮速协议和串口接入尚未实现")

    def send_targets(self, targets):
        raise NotImplementedError("轮速帧编码待实现")

    def send_command(self, command):
        raise NotImplementedError("启动/停车/接管指令待实现")

    def read_status(self):
        raise NotImplementedError("底盘状态解析待实现")

    def close(self):
        raise NotImplementedError("停车与串口关闭待实现")
