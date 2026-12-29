COMMAND_MAP = {
    "上": "W",
    "下": "S",
    "左": "A",
    "右": "D",
    "停止": "X",
    "停": "X",
    "STOP": "X",
}


class SerialCommunicator:
    def __init__(self, port: str = "/dev/ttyUSB0", baudrate: int = 9600, timeout: float = 1):
        """初始化运动控制串口。"""
        try:
            import serial
        except ImportError as e:
            raise RuntimeError("无法导入 pyserial，请先安装 serial/pyserial 依赖") from e

        try:
            self.ser = serial.Serial(port, baudrate, timeout=timeout)
            print(f"串口 {port} 已打开，波特率 {baudrate}")
        except Exception as e:
            raise RuntimeError(f"无法打开串口 {port}: {e}") from e

    def send_motion_command(self, direction: str):
        """发送运动指令到下位机。"""
        if direction not in COMMAND_MAP:
            raise ValueError(f"无效的运动方向指令: {direction}")

        command_char = COMMAND_MAP[direction]
        try:
            byte_data = command_char.encode("ascii")
            self.ser.write(byte_data)
            self.ser.flush()
            code_hex = byte_data.hex().upper()
            print(f"发送指令: {direction} -> '{command_char}' (0x{code_hex})")
        except Exception as e:
            raise RuntimeError(f"发送串口指令失败: {e}") from e

