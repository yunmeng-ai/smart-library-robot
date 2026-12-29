"""兼容旧入口：运动控制串口实现已迁移到 hardware.serial_motion。"""

from hardware.serial_motion import COMMAND_MAP, SerialCommunicator

__all__ = ["COMMAND_MAP", "SerialCommunicator"]

