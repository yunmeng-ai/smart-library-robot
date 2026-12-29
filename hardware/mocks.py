from navigation.astar import Coord


class MockSerialCommunicator:
    def __init__(self, *args, **kwargs):
        self.commands = []
        print("🧪 Mock 串口通信已启用，不会向真实下位机发送指令")

    def send_motion_command(self, direction: str):
        self.commands.append(direction)
        print(f"🧪 Mock 运动指令: {direction}")


class MockNfcReader:
    def __init__(self):
        self.current_position = (0, 0)
        print("🧪 Mock NFC 已启用，将根据导航结果模拟坐标变化")

    def get_position(self) -> Coord:
        return self.current_position

    def move_to(self, position: Coord):
        self.current_position = position

