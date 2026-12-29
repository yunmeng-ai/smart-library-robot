from config.settings import BAUD_RATE, POSITION_FILE, SERIAL_PORT, TIMEOUT
from navigation.position_mapping import extract_hid_part, load_position_mapping


class NfcReader:
    def __init__(
        self,
        port: str = SERIAL_PORT,
        baudrate: int = BAUD_RATE,
        timeout: float = TIMEOUT,
        position_file=POSITION_FILE,
    ):
        try:
            import serial
        except ImportError as e:
            raise RuntimeError("无法导入 pyserial，请先安装 serial/pyserial 依赖") from e

        self.ser = serial.Serial(port, baudrate, timeout=timeout)
        self.card_to_position = load_position_mapping(position_file)
        print(f"串口 {port} 已打开，等待 RFID 数据...")

    def get_current_position(self):
        if self.ser.in_waiting <= 0:
            return None

        data = self.ser.read(self.ser.in_waiting)
        full_uid = data.hex().upper()
        card_id = extract_hid_part(full_uid)
        if not card_id:
            return None
        return self.card_to_position.get(card_id)

