"""兼容旧入口：导航和硬件逻辑已拆到 navigation/ 与 hardware/。"""

from config.settings import BAUD_RATE, POSITION_FILE, SERIAL_PORT, TIMEOUT
from hardware.lidar_ros import LidarSubscriber, lidar_data, rclpy
from hardware.nfc_reader import NfcReader
from navigation.astar import (
    Coord,
    GRID_COLS,
    GRID_ROWS,
    OBSTACLE_THRESHOLD,
    astar,
    in_bounds,
    update_grid_with_lidar,
)
from navigation.position_mapping import extract_hid_part, load_position_mapping

reachable_grid = [[0] * GRID_COLS for _ in range(GRID_ROWS)]
GOAL = (5, 3)
_nfc_reader = None


def get_current_position_from_nfc():
    global _nfc_reader
    if _nfc_reader is None:
        _nfc_reader = NfcReader(
            port=SERIAL_PORT,
            baudrate=BAUD_RATE,
            timeout=TIMEOUT,
            position_file=POSITION_FILE,
        )
    return _nfc_reader.get_current_position()


def main():
    if rclpy is None:
        raise RuntimeError("ROS2 rclpy 不可用，无法启动 A* 主控")

    rclpy.init()
    lidar_subscriber = LidarSubscriber()
    grid = [[0] * GRID_COLS for _ in range(GRID_ROWS)]
    print("A* 主控启动，目标点:", GOAL)

    while rclpy.ok():
        pos = get_current_position_from_nfc()
        if pos:
            print(f"\n 当前 NFC 位置: {pos}")
            update_grid_with_lidar(grid, pos, lidar_data)
            path = astar(grid, pos, GOAL)

            if not path:
                print(" 无法规划路径，可能被障碍阻挡")
            else:
                print(" 当前路径:", path)
                if len(path) > 1:
                    next_step = path[1]
                    move_direction = ""
                    if next_step[0] < pos[0]:
                        move_direction = "左"
                    elif next_step[0] > pos[0]:
                        move_direction = "右"
                    elif next_step[1] < pos[1]:
                        move_direction = "下"
                    elif next_step[1] > pos[1]:
                        move_direction = "上"
                    print(f" 下一步建议：{move_direction}，前往坐标: {next_step}")
                else:
                    print(" 已到达目标点!")

        rclpy.spin_once(lidar_subscriber)

    rclpy.shutdown()


__all__ = [
    "BAUD_RATE",
    "Coord",
    "GOAL",
    "GRID_COLS",
    "GRID_ROWS",
    "LidarSubscriber",
    "NfcReader",
    "OBSTACLE_THRESHOLD",
    "POSITION_FILE",
    "SERIAL_PORT",
    "TIMEOUT",
    "astar",
    "extract_hid_part",
    "get_current_position_from_nfc",
    "in_bounds",
    "lidar_data",
    "load_position_mapping",
    "main",
    "reachable_grid",
    "rclpy",
    "update_grid_with_lidar",
]


if __name__ == "__main__":
    main()

