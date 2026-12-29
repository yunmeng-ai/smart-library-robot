"""兼容旧入口：雷达监听实现已迁移到 hardware.lidar_listener。"""

from hardware.lidar_listener import LidarListener, main

__all__ = ["LidarListener", "main"]


if __name__ == "__main__":
    main()

