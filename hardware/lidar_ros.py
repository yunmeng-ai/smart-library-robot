import math

try:
    import serial
except ImportError:
    serial = None

try:
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import LaserScan
except ImportError:
    rclpy = None

    class Node:
        def __init__(self, *args, **kwargs):
            pass

    class LaserScan:
        pass


lidar_data = {
    "front": None,
    "left": None,
    "right": None,
    "back": None,
}


class LidarSubscriber(Node):
    def __init__(self):
        if rclpy is None:
            raise RuntimeError("ROS2 rclpy 不可用，无法启动激光雷达订阅器")
        super().__init__("lidar_subscriber")
        self.subscription = self.create_subscription(
            LaserScan,
            "/scan",
            self.listener_callback,
            10,
        )
        self.subscription

    def listener_callback(self, msg: LaserScan):
        lidar_data["front"] = self.get_distance_by_angle(msg, 0)
        lidar_data["left"] = self.get_distance_by_angle(msg, 90)
        lidar_data["right"] = self.get_distance_by_angle(msg, -90)
        lidar_data["back"] = self.get_distance_by_angle(msg, 180)

    def get_distance_by_angle(self, msg: LaserScan, target_angle_deg: float, window_deg: float = 10.0):
        target_rad = math.radians(target_angle_deg)
        half_window = math.radians(window_deg) / 2.0
        start_angle = target_rad - half_window
        end_angle = target_rad + half_window
        valid_values = []

        for i, d in enumerate(msg.ranges):
            angle = msg.angle_min + i * msg.angle_increment
            if start_angle <= angle <= end_angle and math.isfinite(d) and d > 0.0:
                valid_values.append(d)

        return min(valid_values) if valid_values else None

