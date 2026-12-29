import math

from .lidar_ros import rclpy

try:
    if rclpy is None:
        raise ImportError
    from rclpy.node import Node
    from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
    from sensor_msgs.msg import LaserScan
except ImportError:
    Node = None
    QoSDurabilityPolicy = None
    QoSProfile = None
    QoSReliabilityPolicy = None
    LaserScan = None


class LidarListener(Node if Node is not None else object):
    def __init__(self):
        if rclpy is None or Node is None:
            raise RuntimeError("ROS2 rclpy 不可用，无法启动 LidarListener")

        super().__init__("lidar_listener")

        qos_profile = QoSProfile(depth=10)
        qos_profile.reliability = QoSReliabilityPolicy.BEST_EFFORT
        qos_profile.durability = QoSDurabilityPolicy.VOLATILE

        self.subscription = self.create_subscription(
            LaserScan,
            "/scan",
            self.listener_callback,
            qos_profile,
        )
        self.subscription

    def get_distance_by_angle(self, msg, target_angle_deg: float, window_deg: float = 10.0):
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

    def format_distance(self, d):
        return f"{d:.2f}" if d is not None else "N/A"

    def listener_callback(self, msg):
        front = self.get_distance_by_angle(msg, 0)
        left = self.get_distance_by_angle(msg, 90)
        right = self.get_distance_by_angle(msg, -90)
        back = self.get_distance_by_angle(msg, 180)

        self.get_logger().info(
            f"前: {self.format_distance(front)} m | "
            f"左: {self.format_distance(left)} m | "
            f"右: {self.format_distance(right)} m | "
            f"后: {self.format_distance(back)} m"
        )


def main(args=None):
    if rclpy is None:
        raise RuntimeError("ROS2 rclpy 不可用，无法启动雷达监听")

    rclpy.init(args=args)
    node = LidarListener()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

