import rclpy
import math
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from rcl_interfaces.msg import ParameterDescriptor

class ScanSubscriber(Node):
    def __init__(self):
        super().__init__('scan_subscriber')

        self.subscription = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            qos_profile_sensor_data,
        )
        self.obstacle_publisher = self.create_publisher(
            Bool,
            '/lidar/obstacle_detected',
            10,
        )
        self.declare_parameter('obstacle_stop_distance_m', 0.10,
                               ParameterDescriptor(read_only=True))
        self.stop_distance = self.get_parameter('obstacle_stop_distance_m').value
        if isinstance(self.stop_distance, bool) or not math.isfinite(self.stop_distance) or self.stop_distance <= 0:
            raise ValueError('obstacle_stop_distance_m must be finite and positive')
        self.get_logger().info('waitng /scan')

    def scan_callback(self, msg):
        detected = any(
            math.isfinite(distance) and distance > 0.0
            and (distance <= self.stop_distance or
                 math.isclose(distance, self.stop_distance, rel_tol=1e-7))
            and msg.range_min <= distance <= msg.range_max
            for distance in msg.ranges
        )
        self.obstacle_publisher.publish(Bool(data=detected))


def main(args=None):
    rclpy.init(args=args)
    node = ScanSubscriber()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
