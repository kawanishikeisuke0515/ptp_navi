"""ROS 2 interface for the body reflection filter."""
from dataclasses import fields

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from lidar_self_filter.filter import FilterConfig, filter_scan


class LidarSelfFilter(Node):
    def __init__(self):
        super().__init__('lidar_self_filter')
        try:
            defaults = FilterConfig()
            values = {}
            for field in fields(defaults):
                values[field.name] = self.declare_parameter(
                    field.name, getattr(defaults, field.name),
                    ParameterDescriptor(read_only=True)).value
            self.config = FilterConfig(**values)
            input_topic = self.resolve_topic_name('scan')
            output_topic = self.resolve_topic_name('scan_filtered')
            if input_topic == output_topic:
                raise ValueError('Input and output topics must differ')
            self.publisher = self.create_publisher(
                LaserScan, 'scan_filtered', qos_profile_sensor_data)
            self.subscription = self.create_subscription(
                LaserScan, 'scan', self.scan_callback, qos_profile_sensor_data)
            self.get_logger().info(f'Filtering {input_topic} -> {output_topic}')
        except Exception:
            self.destroy_node()
            raise

    def scan_callback(self, scan):
        try:
            output = filter_scan(scan, self.config)
        except ValueError as error:
            self.get_logger().warning(
                f'Dropping invalid scan: {error}', throttle_duration_sec=5.0)
            return
        self.publisher.publish(output)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = LidarSelfFilter()
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
