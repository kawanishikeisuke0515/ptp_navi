from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('config_file', default_value=PathJoinSubstitution([
            FindPackageShare('lidar_self_filter'), 'config', 'lidar_self_filter.yaml'])),
        DeclareLaunchArgument('input_topic', default_value='/scan'),
        DeclareLaunchArgument('output_topic', default_value='/scan_filtered'),
        Node(package='lidar_self_filter', executable='lidar_self_filter',
             name='lidar_self_filter', output='screen',
             parameters=[LaunchConfiguration('config_file')],
             remappings=[('scan', LaunchConfiguration('input_topic')),
                         ('scan_filtered', LaunchConfiguration('output_topic'))]),
    ])
