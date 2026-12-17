"""Start sensors, pose estimation, wheel control and autonomous path tracking."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def share_file(package, folder, filename):
    return PathJoinSubstitution([FindPackageShare(package), folder, filename])


def include(package, filename, arguments=None, condition=None):
    # Child launch arguments must not overwrite another child's defaults.
    return GroupAction(scoped=True, actions=[IncludeLaunchDescription(
        PythonLaunchDescriptionSource(share_file(package, 'launch', filename)),
        launch_arguments=(arguments or {}).items(),
    )], condition=condition)


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('config_file', default_value=share_file(
            'path_control', 'config', 'path_control.yaml')),
        DeclareLaunchArgument('start_logger', default_value='true'),
        DeclareLaunchArgument('logger_config', default_value=share_file(
            'path_control', 'config', 'path_control_logger.yaml')),
        DeclareLaunchArgument('optitrack_center_config', default_value=share_file(
            'path_control', 'config', 'optitrack_center.yaml')),
        DeclareLaunchArgument('start_sensors', default_value='true',
                              description='Start UWB, ZED, heading and robot pose nodes.'),
        DeclareLaunchArgument('start_lidar', default_value=LaunchConfiguration('start_sensors'),
                              description='Start YDLIDAR driver, filtering, grouping and stop detection.'),
        DeclareLaunchArgument('start_obstacle_detection',
                              default_value=LaunchConfiguration('start_lidar'),
                              description='Start LiDAR proximity stop detection.'),
        DeclareLaunchArgument('start_obstacle_group',
                              default_value=LaunchConfiguration('start_lidar'),
                              description='Start LiDAR self filtering and obstacle grouping.'),
        DeclareLaunchArgument('lidar_filter_config', default_value=share_file(
            'lidar_self_filter', 'config', 'lidar_self_filter.yaml')),
        DeclareLaunchArgument('obstacle_stop_distance_m', default_value='0.10'),
        DeclareLaunchArgument('start_locomotion', default_value='true',
                              description='Start RPM conversion and Roboteq motor driver.'),
        DeclareLaunchArgument('start_power', default_value='true',
                              description='Start Jetson power telemetry.'),
        DeclareLaunchArgument('locomotion_config', default_value=share_file(
            'locomotion_core_rpm', 'config', 'locomotion_core_rpm.yaml')),
        DeclareLaunchArgument('robot_pose_config', default_value=share_file(
            'uwb_robot_pose_publisher', 'config', 'uwb_robot_pose_publisher.yaml')),
        include('zed_wrapper_data_hub', 'zed_data_hub.launch.py',
                condition=IfCondition(LaunchConfiguration('start_sensors'))),
        include('zed_heading_publisher', 'zed_heading_publisher.launch.py',
                condition=IfCondition(LaunchConfiguration('start_sensors'))),
        include('uwb_position_publisher', 'uwb_distance_publisher.launch.py',
                condition=IfCondition(LaunchConfiguration('start_sensors'))),
        include('uwb_robot_pose_publisher', 'uwb_robot_pose_publisher.launch.py',
                {'config_file': LaunchConfiguration('robot_pose_config')},
                IfCondition(LaunchConfiguration('start_sensors'))),
        include('ydlidar_ros2_driver', 'ydlidar_launch.py',
                condition=IfCondition(LaunchConfiguration('start_lidar'))),
        include('lidar_self_filter', 'lidar_self_filter.launch.py',
                {'config_file': LaunchConfiguration('lidar_filter_config')},
                IfCondition(LaunchConfiguration('start_obstacle_group'))),
        Node(package='lidar_obstacle_group', executable='obstacle_group',
             name='obstacle_group', output='screen',
             condition=IfCondition(LaunchConfiguration('start_obstacle_group'))),
        Node(package='lidar_obstacle_detector', executable='obstacle_detector',
             name='scan_subscriber', output='screen',
             parameters=[{'obstacle_stop_distance_m': ParameterValue(
                 LaunchConfiguration('obstacle_stop_distance_m'), value_type=float)}],
             condition=IfCondition(LaunchConfiguration('start_obstacle_detection'))),
        include('locomotion_core_rpm', 'wheel_control.launch.py',
                {'config': LaunchConfiguration('locomotion_config')},
                IfCondition(LaunchConfiguration('start_locomotion'))),
        include('jetson_power_publisher', 'jetson_power_publisher.launch.py',
                condition=IfCondition(LaunchConfiguration('start_power'))),
        Node(package='path_control', executable='optitrack_center',
             name='optitrack_center',
             parameters=[LaunchConfiguration('optitrack_center_config')],
             condition=IfCondition(LaunchConfiguration('start_logger')), output='screen'),
        Node(package='path_control', executable='path_control_logger',
             name='path_control_logger', parameters=[LaunchConfiguration('logger_config')],
             condition=IfCondition(LaunchConfiguration('start_logger')), output='screen'),
        Node(package='path_control', executable='path_control', name='path_control',
             parameters=[LaunchConfiguration('config_file')], output='screen'),
    ])
