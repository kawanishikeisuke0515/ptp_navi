"""Start the existing controller stack and the route sequencer."""
import yaml

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def share(package, folder, filename):
    return PathJoinSubstitution([FindPackageShare(package), folder, filename])


def sequencer(context):
    # Use the same frame and Action name as the controller, including custom YAML.
    path = LaunchConfiguration('config_file').perform(context)
    with open(path, encoding='utf-8') as stream:
        params = yaml.safe_load(stream)['path_control']['ros__parameters']
    return [Node(
        package='path_sequencer', executable='path_sequencer', output='screen',
        parameters=[{'route_file': LaunchConfiguration('route_file'),
                     'world_frame_id': params.get('world_frame_id', 'world'),
                     'action_name': params.get('action_name', '/path_control/execute')}],
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('route_file', default_value=share(
            'path_sequencer', 'config', 'path_sequencer.yaml')),
        DeclareLaunchArgument('config_file', default_value=share(
            'path_control', 'config', 'path_control.yaml')),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(share(
            'path_control', 'launch', 'path_control.launch.py'))),
        OpaqueFunction(function=sequencer),
    ])
