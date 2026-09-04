import os
import os.path as osp

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    pkg_config_dir = osp.join(
        os.getenv('VTRSRC', ''),
        'main/src/vtr_standalone_controllers/config')

    return LaunchDescription([
        DeclareLaunchArgument(
            'namespace', default_value='',
            description='namespace to launch the controller node in'),
        DeclareLaunchArgument(
            'params', default_value='base_controller.yaml',
            description='controller parameter file, relative to the '
                        'package config dir unless an absolute path is given'),
        DeclareLaunchArgument(
            'log_level', default_value='info',
            description='rclpy logger severity for this node (debug/info/warn/error/fatal) -- '
                        'the per-cycle controller diagnostics (ref/cur/errors, GP disturbance, '
                        'training-row buffering) are logged at debug and are otherwise suppressed'),
        Node(
            package='vtr_standalone_controllers',
            namespace=LaunchConfiguration('namespace'),
            # CMakeLists.txt glob-installs each script under its own filename
            # (ament_cmake, not ament_python -- setup.py's console_scripts
            # entry point is not used to build this package).
            executable='standalone_controller_node.py',
            name='standalone_controller',
            output='screen',
            arguments=['--ros-args', '--log-level', LaunchConfiguration('log_level')],
            parameters=[
                PathJoinSubstitution([pkg_config_dir, LaunchConfiguration('params')]),
            ],
        ),
    ])
