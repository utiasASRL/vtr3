import os
import os.path as osp

from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch import LaunchDescription
from launch.conditions import LaunchConfigurationEquals, LaunchConfigurationNotEquals
from launch_ros.actions import Node


def generate_launch_description():
    # config directory
    config_dir = osp.join(os.getenv('VTRSRC'), 'config')
    # temp directory
    temp_dir = os.getenv('VTRTEMP')

    # For running an external/standalone controller (e.g. vtr_standalone_controllers)
    command_remap_target = PythonExpression([
        "'command_disabled' if '", LaunchConfiguration('disable_vtr_command'), "' == 'true' else 'command'"
    ])

    commonNodeArgs = {
        "package": 'vtr_navigation',
        "namespace": 'vtr',
        "executable": 'vtr_navigation',
        "output": 'screen',
        "remappings": [('command', command_remap_target)],
        #"prefix": 'xterm -e gdb -ex run --args',
        #"prefix": 'valgrind --tool=callgrind',
    }

    return LaunchDescription([
        DeclareLaunchArgument('data_dir', default_value='', description='directory to store graph, if blank use setup UI'),
        DeclareLaunchArgument('model_dir', default_value="", description='model directory (folder for PyTorch .pt models)'),
        DeclareLaunchArgument('start_new_graph', default_value='false', description='whether to start a new pose graph'),
        DeclareLaunchArgument('use_sim_time', default_value='false', description='use simulated time for playback'),
        DeclareLaunchArgument('planner', default_value='cbit', description='use no planner. Publish zero'),
        DeclareLaunchArgument('base_params', description='base parameter file (sensor, robot specific)'),
        DeclareLaunchArgument('override_params', default_value='', description='scenario specific parameter overrides'),
        DeclareLaunchArgument('disable_vtr_command', default_value='false',
                              description='remap VTR\'s own command output to a dead topic instead of "command"'),
        Node(**commonNodeArgs,
            parameters=[
                PathJoinSubstitution((config_dir, LaunchConfiguration("base_params"))),
              {
                    "data_dir": LaunchConfiguration("data_dir"),
                    "model_dir": LaunchConfiguration("model_dir"),
                    "start_new_graph": LaunchConfiguration("start_new_graph"),
                    "use_sim_time": LaunchConfiguration("use_sim_time"),
                    "path_planning.type": LaunchConfiguration("planner"),
                    "path_planning.stationary.type": "stationary",
              },
                PathJoinSubstitution((config_dir, LaunchConfiguration("override_params")))
            ],
            condition=LaunchConfigurationNotEquals('data_dir', ''),
        ),
        Node(**commonNodeArgs,
            parameters=[
                PathJoinSubstitution((config_dir, LaunchConfiguration("base_params"))),
                PathJoinSubstitution((temp_dir, "setup_params.yaml")),
                {
                    "model_dir": LaunchConfiguration("model_dir"),
                    "start_new_graph": LaunchConfiguration("start_new_graph"),
                    "use_sim_time": LaunchConfiguration("use_sim_time"),
                    "path_planning.type": LaunchConfiguration("planner"),
                    "path_planning.stationary.type": "stationary",
                },
                PathJoinSubstitution((config_dir, LaunchConfiguration("override_params")))
            ],
            condition=LaunchConfigurationEquals('data_dir', '')
        ),
    ])
