import launch
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    defaults = {'backend': 'real', 'use_sim_time': 'false', 'linear_limit': '1.0',
                'spin_enabled': 'true', 'spin_speed': '1.0', 'spin_duration': '10.0',
                'spin_continuous': 'false', 'spin_while_moving': 'false'}
    declared = [launch.actions.DeclareLaunchArgument('backend', default_value='real', choices=['real', 'sim'])] + [
        launch.actions.DeclareLaunchArgument(k, default_value=v) for k,v in defaults.items() if k != 'backend']
    simulated = PythonExpression(["'", LaunchConfiguration('backend'), "' == 'sim'"])
    parameters = {
        'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
        'dry_run': ParameterValue(simulated, value_type=bool),
        'allow_rotation': True, 'require_spin_permission': True,
        'spin_enabled': ParameterValue(LaunchConfiguration('spin_enabled'), value_type=bool),
        'spin_continuous': ParameterValue(LaunchConfiguration('spin_continuous'), value_type=bool),
        'cmd_vel_timeout': .25,
        'linear_limit': ParameterValue(LaunchConfiguration('linear_limit'), value_type=float),
        'spin_speed': ParameterValue(LaunchConfiguration('spin_speed'), value_type=float),
        'spin_duration': ParameterValue(LaunchConfiguration('spin_duration'), value_type=float),
        'spin_while_moving': ParameterValue(LaunchConfiguration('spin_while_moving'), value_type=bool),
    }
    arbiter = Node(package='can_twist', executable='can_twist_node', name='can_twist_node',
                   output='screen', parameters=[parameters])
    bridge = Node(package='real_bringup', executable='sim_can_bridge.py', name='sim_can_bridge',
                  output='screen', condition=launch.conditions.IfCondition(simulated),
                  parameters=[{'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}])
    return launch.LaunchDescription(declared + [arbiter, bridge])
