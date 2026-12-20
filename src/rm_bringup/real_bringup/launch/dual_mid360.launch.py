"""Acquire two directly connected MID-360s without starting navigation or CAN."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = Path(get_package_share_directory('real_bringup')) / 'config'
    actions = []
    # Separate processes give each SDK instance its own discovery interface.
    for role, namespace, frame, xfer_format in [
        ('primary', '/', 'livox_frame', 1),  # FAST-LIO CustomMsg
        ('secondary', '/secondary', 'livox_secondary_frame', 0),  # PointCloud2
    ]:
        argument = role + '_config'
        actions.append(DeclareLaunchArgument(
            argument, default_value=str(config / f'mid360_{role}.json'),
            description=f'SDK2 JSON for the {role} network interface'))
        actions.append(Node(
            package='livox_ros_driver2',
            executable='livox_ros_driver2_node',
            name='mid360_' + role,
            namespace=namespace,
            output='screen',
            parameters=[{
                'user_config_path': LaunchConfiguration(argument),
                'frame_id': frame,
                'xfer_format': xfer_format,
                'multi_topic': 0,
                'publish_freq': 10.0,
            }],
        ))
    return LaunchDescription(actions)
