import os

import launch
from ament_index_python.packages import get_package_share_directory
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch.substitutions import IfElseSubstitution, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """Start the real Mid-360, 3D relocalization and Nav2 stack."""
    bringup_path = get_package_share_directory('real_bringup')
    nav_path = get_package_share_directory('rm_bnrobot_nav')
    sim_path = get_package_share_directory('rm_bnrobot_sim')
    livox_path = get_package_share_directory('livox_ros_driver2')

    declare_map = launch.actions.DeclareLaunchArgument(
        'map', default_value=os.path.join(nav_path, 'maps', 'room.yaml'),
        description='2D occupancy map aligned with the 3D PCD map')
    declare_pcd_map = launch.actions.DeclareLaunchArgument(
        'pcd_map',
        # room.yaml and simmap_normal.pcd share custom_room world coordinates.
        default_value=os.path.join(nav_path, 'maps', 'pcd', 'simmap_normal.pcd'),
        description='PCD map used by the 3D ICP localizer')
    declare_use_rviz = launch.actions.DeclareLaunchArgument(
        'use_rviz', default_value='true')

    def start_driver(dual):
        return IfCondition(PythonExpression([
            "'", LaunchConfiguration('start_lidar'), "'.lower() == 'true' and '",
            LaunchConfiguration('dual_lidar'), "' == '", dual, "'"]))

    dual_livox = launch.actions.IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup_path, 'launch', 'dual_mid360.launch.py')),
        condition=start_driver('true'))
    livox = launch.actions.IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(livox_path, 'launch_ROS2', 'msg_MID360_launch.py')),
        condition=start_driver('false'))

    navigation = launch.actions.IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_path, 'launch', 'real_nav_3d.launch.py')),
        launch_arguments={
            'dual_lidar': LaunchConfiguration('dual_lidar'),
            'map': LaunchConfiguration('map'),
            'pcd_map': LaunchConfiguration('pcd_map'),
            'use_rviz': LaunchConfiguration('use_rviz'),
            'use_nav_plan': LaunchConfiguration('use_nav_plan'),
            'model': LaunchConfiguration('model'),
            'lio_config': LaunchConfiguration('lio_config'),
            'flat_ground_constraint': LaunchConfiguration('flat_ground_constraint'),
            'param_file': LaunchConfiguration('param_file'),
            'fast_avoidance': LaunchConfiguration('fast_avoidance'),
            'rviz_config_file': LaunchConfiguration('rviz_config_file'),
            'navigation_mode': LaunchConfiguration('navigation_mode'),
            'pgo_params_file': LaunchConfiguration('pgo_params_file'),
            'localizer_backend': LaunchConfiguration('localizer_backend'),
            'localizer_accumulation_seconds': LaunchConfiguration('localizer_accumulation_seconds'),
            'slam_params_file': LaunchConfiguration('slam_params_file'),
            'exploration_params_file': LaunchConfiguration('exploration_params_file'),
            'use_ui': LaunchConfiguration('use_ui'),
            'ui_start_empty': LaunchConfiguration('ui_start_empty'),
            'patrol_file': LaunchConfiguration('patrol_file'),
            'patrol_mode': LaunchConfiguration('patrol_mode'),
            'initial_pose_x': LaunchConfiguration('initial_pose_x'),
            'initial_pose_y': LaunchConfiguration('initial_pose_y'),
            'initial_pose_yaw': LaunchConfiguration('initial_pose_yaw'),
            'nav_linear_velocity_scale': LaunchConfiguration('nav_linear_velocity_scale'),
            'continuous_spin_enabled': IfElseSubstitution(
                LaunchConfiguration('spin_enabled'), LaunchConfiguration('spin_continuous'), 'false'),
        }.items(),
    )

    can_twist = launch.actions.IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup_path, 'launch', 'motion_arbiter.launch.py')),
        launch_arguments={'backend': 'real', 'use_sim_time': 'false',
                          'linear_limit': LaunchConfiguration('can_linear_limit'),
                          'spin_enabled': LaunchConfiguration('spin_enabled'),
                          'spin_continuous': LaunchConfiguration('spin_continuous'),
                          'spin_speed': LaunchConfiguration('spin_speed'),
                          'spin_duration': LaunchConfiguration('spin_duration'),
                          'spin_while_moving': LaunchConfiguration('spin_while_moving')}.items())
    return launch.LaunchDescription([
        launch.actions.DeclareLaunchArgument('start_lidar', default_value='true'),
        launch.actions.DeclareLaunchArgument('use_nav_plan', default_value='true'),
        launch.actions.DeclareLaunchArgument('model', default_value=os.path.join(sim_path, 'urdf', 'bngu_sentinel', 'bnbot_real.xacro')),
        launch.actions.DeclareLaunchArgument('lio_config', default_value=os.path.join(get_package_share_directory('fastlio2'), 'config', 'lio.yaml')),
        launch.actions.DeclareLaunchArgument('flat_ground_constraint', default_value='false'),
        launch.actions.DeclareLaunchArgument('param_file', default_value=os.path.join(bringup_path, 'config', 'real_nav2_params_3d.yaml')),
        launch.actions.DeclareLaunchArgument('rviz_config_file', default_value=os.path.join(bringup_path, 'rviz', 'nav_final.rviz')),
        launch.actions.DeclareLaunchArgument('navigation_mode', default_value='prior', choices=['prior', 'explore']),
        launch.actions.DeclareLaunchArgument('localizer_backend', default_value='gicp', choices=['gicp', 'icp']),
        launch.actions.DeclareLaunchArgument('localizer_accumulation_seconds', default_value='0.5'),
        launch.actions.DeclareLaunchArgument('slam_params_file', default_value=os.path.join(bringup_path, 'config', 'exploration_slam.yaml')),
        launch.actions.DeclareLaunchArgument('pgo_params_file', default_value=os.path.join(bringup_path, 'config', 'exploration_pgo.yaml')),
        launch.actions.DeclareLaunchArgument('exploration_params_file', default_value=os.path.join(bringup_path, 'config', 'exploration.yaml')),
        launch.actions.DeclareLaunchArgument('use_ui', default_value='false'),
        launch.actions.DeclareLaunchArgument('ui_start_empty', default_value='false'),
        launch.actions.DeclareLaunchArgument('patrol_mode', default_value='formal', choices=['formal', 'test']),
        launch.actions.DeclareLaunchArgument('patrol_file', default_value=PathJoinSubstitution([get_package_share_directory('nav_plan'), 'config', 'patrol', PythonExpression(["'custom_room_test.yaml' if '", LaunchConfiguration('patrol_mode'), "' == 'test' else 'custom_room.yaml'"])])),
        launch.actions.DeclareLaunchArgument('spin_enabled', default_value='true'),
        launch.actions.DeclareLaunchArgument('spin_continuous', default_value='false',
                                             description='Request automatic yaw while idle or translating, when permitted'),
        launch.actions.DeclareLaunchArgument('spin_speed', default_value=IfElseSubstitution(
            LaunchConfiguration('spin_continuous'), '10.0', '1.0')),
        launch.actions.DeclareLaunchArgument('spin_duration', default_value='10.0'),
        launch.actions.DeclareLaunchArgument('spin_while_moving', default_value='false'),
        launch.actions.DeclareLaunchArgument('nav_linear_velocity_scale', default_value='1.0'),
        launch.actions.DeclareLaunchArgument('can_linear_limit', default_value='1.0'),
        launch.actions.DeclareLaunchArgument('initial_pose_x', default_value='-1.96'),
        launch.actions.DeclareLaunchArgument('initial_pose_y', default_value='-1.85'),
        launch.actions.DeclareLaunchArgument('initial_pose_yaw', default_value='0.0'),
        declare_map,
        declare_pcd_map,
        declare_use_rviz,
        launch.actions.DeclareLaunchArgument('fast_avoidance', default_value='false', choices=['true', 'false'],
                                             description='Use the fast Omni MPPI detour profile'),
        launch.actions.DeclareLaunchArgument('dual_lidar', default_value='false', choices=['true', 'false']),
        livox,
        dual_livox,
        launch.actions.TimerAction(period=3.0, actions=[navigation]),
        launch.actions.TimerAction(period=25.0, actions=[can_twist]),
    ])
