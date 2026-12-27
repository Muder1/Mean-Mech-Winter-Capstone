import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    Shutdown,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from roomscout_nodes.world_generator import generate_world


def _launch_setup(context):
    world_name = LaunchConfiguration('world').perform(context)
    seed = int(LaunchConfiguration('seed').perform(context))
    auto_exit = LaunchConfiguration('auto_exit').perform(context).lower() == 'true'

    desc_pkg = get_package_share_directory('roomscout_description')
    nav_pkg = get_package_share_directory('roomscout_nav')
    bringup_pkg = get_package_share_directory('roomscout_bringup')
    gz_pkg = get_package_share_directory('ros_gz_sim')
    slam_pkg = get_package_share_directory('slam_toolbox')

    sdf_path, gt_path, spawn = generate_world(world_name, seed)

    urdf_path = os.path.join(desc_pkg, 'urdf', 'roomscout_burger.urdf.xacro')
    bridge_cfg = os.path.join(bringup_pkg, 'config', 'bridge.yaml')
    rviz_cfg = os.path.join(bringup_pkg, 'rviz', 'roomscout.rviz')
    slam_cfg = os.path.join(nav_pkg, 'config', 'slam_params.yaml')
    nav2_cfg = os.path.join(nav_pkg, 'config', 'nav2_params.yaml')

    robot_description = ParameterValue(Command(['xacro ', urdf_path]), value_type=str)

    nav2_nodes = [
        Node(
            package='nav2_controller',
            executable='controller_server',
            name='controller_server',
            output='screen',
            parameters=[nav2_cfg],
            remappings=[('cmd_vel', '/cmd_vel_raw')],
        ),
        Node(
            package='nav2_planner',
            executable='planner_server',
            name='planner_server',
            output='screen',
            parameters=[nav2_cfg],
        ),
        Node(
            package='nav2_behaviors',
            executable='behavior_server',
            name='behavior_server',
            output='screen',
            parameters=[nav2_cfg],
            remappings=[('cmd_vel', '/cmd_vel_raw')],
        ),
        Node(
            package='nav2_bt_navigator',
            executable='bt_navigator',
            name='bt_navigator',
            output='screen',
            parameters=[nav2_cfg],
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_navigation',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'autostart': True,
                'node_names': [
                    'controller_server',
                    'planner_server',
                    'behavior_server',
                    'bt_navigator',
                ],
            }],
        ),
    ]

    mission_node = Node(
        package='roomscout_nodes',
        executable='mission_node',
        name='mission_node',
        parameters=[{
            'use_sim_time': True,
            'world_name': world_name,
            'seed': seed,
            'map_output_dir': '/ros2_ws/maps',
            'auto_exit': auto_exit,
        }],
        output='screen',
    )

    autonomy_nodes = [
        Node(
            package='roomscout_nodes',
            executable='explorer_node',
            name='explorer_node',
            parameters=[{'use_sim_time': True}],
            output='screen',
        ),
        mission_node,
    ]

    return [
        AppendEnvironmentVariable(
            name='GZ_SIM_RESOURCE_PATH',
            value='/opt/ros/jazzy/share',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(gz_pkg, 'launch', 'gz_sim.launch.py')
            ),
            launch_arguments={'gz_args': f'-r {sdf_path}'}.items(),
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{
                'robot_description': robot_description,
                'use_sim_time': True,
            }],
            output='screen',
        ),
        Node(
            package='ros_gz_sim',
            executable='create',
            arguments=[
                '-name', 'roomscout_burger',
                '-topic', 'robot_description',
                '-x', str(spawn[0]), '-y', str(spawn[1]), '-z', '0.02',
                '-Y', str(spawn[2]),
            ],
            output='screen',
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            parameters=[{'config_file': bridge_cfg}],
            output='screen',
        ),
        Node(
            package='roomscout_nodes',
            executable='safety_node',
            name='safety_node',
            parameters=[{'use_sim_time': True}],
            output='screen',
        ),
        Node(
            package='roomscout_nodes',
            executable='clearance_logger',
            name='clearance_logger',
            parameters=[{
                'use_sim_time': True,
                'gt_manifest': gt_path,
                'output_dir': '/ros2_ws/logs',
            }],
            output='screen',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(slam_pkg, 'launch', 'online_async_launch.py')
            ),
            launch_arguments={
                'slam_params_file': slam_cfg,
                'use_sim_time': 'true',
            }.items(),
        ),
        TimerAction(period=4.0, actions=nav2_nodes),
        TimerAction(period=8.0, actions=autonomy_nodes),
        RegisterEventHandler(
            OnProcessExit(
                target_action=mission_node,
                on_exit=[Shutdown(reason='Mission complete and map saved')],
            )
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', rviz_cfg],
            parameters=[{'use_sim_time': True}],
            output='screen',
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='living_room'),
        DeclareLaunchArgument('seed', default_value='42'),
        DeclareLaunchArgument('auto_exit', default_value='true'),
        OpaqueFunction(function=_launch_setup),
    ])