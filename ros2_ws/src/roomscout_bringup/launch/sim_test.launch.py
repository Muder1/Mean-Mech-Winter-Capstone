import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    desc_pkg = get_package_share_directory('roomscout_description')
    worlds_pkg = get_package_share_directory('roomscout_worlds')
    bringup_pkg = get_package_share_directory('roomscout_bringup')
    gz_pkg = get_package_share_directory('ros_gz_sim')

    urdf_path = os.path.join(desc_pkg, 'urdf', 'roomscout_burger.urdf.xacro')
    world_path = os.path.join(worlds_pkg, 'worlds', 'test_room.sdf')
    bridge_cfg = os.path.join(bringup_pkg, 'config', 'bridge.yaml')
    rviz_cfg = os.path.join(bringup_pkg, 'rviz', 'roomscout.rviz')

    robot_description = ParameterValue(Command(['xacro ', urdf_path]), value_type=str)

    return LaunchDescription([
        # Allow Gazebo Harmonic to resolve package://turtlebot3_description meshes
        AppendEnvironmentVariable(
            name='GZ_SIM_RESOURCE_PATH',
            value='/opt/ros/jazzy/share',
        ),

        # Launch Gazebo Harmonic unpaused (-r) with test_room.sdf
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(gz_pkg, 'launch', 'gz_sim.launch.py')
            ),
            launch_arguments={'gz_args': f'-r {world_path}'}.items(),
        ),

        # Publish robot_description and static/joint TFs
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{
                'robot_description': robot_description,
                'use_sim_time': True,
            }],
            output='screen',
        ),

        # Spawn the rover into Gazebo from /robot_description
        Node(
            package='ros_gz_sim',
            executable='create',
            arguments=[
                '-name', 'roomscout_burger',
                '-topic', 'robot_description',
                '-x', '0.0', '-y', '0.0', '-z', '0.02',
            ],
            output='screen',
        ),

        # Bridge Gazebo topics <-> ROS 2 topics
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            parameters=[{'config_file': bridge_cfg}],
            output='screen',
        ),

        # Open RViz2 with saved config
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', rviz_cfg],
            parameters=[{'use_sim_time': True}],
            output='screen',
        ),
    ])