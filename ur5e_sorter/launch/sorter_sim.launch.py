"""UR5e + MoveIt in Gazebo with the sorting world (same as ur_sim_moveit, plus world_file)."""
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    world = PathJoinSubstitution(
        [FindPackageShare('ur5e_sorter'), 'worlds', 'sorting_world.sdf'])

    ur_control = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('ur_simulation_gz'), 'launch', 'ur_sim_control.launch.py'])),
        launch_arguments={
            'ur_type': 'ur5e',
            'world_file': world,
            'launch_rviz': 'false',
        }.items(),
    )

    ur_moveit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('ur_moveit_config'), 'launch', 'ur_moveit.launch.py'])),
        launch_arguments={
            'ur_type': 'ur5e',
            'use_sim_time': 'true',
            'launch_rviz': 'true',
        }.items(),
    )

    return LaunchDescription([ur_control, ur_moveit])