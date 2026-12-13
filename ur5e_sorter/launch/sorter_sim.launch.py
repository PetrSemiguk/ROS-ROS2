"""One command: simulator + sorting world + UR5e + MoveIt + camera + detector + table + panel.

    ros2 launch ur5e_sorter sorter_sim.launch.py              # Gazebo (default, as before)
    ros2 launch ur5e_sorter sorter_sim.launch.py sim:=mujoco  # MuJoCo, Robotiq 2F-85 (real grasp)
    ros2 launch ur5e_sorter sorter_sim.launch.py sim:=mujoco gripper:=magnet  # MuJoCo, old magnet
    ros2 launch ur5e_sorter sorter_sim.launch.py sim:=mujoco conveyor:=true   # MuJoCo, moving belt + feeder
"""
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            SetEnvironmentVariable)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def gazebo_sim():
    """Gazebo with our world + robot + controllers, and the camera bridge."""
    world = PathJoinSubstitution(
        [FindPackageShare('ur5e_sorter'), 'worlds', 'sorting_world.sdf'])
    ur_control = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('ur_simulation_gz'), 'launch', 'ur_sim_control.launch.py'])),
        launch_arguments={'ur_type': 'ur5e', 'world_file': world,
                          'description_file': PathJoinSubstitution(
                              [FindPackageShare('ur5e_sorter'), 'urdf', 'ur5e_sorter.urdf.xacro']),
                          'launch_rviz': 'false'}.items())
    # camera image Gazebo -> ROS
    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', name='camera_bridge',
        arguments=['/camera/image@sensor_msgs/msg/Image[gz.msgs.Image'],
        output='screen')
    return [ur_control, bridge]


def mujoco_sim(gripper, conveyor):
    """MuJoCo with the same world, robot and controllers; camera and magnet are MuJoCo plugins."""
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('ur5e_mujoco'), 'launch', 'ur5e_mujoco_control.launch.py'])),
        launch_arguments={'gripper': gripper, 'conveyor': conveyor}.items())]


def launch_setup(context):
    sim = LaunchConfiguration('sim').perform(context)
    if sim not in ('gazebo', 'mujoco'):
        raise RuntimeError(f"sim must be 'gazebo' or 'mujoco', got '{sim}'")
    gripper = LaunchConfiguration('gripper').perform(context) or \
        ('2f85' if sim == 'mujoco' else 'magnet')
    if gripper not in ('2f85', 'magnet') or (sim == 'gazebo' and gripper != 'magnet'):
        raise RuntimeError(f"gripper must be '2f85' or 'magnet' (Gazebo: only 'magnet'), got '{gripper}'")
    conveyor = LaunchConfiguration('conveyor').perform(context).lower()
    if conveyor not in ('true', 'false') or (conveyor == 'true' and (sim, gripper) != ('mujoco', '2f85')):
        raise RuntimeError(f"conveyor:=true needs sim:=mujoco with the 2f85 gripper, got conveyor '{conveyor}'")
    sim_actions = mujoco_sim(gripper, conveyor) if sim == 'mujoco' else gazebo_sim()

    # MoveIt + RViz: identical for both simulators
    moveit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('ur_moveit_config'), 'launch', 'ur_moveit.launch.py'])),
        launch_arguments={'ur_type': 'ur5e', 'use_sim_time': 'true',
                          'launch_rviz': 'true'}.items())

    detector = Node(package='ur5e_sorter', executable='cube_detector', output='screen')
    # waits for move_group by itself, then adds the table and exits
    table = Node(package='ur5e_sorter', executable='add_table', output='screen')
    panel = Node(package='ur5e_sorter', executable='panel', output='screen')
    # pick_cube / sort_all (started from the panel) read this to pick the magnet backend
    env = [SetEnvironmentVariable('SORTER_SIM', sim), SetEnvironmentVariable('SORTER_GRIPPER', gripper),
           SetEnvironmentVariable('SORTER_CONVEYOR', conveyor)]
    return [*env, *sim_actions, moveit, detector, table, panel]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='gazebo',
                              description="Simulator: 'gazebo' or 'mujoco'"),
        DeclareLaunchArgument('gripper', default_value='',
                              description="'2f85' or 'magnet'; empty = 2f85 in MuJoCo, magnet in Gazebo"),
        DeclareLaunchArgument('conveyor', default_value='false',
                              description='true: moving belt, cubes fed one by one (MuJoCo + 2f85)'),
        OpaqueFunction(function=launch_setup),
    ])
