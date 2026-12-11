"""One command: Gazebo + sorting world + UR5e + MoveIt + camera bridge + detector + table."""
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    world = PathJoinSubstitution(
        [FindPackageShare('ur5e_sorter'), 'worlds', 'sorting_world.sdf'])

    # Gazebo with our world + robot + controllers
    ur_control = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('ur_simulation_gz'), 'launch', 'ur_sim_control.launch.py'])),
        launch_arguments={'ur_type': 'ur5e', 'world_file': world,
                    'description_file': PathJoinSubstitution(
                        [FindPackageShare('ur5e_sorter'), 'urdf', 'ur5e_sorter.urdf.xacro']),
                    'launch_rviz': 'false'}.items())

    # MoveIt + RViz
    moveit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('ur_moveit_config'), 'launch', 'ur_moveit.launch.py'])),
        launch_arguments={'ur_type': 'ur5e', 'use_sim_time': 'true',
                          'launch_rviz': 'true'}.items())

    # camera image Gazebo -> ROS
    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', name='camera_bridge',
        arguments=['/camera/image@sensor_msgs/msg/Image[gz.msgs.Image'],
        output='screen')

    detector = Node(package='ur5e_sorter', executable='cube_detector', output='screen')

    # waits for move_group by itself, then adds the table and exits
    table = Node(package='ur5e_sorter', executable='add_table', output='screen')
    panel = Node(package='ur5e_sorter', executable='panel', output='screen')
    return LaunchDescription([ur_control, moveit, bridge, detector, table, panel])