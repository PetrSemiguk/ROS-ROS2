"""UR5e in the MuJoCo sorting cell with the same ros2_control controllers as in Gazebo.

    ros2 launch ur5e_mujoco ur5e_mujoco_control.launch.py
    ros2 launch ur5e_mujoco ur5e_mujoco_control.launch.py launch_rviz:=true headless:=true
    ros2 launch ur5e_mujoco ur5e_mujoco_control.launch.py gripper:=magnet   # old magnet mode
    ros2 launch ur5e_mujoco ur5e_mujoco_control.launch.py conveyor:=true    # moving belt + feeder
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import PythonExpression
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile, ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare('ur5e_mujoco')
    headless = LaunchConfiguration('headless')
    launch_rviz = LaunchConfiguration('launch_rviz')
    initial_controller = LaunchConfiguration('initial_joint_controller')
    gripper = LaunchConfiguration('gripper')
    conveyor = LaunchConfiguration('conveyor')

    robot_description = {'robot_description': ParameterValue(Command([
        PathJoinSubstitution([FindExecutable(name='xacro')]), ' ',
        PathJoinSubstitution([pkg, 'urdf', 'ur5e_mujoco.urdf.xacro']),
        ' headless:=', headless,
        ' gripper:=', gripper,
    ]), value_type=str)}
    controllers = PathJoinSubstitution([pkg, 'config', 'ur_controllers.yaml'])
    plugins = PathJoinSubstitution([pkg, 'config', 'mujoco_plugins.yaml'])
    conveyor_cfg = PathJoinSubstitution([pkg, 'config', 'conveyor.yaml'])

    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               output='both', parameters=[robot_description, {'use_sim_time': True}])

    # MuJoCo + controller_manager in one process (replaces Gazebo + gz_ros2_control)
    sim = Node(package='mujoco_ros2_control', executable='ros2_control_node',
               emulate_tty=True, output='both',
               parameters=[{'use_sim_time': True}, ParameterFile(controllers), ParameterFile(plugins),
                           ParameterFile(conveyor_cfg),
                           # the conveyor plugin is always loaded, but only runs with conveyor:=true
                           {'mujoco_plugins.sorter_conveyor.autostart':
                            ParameterValue(conveyor, value_type=bool)}],
               on_exit=Shutdown())

    spawners = [
        Node(package='controller_manager', executable='spawner', output='screen',
             arguments=[name, '--param-file', controllers])
        for name in ['joint_state_broadcaster', initial_controller]
    ]
    spawners.append(Node(
        package='controller_manager', executable='spawner', output='screen',
        arguments=['gripper_controller', '--param-file', controllers],
        condition=IfCondition(PythonExpression(["'", gripper, "' == '2f85'"]))))

    rviz = Node(package='rviz2', executable='rviz2', output='log',
                arguments=['-d', PathJoinSubstitution(
                    [FindPackageShare('ur_description'), 'rviz', 'view_robot.rviz'])],
                parameters=[{'use_sim_time': True}],
                condition=IfCondition(launch_rviz))

    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('gripper', default_value='2f85',
                              description="'2f85' (Robotiq, real grasp) or 'magnet'"),
        DeclareLaunchArgument('launch_rviz', default_value='false'),
        DeclareLaunchArgument('conveyor', default_value='false',
                              description='true: moving belt, cubes are fed one by one'),
        DeclareLaunchArgument('initial_joint_controller', default_value='joint_trajectory_controller'),
        rsp, sim, *spawners, rviz,
    ])
