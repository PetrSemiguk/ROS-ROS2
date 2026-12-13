import os
import rclpy
from rclpy.node import Node
from moveit_msgs.msg import PlanningScene, CollisionObject, AttachedCollisionObject
from shape_msgs.msg import SolidPrimitive
from geometry_msgs.msg import Pose


def main():
    rclpy.init()
    node = Node('add_table')
    pub = node.create_publisher(PlanningScene, '/planning_scene', 10)

    box = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[0.4, 0.6, 0.2])
    pose = Pose()
    pose.position.x, pose.position.z = 0.5, 0.1
    pose.orientation.w = 1.0

    obj = CollisionObject(id='table', operation=CollisionObject.ADD)
    obj.header.frame_id = 'world'
    obj.primitives, obj.primitive_poses = [box], [pose]

    scene = PlanningScene(is_diff=True)
    scene.world.collision_objects = [obj]

    if os.environ.get('SORTER_GRIPPER') == '2f85':
        # Robotiq 2F-85 for MoveIt: a box hanging from the flange, so the planner keeps
        # the fingers out of the table. Bottom 0.15 m below tool0 (fingertips are at 0.156).
        g = Pose()
        g.position.z = 0.075
        g.orientation.w = 1.0
        grip = CollisionObject(id='gripper_2f85', operation=CollisionObject.ADD)
        grip.header.frame_id = 'tool0'
        grip.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[0.15, 0.07, 0.15])]
        grip.primitive_poses = [g]
        att = AttachedCollisionObject(link_name='tool0', object=grip,
                                      touch_links=['tool0', 'flange', 'wrist_3_link'])
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects = [att]

    while pub.get_subscription_count() == 0:   # wait for move_group
        rclpy.spin_once(node, timeout_sec=0.2)
    pub.publish(scene)
    rclpy.spin_once(node, timeout_sec=1.0)
    node.get_logger().info('Table added to planning scene'
                           + (' (+ 2F-85 gripper on tool0)' if os.environ.get('SORTER_GRIPPER') == '2f85' else ''))

    if os.environ.get('SORTER_SIM', 'gazebo') != 'gazebo':
        rclpy.shutdown()
        return
    import subprocess
    for c in ('red', 'green', 'blue'):
        subprocess.run(['gz', 'topic', '-t', f'/sorter/detach_{c}', '-m', 'gz.msgs.Empty', '-p', ''])
    node.get_logger().info('All cubes detached')

    rclpy.shutdown()