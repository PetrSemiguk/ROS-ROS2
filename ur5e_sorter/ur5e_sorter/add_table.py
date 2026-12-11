import rclpy
from rclpy.node import Node
from moveit_msgs.msg import PlanningScene, CollisionObject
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

    while pub.get_subscription_count() == 0:   # wait for move_group
        rclpy.spin_once(node, timeout_sec=0.2)
    pub.publish(scene)
    rclpy.spin_once(node, timeout_sec=1.0)
    node.get_logger().info('Table added to planning scene')

    import subprocess
    for c in ('red', 'green', 'blue'):
        subprocess.run(['gz', 'topic', '-t', f'/sorter/detach_{c}', '-m', 'gz.msgs.Empty', '-p', ''])
    node.get_logger().info('All cubes detached')

    rclpy.shutdown()