import sys
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, PositionConstraint, OrientationConstraint
from shape_msgs.msg import SolidPrimitive
from geometry_msgs.msg import Pose


class MoveToPose(Node):
    def __init__(self):
        super().__init__('move_to_pose')
        # action client: sends goals to the running MoveIt (move_group)
        self.client = ActionClient(self, MoveGroup, 'move_action')

    def go(self, x, y, z):
        goal = MoveGroup.Goal()
        req = goal.request
        req.group_name = 'ur_manipulator'
        req.num_planning_attempts = 10
        req.allowed_planning_time = 5.0
        req.max_velocity_scaling_factor = 0.2
        req.max_acceleration_scaling_factor = 0.2

        # where: tool0 must be inside a 1 cm sphere around (x, y, z)
        target = Pose()
        target.position.x, target.position.y, target.position.z = x, y, z
        pc = PositionConstraint()
        pc.header.frame_id = 'base_link'
        pc.link_name = 'tool0'
        pc.constraint_region.primitives = [
            SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[0.01])]
        pc.constraint_region.primitive_poses = [target]
        pc.weight = 1.0

        # how: tool0 points straight down
        oc = OrientationConstraint()
        oc.header.frame_id = 'base_link'
        oc.link_name = 'tool0'
        oc.orientation.x, oc.orientation.y, oc.orientation.z, oc.orientation.w = 1.0, 0.0, 0.0, 0.0
        oc.absolute_x_axis_tolerance = 0.05
        oc.absolute_y_axis_tolerance = 0.05
        oc.absolute_z_axis_tolerance = 0.05
        oc.weight = 1.0

        req.goal_constraints = [Constraints(
            position_constraints=[pc], orientation_constraints=[oc])]
        goal.planning_options.plan_only = False  # plan AND execute

        self.get_logger().info('Waiting for MoveIt...')
        self.client.wait_for_server()
        self.get_logger().info(f'Moving to x={x} y={y} z={z}')
        send = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send)
        handle = send.result()
        if not handle.accepted:
            self.get_logger().error('Goal rejected')
            return False
        result = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result)
        code = result.result().result.error_code.val
        if code == 1:
            self.get_logger().info('Done!')
        else:
            self.get_logger().error(f'Failed, MoveIt error code {code}')
        return code == 1


def main():
    rclpy.init()
    node = MoveToPose()
    args = [float(a) for a in sys.argv[1:4]] or [0.4, 0.2, 0.4]
    node.go(*args)
    node.destroy_node()
    rclpy.shutdown()