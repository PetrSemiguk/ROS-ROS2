import json
import subprocess
import sys
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, PositionConstraint, OrientationConstraint, MoveItErrorCodes
from shape_msgs.msg import SolidPrimitive
import time
from moveit_msgs.srv import GetCartesianPath
from moveit_msgs.action import ExecuteTrajectory

HOVER_Z, LOW_Z, DROP_Z = 0.40, 0.30, 0.30
HOME = (0.3, 0.0, 0.5)
BINS = {'red': (0.0, -0.5), 'green': (-0.45, 0.0), 'blue': (0.0, 0.5)}
VIA = {'green': (0.0, 0.45)}   # side waypoint for bins behind the robot
SPEED = 1.0                    # 0..1, share of max joint velocity/acceleration


class Picker(Node):
    def __init__(self):
        super().__init__('pick_cube')
        self.client = ActionClient(self, MoveGroup, 'move_action')
        self.cart_srv = self.create_client(GetCartesianPath, 'compute_cartesian_path')
        self.exec_client = ActionClient(self, ExecuteTrajectory, 'execute_trajectory')
        self.cubes = []
        self.create_subscription(String, '/cubes', self.on_cubes, 10)

    def on_cubes(self, msg):
        self.cubes = json.loads(msg.data)

    def goal(self, x, y, z):
        """Flange (tool0) at (x, y, z), pointing straight down."""
        pose = PoseStamped()
        pose.header.frame_id = 'base_link'
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = x, y, z
        pose.pose.orientation.x, pose.pose.orientation.w = 1.0, 0.0   # 180 deg about X

        pos = PositionConstraint(header=pose.header, link_name='tool0', weight=1.0)
        pos.constraint_region.primitives = [SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[0.005])]
        pos.constraint_region.primitive_poses = [pose.pose]
        ori = OrientationConstraint(header=pose.header, link_name='tool0', weight=1.0,
                                    orientation=pose.pose.orientation,
                                    absolute_x_axis_tolerance=0.05,
                                    absolute_y_axis_tolerance=0.05,
                                    absolute_z_axis_tolerance=0.1)  # any rotation around the flange

        g = MoveGroup.Goal()
        r = g.request
        r.group_name = 'ur_manipulator'
        r.num_planning_attempts = 10
        r.allowed_planning_time = 5.0
        r.max_velocity_scaling_factor = SPEED
        r.max_acceleration_scaling_factor = SPEED
        r.goal_constraints = [Constraints(position_constraints=[pos], orientation_constraints=[ori])]
        g.planning_options.plan_only = False
        return g

    def move(self, x, y, z, tries=3):
        for i in range(1, tries + 1):
            self.get_logger().info(f'-> ({x:.3f}, {y:.3f}, {z:.2f}) try {i}')
            send = self.client.send_goal_async(self.goal(x, y, z))
            rclpy.spin_until_future_complete(self, send)
            handle = send.result()
            if handle and handle.accepted:
                res = handle.get_result_async()
                rclpy.spin_until_future_complete(self, res)
                if res.result().result.error_code.val == MoveItErrorCodes.SUCCESS:
                    return
        sys.exit(f'move to ({x}, {y}, {z}) failed {tries} times, stopping')

    def line(self, x, y, z):
        """Straight-line (Cartesian) move of the flange, no planner. Falls back to move()."""
        pose = self.goal(x, y, z).request.goal_constraints[0].position_constraints[0] \
            .constraint_region.primitive_poses[0]
        req = GetCartesianPath.Request()
        req.header.frame_id = 'base_link'
        req.start_state.is_diff = True
        req.group_name = 'ur_manipulator'
        req.link_name = 'tool0'
        req.waypoints = [pose]
        req.max_step = 0.01
        req.avoid_collisions = True
        fut = self.cart_srv.call_async(req)
        rclpy.spin_until_future_complete(self, fut)
        res = fut.result()
        if res is None or res.fraction < 0.95:
            self.get_logger().info('   line failed, using planner')
            return self.move(x, y, z)
        self.get_logger().info(f'=> line to ({x:.3f}, {y:.3f}, {z:.2f})')
        goal = ExecuteTrajectory.Goal(trajectory=res.solution)
        send = self.exec_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send)
        r = send.result().get_result_async()
        rclpy.spin_until_future_complete(self, r)


def magnet(action, color):
    subprocess.run(['gz', 'topic', '-t', f'/sorter/{action}_{color}', '-m', 'gz.msgs.Empty', '-p', ''])


def main():
    color = sys.argv[1] if len(sys.argv) > 1 else 'red'
    if color not in BINS:
        sys.exit(f'Unknown color {color}, use: {list(BINS)}')
    rclpy.init()
    n = Picker()
    n.get_logger().info('Waiting for MoveIt and /cubes...')
    n.client.wait_for_server()
    while not n.cubes:
        rclpy.spin_once(n, timeout_sec=0.5)

    target = next((c for c in n.cubes if c['color'] == color), None)
    if target is None:
        sys.exit(f'No {color} cube found, seen: {[c["color"] for c in n.cubes]}')
    x, y = target['x'], target['y']
    bx, by = BINS[color]
    via = VIA.get(color)
    n.get_logger().info(f'{color} cube at ({x}, {y}) -> bin ({bx}, {by})')

    n.move(*HOME)

    t0 = time.time()

    n.move(x, y, HOVER_Z)      # above the cube (planner)
    n.line(x, y, LOW_Z)        # straight down
    magnet('attach', color)
    n.line(x, y, HOVER_Z)      # straight up
    if via:
        n.move(*via, HOVER_Z)
    n.move(bx, by, HOVER_Z)    # over the bin (planner)
    n.line(bx, by, DROP_Z)     # straight down
    magnet('detach', color)
    n.line(bx, by, HOVER_Z)    # straight up
    if via:
        n.move(*via, HOVER_Z)
    n.move(*HOME)
    n.get_logger().info(f'{color} cube sorted in {time.time() - t0:.1f} s')
    rclpy.shutdown()