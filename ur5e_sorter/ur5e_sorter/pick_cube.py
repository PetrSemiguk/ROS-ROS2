import json
import os
import subprocess
import sys
import time
import rclpy
import yaml
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped
from moveit_msgs.action import MoveGroup, ExecuteTrajectory
from moveit_msgs.msg import (Constraints, PositionConstraint, OrientationConstraint,
                             JointConstraint, MoveItErrorCodes)
from moveit_msgs.srv import GetCartesianPath
from shape_msgs.msg import SolidPrimitive
from ur5e_sorter_interfaces.msg import DetectedObjectArray

HOVER_Z, LOW_Z = 0.40, 0.30
BINS = {'red': (0.0, -0.5), 'green': (-0.45, 0.0), 'blue': (0.0, 0.5)}
SPEED = 0.8                    # 0..1, share of max joint velocity/acceleration
POSES_FILE = os.path.expanduser('~/ros2_ws/src/ROS-ROS2/ur5e_sorter/config/poses.yaml')


class Picker(Node):
    def __init__(self):
        super().__init__('pick_cube')
        self.client = ActionClient(self, MoveGroup, 'move_action')
        self.cart_srv = self.create_client(GetCartesianPath, 'compute_cartesian_path')
        self.exec_client = ActionClient(self, ExecuteTrajectory, 'execute_trajectory')
        self.poses = yaml.safe_load(open(POSES_FILE))
        self.cubes = []
        self.create_subscription(DetectedObjectArray, '/detections', self.on_cubes, 10)

    def on_cubes(self, msg):
        self.cubes = [{'color': o.label, 'x': o.position.x, 'y': o.position.y}
                      for o in msg.objects if o.ok]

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
                                    absolute_z_axis_tolerance=0.1)   # keep flange yaw fixed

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

    def execute(self, goal):
        send = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send)
        handle = send.result()
        if not handle or not handle.accepted:
            return False
        res = handle.get_result_async()
        rclpy.spin_until_future_complete(self, res)
        return res.result().result.error_code.val == MoveItErrorCodes.SUCCESS

    def move(self, x, y, z, tries=3):
        """Planner move to a Cartesian pose (fallback only)."""
        for i in range(1, tries + 1):
            self.get_logger().info(f'-> ({x:.3f}, {y:.3f}, {z:.2f}) try {i}')
            if self.execute(self.goal(x, y, z)):
                return
        sys.exit(f'move to ({x}, {y}, {z}) failed {tries} times, stopping')

    def go(self, name):
        """Move to a taught joint-space pose from config/poses.yaml."""
        g = self.goal(0, 0, 0)                     # reuse speed/group settings
        g.request.pipeline_id = 'pilz_industrial_motion_planner'
        g.request.planner_id = 'PTP'               # straight joint-space interpolation, deterministic
        g.request.max_velocity_scaling_factor = 0.6
        g.request.max_acceleration_scaling_factor = 0.3   # gentle ramp: base must not lag > 0.2 rad
        g.request.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=j, position=p, tolerance_above=0.01,
                            tolerance_below=0.01, weight=1.0)
            for j, p in zip(self.poses['joints'], self.poses['poses'][name])])]
        self.get_logger().info(f'-> pose {name}')
        if not self.execute(g):
            self.get_logger().info(f'   pose {name}: retry')
            if not self.execute(g):
                sys.exit(f'pose {name} failed')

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
        send = self.exec_client.send_goal_async(ExecuteTrajectory.Goal(trajectory=res.solution))
        rclpy.spin_until_future_complete(self, send)
        r = send.result().get_result_async()
        rclpy.spin_until_future_complete(self, r)


def magnet(action, color):
    subprocess.run(['gz', 'topic', '-t', f'/sorter/{action}_{color}', '-m', 'gz.msgs.Empty', '-p', ''])


def wait_cubes(n, timeout=3.0):
    """Wait for a fresh /cubes message; return [] if the table stays empty."""
    n.cubes = []
    end = time.time() + timeout
    while not n.cubes and time.time() < end:
        rclpy.spin_once(n, timeout_sec=0.5)
    return [c for c in n.cubes if c['color'] in BINS]


def pick_one(n, cube):
    """One full cycle for one detected cube. Returns cycle time, s."""
    color, x, y = cube['color'], cube['x'], cube['y']
    n.get_logger().info(f'{color} cube at ({x}, {y}) -> bin_{color}')
    t0 = time.time()
    n.go('pre_pick')           # fixed pose above the table
    n.line(x, y, HOVER_Z)      # short straight move over the cube
    n.line(x, y, LOW_Z)        # straight down
    magnet('attach', color)
    n.line(x, y, HOVER_Z)      # straight up
    n.go(f'bin_{color}')       # fixed pose over the bin: base rotation only
    magnet('detach', color)    # drop from hover height
    n.go('home')
    dt = time.time() - t0
    n.get_logger().info(f'{color} cube sorted in {dt:.1f} s')
    return dt


def start_node():
    rclpy.init()
    n = Picker()
    n.get_logger().info('Waiting for MoveIt and /cubes...')
    n.client.wait_for_server()
    n.go('home')
    return n


def main():
    """pick_cube <color>: sort one cube of the given color."""
    color = sys.argv[1] if len(sys.argv) > 1 else 'red'
    if color not in BINS:
        sys.exit(f'Unknown color {color}, use: {list(BINS)}')
    n = start_node()
    cubes = wait_cubes(n)
    cube = next((c for c in cubes if c['color'] == color), None)
    if cube is None:
        sys.exit(f'No {color} cube found, seen: {[c["color"] for c in cubes]}')
    pick_one(n, cube)
    rclpy.shutdown()


def sort_all():
    """Sort every cube on the table, one by one, until the camera sees none."""
    n = start_node()
    times = []
    while True:
        cubes = wait_cubes(n)
        if not cubes:
            break
        times.append(pick_one(n, cubes[0]))
    if times:
        n.get_logger().info(f'Table clear: {len(times)} cubes in {sum(times):.1f} s, '
                            f'avg {sum(times) / len(times):.1f} s/cube')
    else:
        n.get_logger().info('Table is already empty')
    rclpy.shutdown()


def tour():
    """Test: visit the taught poses in joint space."""
    rclpy.init()
    n = Picker()
    n.client.wait_for_server()
    for p in ['home', 'bin_red', 'home', 'bin_blue', 'home', 'bin_green', 'home']:
        n.go(p)
    rclpy.shutdown()