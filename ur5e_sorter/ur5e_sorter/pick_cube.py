import math
import os
import subprocess
import sys
import time
import rclpy
import yaml
from rclpy.action import ActionClient
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from moveit_msgs.action import MoveGroup, ExecuteTrajectory
from moveit_msgs.msg import (Constraints, PositionConstraint, OrientationConstraint,
                             JointConstraint, MoveItErrorCodes)
from moveit_msgs.srv import GetCartesianPath
from shape_msgs.msg import SolidPrimitive
from ur5e_sorter_interfaces.msg import DetectedObjectArray

CFG_DIR = os.path.expanduser('~/ros2_ws/src/ROS-ROS2/ur5e_sorter/config')
CFG = yaml.safe_load(open(os.path.join(CFG_DIR, 'sorter.yaml')))
SIM = os.environ.get('SORTER_SIM', 'gazebo')            # 'gazebo' or 'mujoco'
GRIPPER = os.environ.get('SORTER_GRIPPER', 'magnet')    # 'magnet' or '2f85' (MuJoCo only)
SFX = '_2f85' if GRIPPER == '2f85' else ''               # 2F-85: own heights and poses
CONVEYOR = os.environ.get('SORTER_CONVEYOR', 'false') == 'true'   # moving belt + feeder (MuJoCo)
HOVER_Z = CFG['heights' + SFX]['hover']
LOW_Z = CFG['heights' + SFX]['grasp']
SPEED = CFG['motion']['cartesian_speed']
PTP_VEL = CFG['motion']['ptp_velocity']
PTP_ACC = CFG['motion']['ptp_acceleration']
BINS = CFG['bins']                         # color -> taught pose name
POSES_FILE = os.path.join(CFG_DIR, f'poses{SFX}.yaml')


class Picker(Node):
    def __init__(self):
        super().__init__('pick_cube')
        self.client = ActionClient(self, MoveGroup, 'move_action')
        self.cart_srv = self.create_client(GetCartesianPath, 'compute_cartesian_path')
        self.exec_client = ActionClient(self, ExecuteTrajectory, 'execute_trajectory')
        self.poses = yaml.safe_load(open(POSES_FILE))
        self.cubes = []
        self.create_subscription(DetectedObjectArray, '/detections', self.on_cubes, 10)
        if GRIPPER == '2f85':
            from sensor_msgs.msg import JointState
            from std_msgs.msg import Float64MultiArray
            self.finger = None                     # right_driver_joint, 0 open .. ~0.78 closed
            self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
            self.grip_pub = self.create_publisher(Float64MultiArray, '/gripper_controller/commands', 10)
            self.grip_msg = Float64MultiArray

    def on_joints(self, msg):
        if 'right_driver_joint' in msg.name:
            self.finger = msg.position[msg.name.index('right_driver_joint')]

    def wait(self, sec):
        end = time.time() + sec
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def grip(self, close):
        """Robotiq 2F-85: open/close and wait until the fingers stop. Returns True if a cube is held."""
        g = CFG['gripper_2f85']
        end = time.time() + 2.0
        while self.grip_pub.get_subscription_count() == 0 and time.time() < end:
            self.wait(0.05)                        # first call: wait for gripper_controller
        self.grip_pub.publish(self.grip_msg(data=[g['close'] if close else g['open']]))
        self.wait(0.3)                             # let the command arrive and the fingers start
        last, end = None, time.time() + 2.0
        while time.time() < end:                   # fingers move ~0.4 s, then stop
            self.wait(0.1)
            if last is not None and self.finger is not None and abs(self.finger - last) < 0.002:
                break
            last = self.finger
        held = close and self.finger is not None and self.finger < g['held_below']
        self.get_logger().info(f'   gripper {"close" if close else "open"}: '
                               f'finger {self.finger if self.finger is None else round(self.finger, 3)}'
                               f'{" -> cube held" if held else ""}')
        return held

    def on_cubes(self, msg):
        self.cubes = [{'color': o.label, 'x': o.position.x, 'y': o.position.y, 'yaw': o.yaw}
                      for o in msg.objects if o.ok]

    def goal(self, x, y, z, yaw=0.0):
        """Flange (tool0) at (x, y, z), pointing straight down, turned by yaw around world Z.
        yaw = 0: tool0 x (the 2F-85 finger closing direction) along world x."""
        pose = PoseStamped()
        pose.header.frame_id = 'base_link'
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = x, y, z
        # Rz(yaw) * Rx(180 deg)
        pose.pose.orientation.x, pose.pose.orientation.y = math.cos(yaw / 2), math.sin(yaw / 2)
        pose.pose.orientation.z, pose.pose.orientation.w = 0.0, 0.0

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

    def move(self, x, y, z, yaw=0.0, tries=3):
        """Planner move to a Cartesian pose (fallback only)."""
        for i in range(1, tries + 1):
            self.get_logger().info(f'-> ({x:.3f}, {y:.3f}, {z:.2f}) try {i}')
            if self.execute(self.goal(x, y, z, yaw)):
                return
        sys.exit(f'move to ({x}, {y}, {z}) failed {tries} times, stopping')

    def go(self, name):
        """Move to a taught joint-space pose from config/poses.yaml (Pilz PTP)."""
        g = self.goal(0, 0, 0)                     # reuse group settings
        g.request.pipeline_id = 'pilz_industrial_motion_planner'
        g.request.planner_id = 'PTP'
        g.request.max_velocity_scaling_factor = PTP_VEL
        g.request.max_acceleration_scaling_factor = PTP_ACC
        g.request.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=j, position=p, tolerance_above=0.01,
                            tolerance_below=0.01, weight=1.0)
            for j, p in zip(self.poses['joints'], self.poses['poses'][name])])]
        self.get_logger().info(f'-> pose {name}')
        if not self.execute(g):
            self.get_logger().info(f'   pose {name}: retry')
            if not self.execute(g):
                sys.exit(f'pose {name} failed')

    def line(self, x, y, z, yaw=0.0):
        """Straight-line (Cartesian) move of the flange. Falls back to move()."""
        pose = self.goal(x, y, z, yaw).request.goal_constraints[0].position_constraints[0] \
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
            return self.move(x, y, z, yaw)
        self.get_logger().info(f'=> line to ({x:.3f}, {y:.3f}, {z:.2f})')
        send = self.exec_client.send_goal_async(ExecuteTrajectory.Goal(trajectory=res.solution))
        rclpy.spin_until_future_complete(self, send)
        r = send.result().get_result_async()
        rclpy.spin_until_future_complete(self, r)


_mj_magnet = {}


def magnet(action, color):
    if SIM == 'mujoco':
        mujoco_magnet(action, color)
        return
    subprocess.run(['gz', 'topic', '-t', f'/sorter/{action}_{color}', '-m', 'gz.msgs.Empty', '-p', ''])


def mujoco_magnet(action, color):
    """Same topics as the Gazebo magnet, but as ROS topics (served by ur5e_mujoco/MagnetPlugin)."""
    from std_msgs.msg import Empty
    if not _mj_magnet:
        node = rclpy.create_node('sorter_magnet')
        _mj_magnet['node'] = node
        for a in ('attach', 'detach'):
            for c in ('red', 'green', 'blue'):
                _mj_magnet[(a, c)] = node.create_publisher(Empty, f'/sorter/{a}_{c}', 10)
    pub = _mj_magnet[(action, color)]
    end = time.time() + 2.0
    while pub.get_subscription_count() == 0 and time.time() < end:
        time.sleep(0.05)                      # first call: wait for discovery of the plugin
    pub.publish(Empty())


def wait_cubes(n, timeout=3.0):
    """Wait for a fresh /detections message; return [] if the table stays empty."""
    n.cubes = []
    end = time.time() + timeout
    while not n.cubes and time.time() < end:
        rclpy.spin_once(n, timeout_sec=0.5)
    return [c for c in n.cubes if c['color'] in BINS]


def wait_zone_cube(n, timeout):
    """Conveyor: wait until a cube stands still in the pick zone (the belt stops it there).
    Returns that cube, or None if no part arrived within timeout."""
    cfg = CFG['conveyor']
    last = None
    end = time.time() + timeout
    while time.time() < end:
        n.cubes = []
        while not n.cubes and time.time() < end:
            rclpy.spin_once(n, timeout_sec=0.2)
        zone = [c for c in n.cubes if c['color'] in BINS and abs(c['y'] - cfg['pick_y']) < cfg['zone']]
        cube = zone[0] if zone else None
        # two camera frames in a row with the same position: the part is not moving any more
        if cube and last and cube['color'] == last['color'] and \
                math.hypot(cube['x'] - last['x'], cube['y'] - last['y']) < 0.003:
            return cube
        last = cube
    return None


def pick_one(n, cube):
    """One full cycle for one detected cube. Returns cycle time, s (None if the grasp failed)."""
    color, x, y = cube['color'], cube['x'], cube['y']
    # 2F-85: turn the wrist so the fingers land on two parallel faces (grasp orientation from vision)
    yaw = cube.get('yaw', 0.0) if GRIPPER == '2f85' else 0.0
    n.get_logger().info(f'{color} cube at ({x:.3f}, {y:.3f}), yaw {math.degrees(yaw):.0f} deg '
                        f'-> {BINS[color]} [{GRIPPER}]')
    t0 = time.time()
    n.go('pre_pick')
    if GRIPPER == '2f85':
        n.grip(False)                              # open before going down
    n.line(x, y, HOVER_Z, yaw)
    n.line(x, y, LOW_Z, yaw)
    if GRIPPER == '2f85':
        if not n.grip(True):                       # close and check that the cube is between the fingers
            n.get_logger().warn(f'{color} cube not grasped, back off and look again')
            n.grip(False)
            n.line(x, y, HOVER_Z, yaw)
            n.go('home')
            return None
    else:
        magnet('attach', color)
    n.line(x, y, HOVER_Z, yaw)
    n.go(BINS[color])
    if GRIPPER == '2f85':
        n.grip(False)                              # release over the bin
    else:
        magnet('detach', color)
    n.go('home')
    dt = time.time() - t0
    n.get_logger().info(f'{color} cube sorted in {dt:.1f} s')
    return dt


def start_node():
    rclpy.init()
    n = Picker()
    n.get_logger().info('Waiting for MoveIt and /detections...')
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
    if pick_one(n, cube) is None:
        sys.exit(f'{color} cube was not grasped')
    rclpy.shutdown()


def sort_all():
    """Sort every cube on the table until the camera sees none."""
    n = start_node()
    times, misses = [], 0
    if CONVEYOR:
        n.get_logger().info('Conveyor mode: picking parts as they arrive in the pick zone')
    while True:
        if CONVEYOR:
            cube = wait_zone_cube(n, CFG['conveyor']['wait'])
            if cube is None:
                break
        else:
            cubes = wait_cubes(n)
            if not cubes:
                break
            cube = cubes[0]
        dt = pick_one(n, cube)
        if dt is None:
            misses += 1
            if misses >= 3:
                sys.exit('3 failed grasps in a row, stopping')
            continue
        misses = 0
        times.append(dt)
    if times:
        n.get_logger().info(f'{"Line empty" if CONVEYOR else "Table clear"}: {len(times)} cubes in {sum(times):.1f} s, '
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