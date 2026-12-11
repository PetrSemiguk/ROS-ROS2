"""Compute key poses with IK from one canonical seed (elbow up, flange down) -> config/poses.yaml."""
import math
import os
import rclpy
import yaml
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from moveit_msgs.srv import GetPositionIK
from ur5e_sorter.pick_cube import HOME, BINS, HOVER_Z

OUT = os.path.expanduser('~/ros2_ws/src/ROS-ROS2/ur5e_sorter/config/poses.yaml')
JOINTS = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
          'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']
SEED = [0.0, -1.5708, 1.5708, -1.5708, -1.5708, 0.0]   # elbow up, flange down

TARGETS = {'home': HOME, 'pre_pick': (0.45, 0.0, HOVER_Z)}
for color, (bx, by) in BINS.items():
    TARGETS[f'bin_{color}'] = (bx, by, HOVER_Z)


def main():
    rclpy.init()
    n = Node('teach_poses')
    ik = n.create_client(GetPositionIK, 'compute_ik')
    ik.wait_for_service()
    poses = {}
    for name, (x, y, z) in TARGETS.items():
        req = GetPositionIK.Request()
        r = req.ik_request
        r.group_name = 'ur_manipulator'
        r.avoid_collisions = True
        r.timeout.sec = 1
        # seed: canonical pose, base already turned toward the target
        seed = list(SEED)
        seed[0] = math.atan2(y, x) + math.pi   # UR base_link faces -X
        r.robot_state.joint_state.name = JOINTS
        r.robot_state.joint_state.position = seed
        p = PoseStamped()
        p.header.frame_id = 'base_link'
        p.pose.position.x, p.pose.position.y, p.pose.position.z = x, y, z
        p.pose.orientation.x, p.pose.orientation.w = 1.0, 0.0
        r.pose_stamped = p
        r.ik_link_name = 'tool0'
        fut = ik.call_async(req)
        rclpy.spin_until_future_complete(n, fut)
        res = fut.result()
        if res.error_code.val != 1:
            n.get_logger().error(f'{name}: IK failed ({res.error_code.val})')
            continue
        js = dict(zip(res.solution.joint_state.name, res.solution.joint_state.position))
        poses[name] = [round(float(js[j]), 4) for j in JOINTS]
        n.get_logger().info(f'{name}: {poses[name]}')

    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    with open(OUT, 'w') as f:
        yaml.safe_dump({'joints': JOINTS, 'poses': poses}, f, default_flow_style=None)
    n.get_logger().info(f'Saved {len(poses)} poses to {OUT}')
    rclpy.shutdown()