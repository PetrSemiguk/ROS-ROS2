import json
import subprocess
import sys
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

HOVER_Z = 0.40   # flange height above the cube, m (cube top is at 0.24)
LOW_Z = 0.30     # lowest approach: 6 cm above the cube top (no gripper yet)


def move(x, y, z):
    print(f'-> move to ({x:.3f}, {y:.3f}, {z:.2f})')
    r = subprocess.run(['ros2', 'run', 'ur5e_sorter', 'move_to_pose', str(x), str(y), str(z)])
    if r.returncode != 0:
        sys.exit('move failed')


def main():
    color = sys.argv[1] if len(sys.argv) > 1 else 'red'
    rclpy.init()
    node = Node('pick_cube')
    cubes = []
    node.create_subscription(String, '/cubes', lambda m: cubes.extend(json.loads(m.data)), 10)
    node.get_logger().info('Waiting for /cubes...')
    while not cubes:
        rclpy.spin_once(node, timeout_sec=0.5)
    rclpy.shutdown()

    target = next((c for c in cubes if c['color'] == color), None)
    if target is None:
        sys.exit(f'No {color} cube found, seen: {[c["color"] for c in cubes]}')
    x, y = target['x'], target['y']
    print(f'{color} cube at ({x}, {y})')

    move(x, y, HOVER_Z)   # above the cube
    move(x, y, LOW_Z)     # down
    move(x, y, HOVER_Z)   # back up
    print('Pick sequence done!')