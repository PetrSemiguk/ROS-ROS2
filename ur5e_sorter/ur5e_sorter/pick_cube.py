import json
import subprocess
import sys
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

HOVER_Z = 0.40   # travel height of the flange, m
LOW_Z = 0.30     # grab height (cube top is at 0.24)
DROP_Z = 0.30    # release height above the drop pad
BINS = {'red': (0.0, -0.5), 'green': (-0.45, 0.0), 'blue': (0.0, 0.5)}
VIA = {'green': (0.0, 0.45)}   # side waypoint for bins behind the robot


def move(x, y, z, tries=3):
    for i in range(1, tries + 1):
        print(f'-> move to ({x:.3f}, {y:.3f}, {z:.2f}), try {i}')
        r = subprocess.run(['ros2', 'run', 'ur5e_sorter', 'move_to_pose', str(x), str(y), str(z)],
                           capture_output=True, text=True)
        if 'Done!' in r.stdout + r.stderr:
            return
        print('   failed, retrying...')
    sys.exit(f'move to ({x}, {y}, {z}) failed {tries} times, stopping')


def magnet(action, color):
    """action: 'attach' or 'detach' (DetachableJoint plugin topics)."""
    print(f'   {action} {color} cube')
    subprocess.run(['gz', 'topic', '-t', f'/sorter/{action}_{color}',
                    '-m', 'gz.msgs.Empty', '-p', ''])


def main():
    color = sys.argv[1] if len(sys.argv) > 1 else 'red'
    if color not in BINS:
        sys.exit(f'Unknown color {color}, use: {list(BINS)}')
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
    bx, by = BINS[color]
    print(f'{color} cube at ({x}, {y}) -> bin ({bx}, {by})')

    move(0.3, 0.0, 0.5)     # home first
    move(x, y, HOVER_Z)     # above the cube
    move(x, y, LOW_Z)       # down
    magnet('attach', color)
    move(x, y, HOVER_Z)     # lift
    if color in VIA:
        move(*VIA[color], HOVER_Z)   # go around the base
    move(bx, by, HOVER_Z)   # carry over the bin
    move(bx, by, DROP_Z)    # lower
    magnet('detach', color)
    move(bx, by, HOVER_Z)   # back up
    if color in VIA:
        move(*VIA[color], HOVER_Z)
    move(bx, by, HOVER_Z)   # back up
    print(f'{color} cube sorted!')