import json
import subprocess
import threading
from collections import deque
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge
from ur5e_sorter_interfaces.msg import DetectedObjectArray

KEYS = {ord('r'): 'red', ord('g'): 'green', ord('b'): 'blue', ord('s'): 'all'}
W_LOG = 420   # width of the text panel, px


class Panel(Node):
    def __init__(self):
        super().__init__('sorter_panel')
        self.bridge = CvBridge()
        self.frame = np.zeros((480, 640, 3), np.uint8)
        self.cubes = []
        self.log = deque(maxlen=18)
        self.busy = False
        self.create_subscription(Image, '/cube_detector/debug', self.on_image, 10)
        self.create_subscription(DetectedObjectArray, '/detections', lambda m: setattr(self, 'cubes', [
            {'color': o.label, 'x': o.position.x, 'y': o.position.y} for o in m.objects]), 10)
        self.say('Panel ready. R/G/B = pick, S = sort all, Q = quit')

    def on_image(self, msg):
        self.frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')

    def say(self, text):
        self.log.append(text[-55:])

    def pick(self, color):
        if self.busy:
            self.say('Busy, wait...')
            return
        self.busy = True
        self.say('>>> sort all' if color == 'all' else f'>>> pick {color}')
        cmd = ['ros2', 'run', 'ur5e_sorter'] + (['sort_all'] if color == 'all' else ['pick_cube', color])

        def run():   # run the command in background and stream its output into the log
            p = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
            for line in p.stdout:
                line = line.strip()
                if line:
                    self.say(line.split(']: ')[-1])   # drop the [INFO] [time] [node] prefix
            p.wait()
            self.say('done' if p.returncode == 0 else 'FAILED')
            self.busy = False
        threading.Thread(target=run, daemon=True).start()

    def draw(self):
        cam = cv2.resize(self.frame, (640, 480))
        side = np.full((480, W_LOG, 3), 30, np.uint8)
        y = 28
        cv2.putText(side, 'Cubes on table:', (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
        for c in list(self.cubes):
            y += 24
            cv2.putText(side, f"  {c['color']:6s} x={c['x']:.3f} y={c['y']:.3f}", (10, y),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (200, 200, 200), 1)
        y += 34
        status = 'BUSY' if self.busy else 'IDLE'
        cv2.putText(side, f'Robot: {status}', (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                    (0, 200, 255) if self.busy else (0, 220, 0), 2)
        y += 14
        for line in list(self.log):   # copy: the log is filled from another thread
            y += 18
            cv2.putText(side, line, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (180, 180, 180), 1)
        return np.hstack([cam, side])


def main():
    rclpy.init()
    n = Panel()
    while rclpy.ok():
        rclpy.spin_once(n, timeout_sec=0.03)
        cv2.imshow('UR5e Sorter', n.draw())
        k = cv2.waitKey(30) & 0xFF
        if k == ord('q'):
            break
        if k in KEYS:
            n.pick(KEYS[k])
    cv2.destroyAllWindows()
    rclpy.shutdown()