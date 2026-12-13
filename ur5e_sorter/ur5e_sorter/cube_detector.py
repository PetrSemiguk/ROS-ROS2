import json
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge
from ur5e_sorter_interfaces.msg import DetectedObject, DetectedObjectArray

# HSV ranges (OpenCV hue is 0..179). Red wraps around 0, so it has two ranges.
COLORS = {
    'red':   [((0, 120, 70), (10, 255, 255)), ((170, 120, 70), (179, 255, 255))],
    'green': [((40, 120, 70), (80, 255, 255))],
    'blue':  [((100, 120, 70), (130, 255, 255))],
}
DRAW = {'red': (0, 0, 255), 'green': (0, 255, 0), 'blue': (255, 0, 0)}  # BGR
MIN_AREA, MAX_AREA = 200, 3000  # pixels: cubes only, ignore big bins and noise

# camera model: overhead camera looking straight down (values from sorting_world.sdf)
CAM_X, CAM_Y, CAM_Z = 0.5, 0.0, 1.2   # camera position in world, m
HFOV = 0.9                             # horizontal field of view, rad
CUBE_TOP_Z = 0.24                      # table top 0.20 + cube 0.04, m


class CubeDetector(Node):
    def __init__(self):
        super().__init__('cube_detector')
        self.bridge = CvBridge()
        self.sub = self.create_subscription(Image, '/camera/image', self.on_image, 10)
        self.pub = self.create_publisher(Image, '/cube_detector/debug', 10)
        # detected cubes as JSON: [{"color": "red", "x": 0.45, "y": -0.1}, ...]
        self.cubes_pub = self.create_publisher(String, '/cubes', 10)
        self.det_pub = self.create_publisher(DetectedObjectArray, '/detections', 10)
        self.get_logger().info('Cube detector started')

    def pixel_to_world(self, u, v, img_w, img_h):
        """Pinhole model: convert pixel (u, v) to table coordinates (x, y) in meters."""
        f = (img_w / 2) / np.tan(HFOV / 2)       # focal length, px
        k = (CAM_Z - CUBE_TOP_Z) / f             # meters per pixel at cube height
        x = CAM_X - (v - img_h / 2) * k          # image down  = world -x
        y = CAM_Y - (u - img_w / 2) * k          # image right = world -y
        return round(float(x), 3), round(float(y), 3)

    @staticmethod
    def contour_yaw(c):
        """Cube rotation around world Z from the contour's min-area rectangle, rad.
        A cube looks the same every 90 deg, so the result is in [-45, 45) deg."""
        box = cv2.boxPoints(cv2.minAreaRect(c))
        du, dv = box[1] - box[0]                   # one rectangle edge in the image
        yaw = np.arctan2(-du, -dv)                 # image (u, v) -> world (x, y) = (-v, -u)
        return round(float((yaw + np.pi / 4) % (np.pi / 2) - np.pi / 4), 3)

    def on_image(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        img_h, img_w = hsv.shape[:2]
        found = []
        for color, ranges in COLORS.items():
            mask = np.zeros((img_h, img_w), dtype=np.uint8)
            for lo, hi in ranges:
                mask |= cv2.inRange(hsv, np.array(lo), np.array(hi))
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for c in contours:
                area = cv2.contourArea(c)
                if not MIN_AREA < area < MAX_AREA:
                    continue
                x, y, w, h = cv2.boundingRect(c)
                if x <= 1 or y <= 1 or x + w >= img_w - 1 or y + h >= img_h - 1:
                    continue  # touches image border: cut-off object, skip
                m = cv2.moments(c)
                u, v = int(m['m10'] / m['m00']), int(m['m01'] / m['m00'])  # pixel center
                wx, wy = self.pixel_to_world(u, v, img_w, img_h)
                yaw = self.contour_yaw(c)
                found.append((color, wx, wy, yaw))
                cv2.rectangle(frame, (x, y), (x + w, y + h), DRAW[color], 2)
                cv2.putText(frame, f'{color} ({wx}, {wy}) {np.degrees(yaw):.0f}deg', (x, y - 5),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.45, DRAW[color], 1)
        self.get_logger().info(f'{len(found)} cubes: {found}', throttle_duration_sec=2.0)
        self.pub.publish(self.bridge.cv2_to_imgmsg(frame, encoding='bgr8'))
        cubes = [{'color': c, 'x': x, 'y': y, 'yaw': a} for c, x, y, a in found]
        self.cubes_pub.publish(String(data=json.dumps(cubes)))
        arr = DetectedObjectArray()
        arr.header = msg.header                 # same timestamp as the camera frame
        arr.header.frame_id = 'world'
        for c, x, y, a in found:
            o = DetectedObject(label=c, ok=True, confidence=1.0, yaw=float(a))
            o.position.x, o.position.y, o.position.z = float(x), float(y), CUBE_TOP_Z
            arr.objects.append(o)
        self.det_pub.publish(arr)


def main():
    rclpy.init()
    rclpy.spin(CubeDetector())
    rclpy.shutdown()