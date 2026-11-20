"""Says whether the arm camera currently sees something green: the mission's 'stop here' trigger.

The mission drives with the arm in a look pose and stops when this reports green, then runs the
(slow) YOLO sweep there. Plain colour is used for the trigger because it is cheap, needs no model,
and reacts to any plant -- whether it's actually a weed is the YOLO sweep's job.

Publishes, per processed frame (at most max_rate per second):
  /green_spotted  std_msgs/Bool     green_fraction >= min_fraction
  /green_fraction std_msgs/Float32  share of the image that is green (for tuning min_fraction)
  /green_target   std_msgs/Float32MultiArray, only while green is spotted, describing the largest
                  green patch (one message, so position and box always come from the same frame):
                    [0] right_m   ground offset of its centre from the point below the image centre,
                    [1] down_m      in metres, towards the image's right / bottom edge
                    [2] ground_m  camera-to-ground distance used for that conversion
                    [3] left [4] top [5] right [6] bottom   its bounding box, as fractions 0..1 of
                                  the image width / height
                  The mission uses the box to wait until the plant is fully in view (clear of the
                  image's leading edge), then averages right_m / down_m to drive above it.

Ground distance comes from the arm's ToF (/range, pointing the same way as the camera: measured
0.964 m vs 0.955 m camera depth, 2026-11-20); without fresh ToF, the ground_distance parameter.
At that height the image covers about 1.26 m x 0.71 m of ground.

HSV range measured on the arm camera over a tray of small weeds indoors (2026-11-20): the leaves
were hue 27-44, saturation 126-255, but dark, value 25-96 (median 63). orange_detections' range
(35-85 / 100 / 100) caught 0% of them, so the floors are lower here. The orange arm parts and the
blue floor tape stay outside the range. A rosette of a few cm covered 0.27% of the image from the
look pose, hence the 0.1% trigger; leftover specks were ~0.02%.
"""

import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image, Range
from std_msgs.msg import Bool, Float32, Float32MultiArray


class GreenSpotter(Node):

    def __init__(self):
        super().__init__('green_spotter')
        # OpenCV HSV: hue 0-179, saturation and value 0-255.
        self.lower = np.array([self.declare_parameter('hue_low', 30).value,
                               self.declare_parameter('sat_min', 50).value,
                               self.declare_parameter('val_min', 40).value], np.uint8)
        self.upper = np.array([self.declare_parameter('hue_high', 85).value, 255, 255], np.uint8)
        self.min_fraction = self.declare_parameter('min_fraction', 0.001).value  # share of the image
        self.max_rate = self.declare_parameter('max_rate', 10.0).value           # [Hz]
        self.width = self.declare_parameter('width', 320).value                  # processing width [px]
        self.ground_distance = self.declare_parameter('ground_distance', 0.95).value  # [m], fallback without ToF
        self.K = None
        self.tof = None
        self.tof_time = None

        self.bridge = CvBridge()
        self.kernel = np.ones((3, 3), np.uint8)
        self.next_run = 0.0
        self.spotted_pub = self.create_publisher(Bool, '/green_spotted', 10)
        self.fraction_pub = self.create_publisher(Float32, '/green_fraction', 10)
        self.target_pub = self.create_publisher(Float32MultiArray, '/green_target', 10)
        self.create_subscription(CameraInfo, '/camera_info', lambda m: setattr(self, 'K', m.k), 10)
        self.create_subscription(Range, '/range', self.range_cb, 10)
        # Reliable, depth 1: with best effort, large images lose a UDP fragment and get dropped whole.
        self.create_subscription(Image, '/image', self.image_cb,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE))
        self.get_logger().info(f'Green spotter on {self.resolve_topic_name("/image")}: '
                               f'HSV {self.lower.tolist()}-{self.upper.tolist()}, '
                               f'trigger at {100 * self.min_fraction:.1f}% of the image')

    def range_cb(self, msg):
        if msg.min_range <= msg.range <= msg.max_range:
            self.tof, self.tof_time = msg.range, time.monotonic()

    def image_cb(self, msg):
        now = time.monotonic()
        if now < self.next_run:
            return
        self.next_run = now + 1.0 / self.max_rate

        frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        # Downscale first: whether ~1% of the image is green doesn't need full resolution, and this
        # keeps the node at a few ms per frame.
        h = int(frame.shape[0] * self.width / frame.shape[1])
        small = cv2.resize(frame, (self.width, h), interpolation=cv2.INTER_AREA)
        mask = cv2.inRange(cv2.cvtColor(small, cv2.COLOR_BGR2HSV), self.lower, self.upper)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self.kernel)   # drop single-pixel noise
        fraction = float(np.count_nonzero(mask)) / mask.size

        spotted = fraction >= self.min_fraction
        self.fraction_pub.publish(Float32(data=fraction))
        self.spotted_pub.publish(Bool(data=spotted))
        if spotted and self.K is not None:
            # Largest patch, not the centroid of all green: two plants would otherwise put the
            # target between them.
            n, _, stats, centroids = cv2.connectedComponentsWithStats(mask)
            if n > 1:
                biggest = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
                scale = frame.shape[1] / self.width
                u, v = centroids[biggest] * scale
                fx, cx, fy, cy = self.K[0], self.K[2], self.K[4], self.K[5]
                tof_ok = self.tof_time is not None and time.monotonic() - self.tof_time < 1.0
                z = self.tof if tof_ok else self.ground_distance
                left, top, w, h = stats[biggest, :4]
                mw, mh = mask.shape[1], mask.shape[0]
                self.target_pub.publish(Float32MultiArray(data=[
                    float((u - cx) * z / fx), float((v - cy) * z / fy), float(z),
                    float(left / mw), float(top / mh), float((left + w) / mw), float((top + h) / mh)]))


def main(args=None):
    rclpy.init(args=args)
    node = GreenSpotter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
