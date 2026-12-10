#!/usr/bin/env python3
"""ROS 2 camera node. Publishes a confirmed, current detection (not a mission latch)."""
import time
import cv2
import yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Float32
from geometry_msgs.msg import PointStamped
from cv_bridge import CvBridge
from gaussian_color import GaussianColor, find_rag


class PinkDetector(Node):
    def __init__(self):
        super().__init__('pink_detector')
        self.declare_parameter('image_topic', 'oakd/rgb/preview/image_raw')
        self.declare_parameter('model_path', '')
        self.declare_parameter('posterior_threshold', 0.90)
        self.declare_parameter('min_area', 250.0)
        self.declare_parameter('confirm_frames', 3)
        self.declare_parameter('image_timeout', 0.75)
        self.declare_parameter('processing_hz', 5.0)
        self.declare_parameter('publish_debug', True)
        p = lambda n: self.get_parameter(n).value
        self.threshold = p('posterior_threshold')
        self.min_area = p('min_area')
        self.confirm_frames = p('confirm_frames')
        self.timeout = p('image_timeout')
        hz = p('processing_hz')
        if not (0.5 < self.threshold < 1 and self.min_area > 0 and self.confirm_frames >= 1 and self.timeout > 0 and hz > 0):
            raise ValueError('Invalid detector parameters')
        self.model = None
        try:
            with open(p('model_path'), encoding='utf-8') as f:
                model = yaml.safe_load(f)
                self.model = GaussianColor(model)
                if not model.get('calibrated', False):
                    self.get_logger().warning('Using provisional color model; calibrate before relying on detection')
        except (OSError, ValueError, KeyError, TypeError, AttributeError, yaml.YAMLError) as e:
            self.get_logger().error(f'Pink detector disabled until calibrated: {e}')
        self.bridge = CvBridge()
        self.detect_pub = self.create_publisher(Bool, 'target_detected', 10)
        self.conf_pub = self.create_publisher(Float32, 'target_confidence', 10)
        self.center_pub = self.create_publisher(PointStamped, 'target_centroid_px', 10)
        self.debug_pub = self.create_publisher(Image, 'pink_detector/debug', qos_profile_sensor_data)
        self.mask_pub = self.create_publisher(Image, 'pink_detector/mask', qos_profile_sensor_data)
        self.debug = p('publish_debug')
        self.sub = self.create_subscription(Image, p('image_topic'), self.image_callback, qos_profile_sensor_data)
        self.last_image = None
        self.last_receive = 0.0
        self.count = 0
        self.last_center = None
        self.timer = self.create_timer(1/hz, self.process)

    def image_callback(self, msg):
        self.last_image = msg
        self.last_receive = time.monotonic()

    def publish_status(self, detected, confidence=0.0):
        self.detect_pub.publish(Bool(data=detected))
        self.conf_pub.publish(Float32(data=float(confidence)))

    def reset(self):
        self.count = 0
        self.last_center = None
        self.publish_status(False)

    def process(self):
        if self.model is None or time.monotonic()-self.last_receive > self.timeout:
            self.last_image = None
            self.reset()
            return
        msg, self.last_image = self.last_image, None
        if msg is None:
            return  # Never count the same frame twice.
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            probability = self.model.posterior(frame)
            candidate, mask = find_rag(probability, self.threshold, self.min_area)
            if candidate is None:
                self.reset()
            else:
                cx, cy = candidate['centroid']
                # Require spatially consistent detections in consecutive processed frames.
                if self.last_center is not None:
                    px, py = self.last_center
                    if ((cx-px)**2+(cy-py)**2)**0.5 > 0.25*max(frame.shape[:2]):
                        self.count = 0
                self.last_center = (cx,cy)
                self.count += 1
                confirmed = self.count >= self.confirm_frames
                self.publish_status(confirmed, candidate['confidence'])
                if confirmed:
                    pt = PointStamped()
                    pt.header = msg.header
                    pt.point.x, pt.point.y = float(cx), float(cy)
                    self.center_pub.publish(pt)
                x,y,w,h = candidate['box']
                cv2.rectangle(frame, (x,y), (x+w,y+h), (0,255,0), 2)
                cv2.putText(frame, f"Pink {candidate['confidence']:.2f} {self.count}/{self.confirm_frames}",
                            (x,max(y-8,15)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0,255,0), 1)
            if self.debug:
                out = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8'); out.header = msg.header
                self.debug_pub.publish(out)
                out = self.bridge.cv2_to_imgmsg(mask, encoding='mono8'); out.header = msg.header
                self.mask_pub.publish(out)
        except Exception as e:
            self.get_logger().warning(f'Image processing failed: {e}')
            self.reset()


def main():
    rclpy.init()
    node = PinkDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

