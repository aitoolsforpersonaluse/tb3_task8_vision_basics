"""Show the camera feed. Press s to save an image, q to quit."""
import os
import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class Capture(Node):
    def __init__(self):
        super().__init__('capture')
        topic = self.declare_parameter('image_topic', '/camera/image_raw').value
        self.folder = os.path.expanduser(
            self.declare_parameter('folder', '~/calib_images').value)
        os.makedirs(self.folder, exist_ok=True)
        self.bridge = CvBridge()
        self.count = len(os.listdir(self.folder))
        self.create_subscription(Image, topic, self.on_image, qos_profile_sensor_data)
        self.get_logger().info(f'Waiting for {topic}. Click the window, then s=save q=quit')

    def on_image(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        cv2.imshow('camera', frame)
        key = cv2.waitKey(1) & 0xFF
        if key == ord('s'):
            path = os.path.join(self.folder, f'img_{self.count:03d}.png')
            cv2.imwrite(path, frame)
            self.count += 1
            self.get_logger().info(f'Saved {path}')
        elif key == ord('q'):
            raise SystemExit


def main():
    rclpy.init()
    try:
        rclpy.spin(Capture())
    except (SystemExit, KeyboardInterrupt):
        pass
    cv2.destroyAllWindows()
