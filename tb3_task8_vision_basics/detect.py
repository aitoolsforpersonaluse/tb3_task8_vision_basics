"""Detect ArUco markers, estimate their pose, publish PoseStamped, TF and a debug image."""
import os
import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped, TransformStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import TransformBroadcaster


def to_quat(R):
    """Rotation matrix to quaternion (x, y, z, w)."""
    m = R
    K = np.array([
        [m[0, 0] - m[1, 1] - m[2, 2], 0, 0, 0],
        [m[0, 1] + m[1, 0], m[1, 1] - m[0, 0] - m[2, 2], 0, 0],
        [m[0, 2] + m[2, 0], m[1, 2] + m[2, 1], m[2, 2] - m[0, 0] - m[1, 1], 0],
        [m[2, 1] - m[1, 2], m[0, 2] - m[2, 0], m[1, 0] - m[0, 1],
         m[0, 0] + m[1, 1] + m[2, 2]]]) / 3.0
    vals, vecs = np.linalg.eigh(K)  # uses the lower triangle
    return vecs[:, np.argmax(vals)]


class Detect(Node):
    def __init__(self):
        super().__init__('aruco_detector')
        p = lambda n, v: self.declare_parameter(n, v).value
        topic = p('image_topic', '/camera/image_raw')
        info_topic = p('info_topic', '/camera/camera_info')
        calib = p('calibration_file', '')
        self.size = p('marker_size', 0.2)
        self.frame = p('camera_frame', 'camera_rgb_optical_frame')
        self.K = self.dist = None
        if calib:
            fs = cv2.FileStorage(os.path.expanduser(calib), cv2.FILE_STORAGE_READ)
            self.K = fs.getNode('camera_matrix').mat()
            self.dist = fs.getNode('dist_coeffs').mat()
            fs.release()
            if self.K is None:
                raise SystemExit(f'Could not read {calib}')
        else:
            self.create_subscription(CameraInfo, info_topic, self.on_info,
                                     qos_profile_sensor_data)
        d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        if hasattr(cv2.aruco, 'ArucoDetector'):  # OpenCV 4.7+
            self.find = cv2.aruco.ArucoDetector(d).detectMarkers
        else:
            prm = cv2.aruco.DetectorParameters_create()
            prm.minMarkerDistanceRate = 0.02
            self.find = lambda g: cv2.aruco.detectMarkers(g, d, parameters=prm)
        self.bridge = CvBridge()
        self.tf = TransformBroadcaster(self)
        self.pose_pub = self.create_publisher(PoseStamped, '/aruco/pose', 10)
        self.img_pub = self.create_publisher(Image, '/aruco/debug_image', 10)
        self.create_subscription(Image, topic, self.on_image, qos_profile_sensor_data)

    def on_info(self, msg):
        self.K = np.array(msg.k).reshape(3, 3)
        self.dist = np.array(msg.d) if len(msg.d) else np.zeros(5)

    def on_image(self, msg):
        if self.K is None:
            self.get_logger().warn('No camera_info yet', throttle_duration_sec=2.0)
            return
        frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        corners, ids, _ = self.find(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
        if ids is not None:
            cv2.aruco.drawDetectedMarkers(frame, corners, ids)
            h = self.size / 2
            obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float32)
            for c, i in zip(corners, ids.ravel()):
                ok, rvec, tvec = cv2.solvePnP(obj, c.reshape(4, 2), self.K, self.dist,
                                              flags=cv2.SOLVEPNP_IPPE_SQUARE)
                if ok:
                    self.publish(msg.header.stamp, int(i), rvec, tvec.ravel())
                    cv2.drawFrameAxes(frame, self.K, self.dist, rvec, tvec, h)
        self.img_pub.publish(self.bridge.cv2_to_imgmsg(frame, 'bgr8', header=msg.header))

    def publish(self, stamp, marker_id, rvec, t):
        q = to_quat(cv2.Rodrigues(rvec)[0])
        pose = PoseStamped()
        pose.header.stamp, pose.header.frame_id = stamp, self.frame
        tfm = TransformStamped()
        tfm.header = pose.header
        tfm.child_frame_id = f'aruco_{marker_id}'
        for target in (pose.pose.position, tfm.transform.translation):
            target.x, target.y, target.z = map(float, t)
        for target in (pose.pose.orientation, tfm.transform.rotation):
            target.x, target.y, target.z, target.w = map(float, q)
        self.pose_pub.publish(pose)
        self.tf.sendTransform(tfm)
        self.get_logger().info(
            f'ID {marker_id}: right={t[0]:.2f} down={t[1]:.2f} ahead={t[2]:.2f} m',
            throttle_duration_sec=1.0)


def main():
    rclpy.init()
    try:
        rclpy.spin(Detect())
    except KeyboardInterrupt:
        pass
