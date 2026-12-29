import math, os, subprocess, time
import cv2, rclpy
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from rclpy.qos import qos_profile_sensor_data

# x, y, z, roll, pitch, yaw
poses = [
 (.75,0,.18,0,0,0), (.90,0,.18,0,0,0), (1.0,.12,.22,0,0,0), (1.0,-.12,.22,0,0,0),
 (.80,.12,.18,0,0,0), (.80,-.12,.18,0,0,0), (.80,0,.24,0,0,0), (.80,0,.15,0,0,0),
 (.80,0,.18,0,0,.5), (.80,0,.18,0,0,-.5), (.80,0,.20,0,.4,0), (.80,0,.20,0,-.4,0),
 (.85,.08,.20,0,0,.4), (.85,-.08,.20,0,0,-.4), (.85,.08,.20,0,.35,-.35),
 (.85,-.08,.20,0,-.35,.35), (.80,0,.20,.3,0,.3), (.80,0,.20,-.3,0,-.3),
 (.90,.10,.20,.2,.3,.3), (.90,-.10,.20,-.2,-.3,-.3)]

def quat(r, p, y):
    cr, sr, cp, sp = math.cos(r/2), math.sin(r/2), math.cos(p/2), math.sin(p/2)
    cy, sy = math.cos(y/2), math.sin(y/2)
    return (sr*cp*cy - cr*sp*sy, cr*sp*cy + sr*cp*sy,
            cr*cp*sy - sr*sp*cy, cr*cp*cy + sr*sp*sy)

rclpy.init()
node = rclpy.create_node('auto_capture')
last = []
node.create_subscription(Image, '/camera/image_raw',
                         lambda m: last.append(m), qos_profile_sensor_data)
out = os.path.expanduser('~/calib_images')
os.makedirs(out, exist_ok=True)

for i, (x, y, z, r, p, w) in enumerate(poses):
    qx, qy, qz, qw = quat(r, p, w)
    req = (f'name: "chessboard", position: {{x: {x}, y: {y}, z: {z}}}, '
           f'orientation: {{x: {qx}, y: {qy}, z: {qz}, w: {qw}}}')
    res = subprocess.run(['gz', 'service', '-s', '/world/default/set_pose',
        '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
        '--timeout', '3000', '--req', req], capture_output=True, text=True)
    if 'true' not in res.stdout:
        raise SystemExit('Could not move board: ' + res.stdout + res.stderr)
    end = time.time() + 2
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    last.clear()
    end = time.time() + 5
    while not last and time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    if not last:
        raise SystemExit('No camera image. Is Gazebo paused?')
    cv2.imwrite(f'{out}/img_{i:03d}.png', CvBridge().imgmsg_to_cv2(last[-1], 'bgr8'))
    print('saved', i + 1, 'of', len(poses))
