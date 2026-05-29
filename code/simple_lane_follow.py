#!/usr/bin/env python3
"""
lane_follow.py - Minimal yellow line follower for Duckiebot DB21J.
Uses bottom 40% of camera image only.
"""

import rospy
import cv2
import numpy as np
from sensor_msgs.msg import CompressedImage
from duckietown_msgs.msg import WheelsCmdStamped

HOSTNAME = "nasavpns"

# --- HSV range for yellow ---
YELLOW_LOW  = np.array([20, 100, 100])
YELLOW_HIGH = np.array([35, 255, 255])

# --- Driving params ---
V_BASE    = 0.30   # forward speed
K_P       = 3.0    # how hard to steer toward center
OMEGA_MAX = 2.5    # max turn rate


def drive(pub, v, omega):
    """Send wheel commands directly. No kinematics file needed."""
    # Simple differential: left wheel slower when turning left, etc.
    v_l = v - omega * 0.1
    v_r = v + omega * 0.1

    msg = WheelsCmdStamped()
    msg.header.stamp = rospy.Time.now()
    msg.vel_left  = float(np.clip(v_l, -1.0, 1.0))
    msg.vel_right = float(np.clip(v_r, -1.0, 1.0))
    pub.publish(msg)


def cb_image(msg, pub):
    # 1. Decode image
    img = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
    h, w = img.shape[:2]

    # 2. Crop to bottom 40%
    roi = img[int(h * 0.60):, :]

    # 3. Convert to HSV and threshold yellow
    hsv    = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
    mask   = cv2.inRange(hsv, YELLOW_LOW, YELLOW_HIGH)

    # 4. Find yellow centroid
    pts = cv2.findNonZero(mask)
    if pts is None or len(pts) < 20:
        # No yellow found — stop and log
        drive(pub, 0.0, 0.0)
        rospy.loginfo_throttle(1.0, "No yellow detected — stopped.")
        return

    cx = float(np.mean(pts[:, 0, 0]))   # centroid x in pixels
    cx_norm = cx / roi.shape[1]         # normalize to [0, 1]

    # 5. Steering: error = how far yellow is from center
    # error > 0 → yellow is right of center → turn right (negative omega in Duckietown)
    # error < 0 → yellow is left of center  → turn left  (positive omega)
    error = cx_norm - 0.5
    omega = -K_P * error
    omega = float(np.clip(omega, -OMEGA_MAX, OMEGA_MAX))

    # 6. Drive
    drive(pub, V_BASE, omega)

    # 7. Debug
    rospy.loginfo_throttle(0.5,
        f"yellow_cx={cx_norm:.3f}  error={error:+.3f}  omega={omega:+.3f}  pixels={len(pts)}"
    )


if __name__ == '__main__':
    rospy.init_node('lane_follow', anonymous=True)

    pub = rospy.Publisher(
        f"/{HOSTNAME}/wheels_driver_node/wheels_cmd",
        WheelsCmdStamped, queue_size=1)

    rospy.Subscriber(
        f"/{HOSTNAME}/camera_node/image/compressed",
        CompressedImage,
        lambda msg: cb_image(msg, pub),
        queue_size=1,
        buff_size=2**24)

    rospy.loginfo("Lane follower started.")
    rospy.spin()