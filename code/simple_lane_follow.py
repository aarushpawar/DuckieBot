#!/usr/bin/env python3
"""
lane_follow.py - Minimal yellow line follower for Duckiebot DB21J.
Fixed total wheel speed at all times. Only steering ratio changes.
"""

import rospy
import cv2
import numpy as np
from sensor_msgs.msg import CompressedImage
from duckietown_msgs.msg import WheelsCmdStamped

HOSTNAME = "nasavpns"

# HSV range for yellow
# RGB (200, 200, 70) -> HSV approx (30, 165, 200) in OpenCV scale
YELLOW_LOW  = np.array([25,  80, 100])
YELLOW_HIGH = np.array([40, 255, 255])

# Fixed total speed split between left and right wheels
SPEED      = 0.65   # base speed for both wheels
K_P        = 0.5    # how aggressively to redistribute speed between wheels
LEFT_TRIM  = -0.05  # negative = slow left wheel down to compensate stronger left motor
                    # tune this: if still drifting right, make more negative (-0.08, -0.10...)

pub = None


def drive(left, right):
    msg = WheelsCmdStamped()
    msg.header.stamp = rospy.Time.now()
    msg.vel_left  = float(np.clip(left  + LEFT_TRIM, 0.1, 1.0))
    msg.vel_right = float(np.clip(right,             0.1, 1.0))
    pub.publish(msg)


def cb_image(msg):
    img = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
    if img is None:
        drive(SPEED, SPEED)
        return

    h, w = img.shape[:2]

    # Bottom 40% only
    roi  = img[int(h * 0.60):, :]
    hsv  = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, YELLOW_LOW, YELLOW_HIGH)

    pts = cv2.findNonZero(mask)

    if pts is None or len(pts) < 20:
        # No yellow found — go straight at full speed
        drive(SPEED, SPEED)
        return

    # Centroid x normalized 0.0 (left) to 1.0 (right)
    cx = float(np.mean(pts[:, 0, 0])) / roi.shape[1]

    # error > 0 → yellow is left of center  → speed up right, slow left
    # error < 0 → yellow is right of center → speed up left, slow right
    error = cx - 0.5

    left  = SPEED + K_P * error
    right = SPEED - K_P * error

    drive(left, right)


if __name__ == '__main__':
    rospy.init_node('lane_follow', anonymous=True)

    pub = rospy.Publisher(
        f"/{HOSTNAME}/wheels_driver_node/wheels_cmd",
        WheelsCmdStamped,
        queue_size=1)

    rospy.Subscriber(
        f"/{HOSTNAME}/camera_node/image/compressed",
        CompressedImage,
        cb_image,
        queue_size=1,
        buff_size=2**24)

    rospy.spin()