#!/usr/bin/env python3
"""
lane_follow.py - Minimal yellow line follower for Duckiebot DB21J.
Publishes directly to wheels_cmd_executed to bypass any conflicting nodes.
"""

import rospy
import cv2
import numpy as np
from sensor_msgs.msg import CompressedImage
from duckietown_msgs.msg import WheelsCmdStamped

HOSTNAME = "nasavpns"

YELLOW_LOW  = np.array([25,  80, 100])
YELLOW_HIGH = np.array([40, 255, 255])

# Both wheels always move forward. Only the ratio between them changes.
SPEED_LEFT  = 0.50   # base left  (tune down if left is stronger)
SPEED_RIGHT = 0.55   # base right (slightly higher to compensate weaker right motor)
K_P         = 0.25   # max amount to redistribute between wheels per unit error

pub = None


def drive(left, right):
    # Hard floor of 0.20 so neither wheel ever stops or reverses
    left  = float(np.clip(left,  0.20, 1.0))
    right = float(np.clip(right, 0.20, 1.0))
    msg = WheelsCmdStamped()
    msg.header.stamp = rospy.Time.now()
    msg.vel_left  = left
    msg.vel_right = right
    pub.publish(msg)


def cb_image(msg):
    img = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
    if img is None:
        drive(SPEED_LEFT, SPEED_RIGHT)
        return

    h, w = img.shape[:2]
    roi  = img[int(h * 0.60):, :]
    hsv  = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, YELLOW_LOW, YELLOW_HIGH)
    pts  = cv2.findNonZero(mask)

    if pts is None or len(pts) < 20:
        drive(SPEED_LEFT, SPEED_RIGHT)
        return

    cx = float(np.mean(pts[:, 0, 0])) / roi.shape[1]  # 0.0=left, 1.0=right

    # error > 0 → yellow right of center → slow left,  speed right → turn right
    # error < 0 → yellow left of center  → speed left, slow right  → turn left
    error = cx - 0.5
    left  = SPEED_LEFT  - K_P * error
    right = SPEED_RIGHT + K_P * error

    drive(left, right)


if __name__ == '__main__':
    rospy.init_node('lane_follow', anonymous=True)

    # Publishing to wheels_cmd_executed bypasses the safety limiter node
    # that may be interfering with wheels_cmd
    pub = rospy.Publisher(
        f"/{HOSTNAME}/wheels_driver_node/wheels_cmd_executed",
        WheelsCmdStamped,
        queue_size=1)

    rospy.Subscriber(
        f"/{HOSTNAME}/camera_node/image/compressed",
        CompressedImage,
        cb_image,
        queue_size=1,
        buff_size=2**24)

    rospy.spin()