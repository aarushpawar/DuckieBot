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
# RGB (200, 200, 70) → OpenCV HSV approx (30, 165, 200)
# Ranges are loosened slightly to handle lighting variation
YELLOW_LOW  = np.array([25,  80, 100])
YELLOW_HIGH = np.array([40, 255, 255])

# --- Driving params ---
V_BASE    = 0.30
K_P       = 3.0
OMEGA_MAX = 2.5

# Print debug every N frames
DEBUG_EVERY_N = 15


def drive(pub, v, omega):
    v_l = v - omega * 0.1
    v_r = v + omega * 0.1
    msg = WheelsCmdStamped()
    msg.header.stamp = rospy.Time.now()
    msg.vel_left  = float(np.clip(v_l, -1.0, 1.0))
    msg.vel_right = float(np.clip(v_r, -1.0, 1.0))
    pub.publish(msg)


frame_count = 0

def cb_image(msg, pub):
    global frame_count
    frame_count += 1

    # 1. Decode
    img = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
    h, w = img.shape[:2]

    # 2. Crop to bottom 40%
    roi = img[int(h * 0.60):, :]
    roi_h, roi_w = roi.shape[:2]

    # 3. HSV threshold for yellow
    hsv  = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, YELLOW_LOW, YELLOW_HIGH)

    # 4. Sample the actual HSV of the center-bottom patch so we can verify
    #    what the camera is actually seeing (printed every DEBUG_EVERY_N frames)
    sample_patch = hsv[roi_h//2:roi_h//2+10, roi_w//2-5:roi_w//2+5]
    avg_hsv = np.mean(sample_patch.reshape(-1, 3), axis=0)

    # 5. Find yellow centroid
    pts = cv2.findNonZero(mask)
    yellow_px = len(pts) if pts is not None else 0

    if yellow_px < 20:
        drive(pub, 0.0, 0.0)
        if frame_count % DEBUG_EVERY_N == 0:
            print(f"[{frame_count}] NO YELLOW | pixels=0 | "
                  f"patch_hsv=({avg_hsv[0]:.0f}, {avg_hsv[1]:.0f}, {avg_hsv[2]:.0f})")
        return

    cx_norm = float(np.mean(pts[:, 0, 0])) / roi_w

    # 6. Steer toward yellow center
    error = cx_norm - 0.5          # +ve = yellow right of center
    omega = float(np.clip(-K_P * error, -OMEGA_MAX, OMEGA_MAX))

    drive(pub, V_BASE, omega)

    # 7. Debug every N frames
    if frame_count % DEBUG_EVERY_N == 0:
        direction = "RIGHT" if omega < 0 else "LEFT " if omega > 0 else "STRAIGHT"
        print(f"[{frame_count}] OK "
              f"| cx={cx_norm:.3f} err={error:+.3f} "
              f"| omega={omega:+.3f} ({direction}) "
              f"| yellow_px={yellow_px} "
              f"| patch_hsv=({avg_hsv[0]:.0f},{avg_hsv[1]:.0f},{avg_hsv[2]:.0f})")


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

    print("=" * 50)
    print(f"Lane follower started on {HOSTNAME}")
    print(f"Yellow HSV range: {YELLOW_LOW} → {YELLOW_HIGH}")
    print(f"V_BASE={V_BASE}  K_P={K_P}  OMEGA_MAX={OMEGA_MAX}")
    print("=" * 50)

    rospy.spin()