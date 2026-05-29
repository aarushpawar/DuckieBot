#!/usr/bin/env python3
"""
lane_follow.py - Minimal yellow line follower for Duckiebot DB21J.
Uses bottom 40% of camera image only. Run with:
  dts devel run -f -H <ip_address>
"""

import sys
import rospy
import cv2
import numpy as np
from sensor_msgs.msg import CompressedImage
from duckietown_msgs.msg import WheelsCmdStamped

# Force unbuffered stdout so prints show up immediately in dts devel run -f
sys.stdout = open('/dev/stdout', 'w', buffering=1)

HOSTNAME = "nasavpns"

# HSV range for yellow
# RGB (200, 200, 70) → HSV approx (30, 165, 200) in OpenCV scale
YELLOW_LOW  = np.array([25,  80, 100])
YELLOW_HIGH = np.array([40, 255, 255])

# Driving params
V_BASE    = 0.30   # forward speed
K_P       = 3.0    # steering gain
OMEGA_MAX = 2.5    # max turn rate

# Print debug every N frames
DEBUG_EVERY_N = 15

# Global frame counter
frame_count = 0

# Global publisher (set in main)
pub = None


def drive(v, omega):
    """Send wheel commands. Duckietown: positive omega = turn left."""
    v_l = v - omega * 0.1
    v_r = v + omega * 0.1

    msg = WheelsCmdStamped()
    msg.header.stamp = rospy.Time.now()
    msg.vel_left  = float(np.clip(v_l, -1.0, 1.0))
    msg.vel_right = float(np.clip(v_r, -1.0, 1.0))
    pub.publish(msg)


def cb_image(msg):
    global frame_count
    frame_count += 1

    # 1. Decode image
    img = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
    if img is None:
        print(f"[{frame_count}] ERROR: failed to decode image", flush=True)
        return

    h, w = img.shape[:2]

    # 2. Crop to bottom 40% only
    roi = img[int(h * 0.60):h, 0:w]
    roi_h, roi_w = roi.shape[:2]

    # 3. Convert to HSV and threshold for yellow
    hsv  = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, YELLOW_LOW, YELLOW_HIGH)

    # 4. Sample center patch HSV for diagnostics
    ph, pw = roi_h // 2, roi_w // 2
    patch = hsv[max(0, ph-5):ph+5, max(0, pw-5):pw+5]
    avg_hsv = np.mean(patch.reshape(-1, 3), axis=0)

    # 5. Count yellow pixels and find centroid
    pts = cv2.findNonZero(mask)
    yellow_px = len(pts) if pts is not None else 0

    if yellow_px < 20:
        # No yellow — stop in place
        drive(0.0, 0.0)
        if frame_count % DEBUG_EVERY_N == 0:
            print(f"[{frame_count}] NO YELLOW | px=0 "
                  f"| patch_hsv=({avg_hsv[0]:.0f},{avg_hsv[1]:.0f},{avg_hsv[2]:.0f})",
                  flush=True)
        return

    # 6. Centroid x, normalized 0.0 (left) to 1.0 (right)
    cx_norm = float(np.mean(pts[:, 0, 0])) / roi_w

    # 7. Steering
    # error > 0 → yellow is left of center  → turn left  → positive omega
    # error < 0 → yellow is right of center → turn right → negative omega
    error = 0.5 - cx_norm
    omega = float(np.clip(K_P * error, -OMEGA_MAX, OMEGA_MAX))

    # 8. Drive
    drive(V_BASE, omega)

    # 9. Debug output
    if frame_count % DEBUG_EVERY_N == 0:
        if omega > 0.05:
            direction = "LEFT"
        elif omega < -0.05:
            direction = "RIGHT"
        else:
            direction = "STRAIGHT"
        print(f"[{frame_count}] "
              f"cx={cx_norm:.3f} "
              f"err={error:+.3f} "
              f"omega={omega:+.3f} ({direction}) "
              f"px={yellow_px} "
              f"patch_hsv=({avg_hsv[0]:.0f},{avg_hsv[1]:.0f},{avg_hsv[2]:.0f})",
              flush=True)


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

    print("=" * 50, flush=True)
    print(f"Lane follower started on: {HOSTNAME}", flush=True)
    print(f"Yellow HSV low:  {YELLOW_LOW.tolist()}", flush=True)
    print(f"Yellow HSV high: {YELLOW_HIGH.tolist()}", flush=True)
    print(f"V_BASE={V_BASE}  K_P={K_P}  OMEGA_MAX={OMEGA_MAX}", flush=True)
    print("=" * 50, flush=True)

    rospy.spin()