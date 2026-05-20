#!/usr/bin/env python3
"""
simple_lane_follow.py - Isolated Lane Follower for Duckiebot DB21J.
Implements specific yellow-centering and white-line distance avoidance logic.
"""

import rospy
import cv2
import numpy as np
import yaml
import os
from sensor_msgs.msg import CompressedImage
from duckietown_msgs.msg import WheelsCmdStamped

# --- CONFIGURATION ---
HOSTNAME = "nasavpns"
KIN_PATH = f"/data/config/calibrations/kinematics/{HOSTNAME}.yaml"

# Robust HSV thresholds to prevent losing lines under track glare
YELLOW_LOW = np.array([10, 50, 50])
YELLOW_HIGH = np.array([45, 255, 255])
WHITE_LOW = np.array([0, 0, 140])
WHITE_HIGH = np.array([180, 70, 255])

# --- CONTROL TUNING ---
V_BASE = 0.60  # Base forward speed
K_YELLOW = 6.5  # Strength of pull toward the center yellow line
K_WHITE = 5.0  # Strength of push away from the white line
OMEGA_MAX = 5.0  # Maximum steering speed limit

# Distance threshold defining if white line is "far" from yellow line
# When perfectly centered, distance is normally ~0.35. If it exceeds 0.42, it's considered far.
DIST_THRESHOLD = 0.42

# SPECIFIC REQUIREMENT: Look strictly at the bottom 35% of the screen
ROI_TOP = 0.65
ROI_BOT = 1.00


class SimpleLaneFollower:
    def __init__(self):
        rospy.init_node('simple_lane_follow', anonymous=True)
        self.kin = self.load_kinematics()

        self.pub = rospy.Publisher(f"/{HOSTNAME}/wheels_driver_node/wheels_cmd", WheelsCmdStamped, queue_size=1)
        self.sub = rospy.Subscriber(f"/{HOSTNAME}/camera_node/image/compressed", CompressedImage, self.cb_image,
                                    queue_size=1, buff_size=2 ** 24)

        self.v_l_current = 0.0
        self.v_r_current = 0.0

        rospy.loginfo("=" * 60)
        rospy.loginfo(" CUSTOM GEOMETRY LANE FOLLOWER RUNNING")
        rospy.loginfo(f" Looking at bottom {(ROI_BOT - ROI_TOP) * 100}% of screen.")
        rospy.loginfo("=" * 60)

    def load_kinematics(self):
        defaults = {"gain": 1.0, "trim": 0.0, "baseline": 0.1, "radius": 0.0318, "k": 27.0, "limit": 1.0}
        if os.path.exists(KIN_PATH):
            with open(KIN_PATH, 'r') as f:
                defaults.update(yaml.safe_load(f))
        return defaults

    def steer(self, v, omega):
        k = self.kin['k']
        r = self.kin['radius']
        b = self.kin['baseline']
        g = self.kin['gain']
        t = self.kin['trim']

        v_l = (v - 0.5 * omega * b) / (r * k) * (g - t)
        v_r = (v + 0.5 * omega * b) / (r * k) * (g + t)

        # Prevent stalling out by enforcing a minimum wheel velocity command when moving
        if v > 0.01:
            if abs(v_l) < 0.22: v_l = np.sign(v_l) * 0.22 if v_l != 0 else 0.22
            if abs(v_r) < 0.22: v_r = np.sign(v_r) * 0.22 if v_r != 0 else 0.22

        self.v_l_current = float(np.clip(v_l, -self.kin['limit'], self.kin['limit']))
        self.v_r_current = float(np.clip(v_r, -self.kin['limit'], self.kin['limit']))

        msg = WheelsCmdStamped()
        msg.header.stamp = rospy.Time.now()
        msg.vel_left = self.v_l_current
        msg.vel_right = self.v_r_current
        self.pub.publish(msg)

    def get_centroid(self, mask):
        pts = cv2.findNonZero(mask)
        if pts is None or len(pts) < 25:  # Filter out minor pixel specks
            return None
        return float(np.mean(pts[:, 0, 0])) / mask.shape[1]

    def cb_image(self, msg):
        img = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        img = cv2.resize(img, (160, 120))
        h, w = 120, 160

        # Crop to the exact bottom region specified
        y1, y2 = int(h * ROI_TOP), int(h * ROI_BOT)
        roi = img[y1:y2, :]
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)

        mask_y = cv2.inRange(hsv, YELLOW_LOW, YELLOW_HIGH)
        mask_w = cv2.inRange(hsv, WHITE_LOW, WHITE_HIGH)

        y_cx = self.get_centroid(mask_y)
        w_cx = self.get_centroid(mask_w)

        omega = 0.0
        v = V_BASE
        case = "LOST"
        calculated_dist = 0.0

        # --- LOGIC IMPLEMENTATION ---
        if y_cx is not None:
            # 1. Take center of yellow pixels and steer towards it (Target = 0.50)
            error_y = 0.50 - y_cx
            omega_y = K_YELLOW * error_y
            omega = omega_y

            if w_cx is not None:
                calculated_dist = abs(w_cx - y_cx)

                if calculated_dist > DIST_THRESHOLD:
                    # 2. If it is FAR from the yellow line, turn AWAY from the white line
                    # (w_cx - 0.5) generates +omega (turn Left) if white is on right, -omega (turn Right) if white is on left
                    omega_w = K_WHITE * (w_cx - 0.50)
                    omega = omega_y + omega_w
                    case = "Y_CENTER_W_FAR"
                else:
                    # 3. If it is CLOSE to the yellow line, we are good (just use yellow tracking)
                    case = "Y_CENTER_W_CLOSE"
            else:
                case = "Y_CENTER_ONLY"

        elif w_cx is not None:
            # 4. If the yellow line isn't there, turn AWAY from the white line
            omega = K_WHITE * (w_cx - 0.50)
            case = "NO_YELLOW_W_AVOID"
            v = V_BASE * 0.8  # Slight speed reduction for safety while searching for yellow

        else:
            # Complete blackout fallback: drift in a gentle circle rather than shutting down
            omega = 1.5
            v = 0.28
            case = "BLIND_SEARCH"

        # Clip steering limits
        omega = float(np.clip(omega, -OMEGA_MAX, OMEGA_MAX))

        # Dynamic speed reduction during sharp angular corrections
        v_final = max(0.25, v * (1.0 - 0.12 * abs(omega)))

        self.steer(v_final, omega)
        self._print_debug(case, y_cx, w_cx, calculated_dist, omega, v_final)

    def _print_debug(self, case, y_cx, w_cx, dist, omega, v):
        # Continuous ASCII visualizer feed
        width = 30
        bar = [" "] * width
        bar[width // 2] = "+"

        if y_cx is not None: bar[int(np.clip(y_cx, 0, 1) * (width - 1))] = "Y"
        if w_cx is not None: bar[int(np.clip(w_cx, 0, 1) * (width - 1))] = "W"

        print(
            f"\r[{'严格'.join(bar) if False else ''.join(bar)}] {case:18} | Y:{'Y' if y_cx else 'N'} W:{'Y' if w_cx else 'N'} | Dist:{dist:.2f} | Omega:{omega:+.2f} | vL:{self.v_l_current:+.2f} vR:{self.v_r_current:+.2f} ",
            end="", flush=True)


if __name__ == '__main__':
    try:
        follower = SimpleLaneFollower()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass