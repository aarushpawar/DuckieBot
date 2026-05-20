#!/usr/bin/env python3
"""
simple_lane_follow.py - STRIPPED DOWN, DIRECT LINE FOLLOWER
Implements precise yellow-centering and white-line avoidance logic.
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

# Clean HSV color thresholds for track lane markings
YELLOW_LOW = np.array([14, 55, 55])
YELLOW_HIGH = np.array([42, 255, 255])
WHITE_LOW = np.array([0, 0, 150])
WHITE_HIGH = np.array([180, 60, 255])

# --- SPEED & TUNING CONTROLS ---
V_BASE = 0.50  # Clean, fast base velocity
K_YELLOW = 6.5  # Power of steering towards the yellow line
K_WHITE = 4.5  # Power of steering away from the white line
OMEGA_MAX = 4.0  # Limits steering velocity to prevent spinouts
DIST_THRESHOLD = 0.40  # Distance defining if white is "far" from yellow (~0.35 is normal)

# USER REQUIREMENT: Look strictly at the bottom 40% of the screen
ROI_TOP = 0.60
ROI_BOT = 1.00


class SimpleLaneFollower:
    def __init__(self):
        rospy.init_node('simple_lane_follow', anonymous=True)
        self.kin = self.load_kinematics()

        # Pure isolation: One publisher, one subscriber
        self.pub = rospy.Publisher(f"/{HOSTNAME}/wheels_driver_node/wheels_cmd", WheelsCmdStamped, queue_size=1)
        self.sub = rospy.Subscriber(f"/{HOSTNAME}/camera_node/image/compressed", CompressedImage, self.cb_image,
                                    queue_size=1, buff_size=2 ** 24)

        self.v_l_current = 0.0
        self.v_r_current = 0.0
        self.frame_count = 0

        rospy.loginfo("=" * 60)
        rospy.loginfo(" DIRECT WHEEL-DIFFERENTIAL LANE FOLLOWER RUNNING")
        rospy.loginfo(f" Looking at the bottom {(ROI_BOT - ROI_TOP) * 100}% of the screen.")
        rospy.loginfo("=" * 60)

    def load_kinematics(self):
        defaults = {"gain": 1.0, "trim": 0.0, "baseline": 0.1, "radius": 0.0318, "k": 27.0, "limit": 1.0}
        if os.path.exists(KIN_PATH):
            with open(KIN_PATH, 'r') as f:
                defaults.update(yaml.safe_load(f))
        return defaults

    def steer(self, v, omega):
        """Calculates wheel velocities. Positive Omega turns LEFT (Right wheel faster)."""
        k = self.kin['k']
        r = self.kin['radius']
        b = self.kin['baseline']
        g = self.kin['gain']
        t = self.kin['trim']

        # Wheel formulas: Positive omega subtracts from left, adds to right -> Right goes faster -> Turns Left
        v_l = (v - 0.5 * omega * b) / (r * k) * (g - t)
        v_r = (v + 0.5 * omega * b) / (r * k) * (g + t)

        # Apply clipping bounds
        self.v_l_current = float(np.clip(v_l, -self.kin['limit'], self.kin['limit']))
        self.v_r_current = float(np.clip(v_r, -self.kin['limit'], self.kin['limit']))

        msg = WheelsCmdStamped()
        msg.header.stamp = rospy.Time.now()
        msg.vel_left = self.v_l_current
        msg.vel_right = self.v_r_current
        self.pub.publish(msg)

    def get_centroid_x(self, mask, min_pixels=20):
        """Finds the horizontal average of a line mask."""
        pts = cv2.findNonZero(mask)
        if pts is None or len(pts) < min_pixels:
            return None, 0
        return float(np.mean(pts[:, 0, 0])) / mask.shape[1], len(pts)

    def cb_image(self, msg):
        self.frame_count += 1

        # 1. Decode frame and keep stable 320x240 resolution for accurate pixel counting
        img = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        img = cv2.resize(img, (320, 240))
        h, w = 240, 320

        # 2. Crop to the bottom 40% region of interest
        y1, y2 = int(h * ROI_TOP), int(h * ROI_BOT)
        roi = img[y1:y2, :]
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)

        # 3. Filter colors
        mask_y = cv2.inRange(hsv, YELLOW_LOW, YELLOW_HIGH)
        mask_w = cv2.inRange(hsv, WHITE_LOW, WHITE_HIGH)

        # Clean noise specks
        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))
        mask_y = cv2.morphologyEx(mask_y, cv2.MORPH_OPEN, kernel)
        mask_w = cv2.morphologyEx(mask_w, cv2.MORPH_OPEN, kernel)

        # 4. Extract line centers (0.0 = Far Left, 1.0 = Far Right)
        y_cx, y_px = self.get_centroid_x(mask_y)
        w_cx, w_px = self.get_centroid_x(mask_w)

        omega = 0.0
        v = V_BASE
        case = "LOST"
        track_dist = 0.0

        # 5. USER ROAD LOGIC PIPELINE
        if y_cx is not None:
            # Rule: Take center of yellow pixels and steer towards it (Target = 0.50)
            # If y_cx < 0.50 (yellow is on left), error_y is positive -> omega is positive -> Right wheel goes faster!
            error_y = 0.50 - y_cx
            omega = K_YELLOW * error_y
            case = "Y_CENTER"

            if w_cx is not None:
                track_dist = abs(w_cx - y_cx)

                if track_dist > DIST_THRESHOLD:
                    # Rule: If it is far from yellow, turn away from the white line
                    # White on right (w_cx > 0.5) -> error_w positive -> adds positive omega -> turns left (away from white)
                    error_w = w_cx - 0.50
                    omega += K_WHITE * error_w
                    case = "Y_CENTER_W_FAR"
                else:
                    # Rule: If it is close to the yellow line, we are good
                    case = "Y_CENTER_W_CLOSE"

        elif w_cx is not None:
            # Rule: If yellow line isn't there, turn away from the white line
            error_w = w_cx - 0.50
            omega = K_WHITE * error_w
            case = "NO_YELLOW_W_AVOID"
            v = V_BASE * 0.8  # Safe speed reduction while recovering yellow

        else:
            # Robust Fallback: Drive straight forward smoothly to find line instead of stalling/spinning
            omega = 0.0
            v = 0.30
            case = "FORWARD_SEARCH"

        # 6. Clip steering and drive
        omega = float(np.clip(omega, -OMEGA_MAX, OMEGA_MAX))
        self.steer(v, omega)

        # 7. Print continuous telemetry to the terminal
        self._print_telemetry(case, y_cx, w_cx, track_dist, omega, v)

    def _print_telemetry(self, case, y_cx, w_cx, dist, omega, v):
        width = 30
        bar = [" "] * width
        bar[width // 2] = "+"

        if y_cx is not None: bar[int(np.clip(y_cx, 0, 1) * (width - 1))] = "Y"
        if w_cx is not None: bar[int(np.clip(w_cx, 0, 1) * (width - 1))] = "W"

        print(
            f"\r[{''.join(bar)}] Mode: {case:19} | Y_Cent: {y_cx if y_cx else 0.0:.2f} | W_Cent: {w_cx if w_cx else 0.0:.2f} | Dist: {dist:.2f} | Omega: {omega:+.2f} | vL: {self.v_l_current:+.2f} vR: {self.v_r_current:+.2f} ",
            end="", flush=True)


if __name__ == '__main__':
    try:
        SimpleLaneFollower()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass