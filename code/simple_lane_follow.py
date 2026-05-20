#!/usr/bin/env python3
"""
simple_lane_follow.py - Robust lane follower for Duckiebot DB21J.
Uses yellow center line as primary, white right line as secondary,
and blends both for stable straight + corner behavior.
"""

import rospy
import cv2
import numpy as np
import yaml
import os
from sensor_msgs.msg import CompressedImage
from duckietown_msgs.msg import WheelsCmdStamped
from apriltag_ros.msg import AprilTagDetectionArray
from sensor_msgs.msg import Range

# --- CONFIGURATION ---
HOSTNAME = "nasavpns"
KIN_PATH = f"/data/config/calibrations/kinematics/{HOSTNAME}.yaml"

# HSV — loosened to catch yellow/white in varied lighting
YELLOW_LOW  = np.array([15,  60,  60])
YELLOW_HIGH = np.array([40, 255, 255])
WHITE_LOW   = np.array([0,   0,  150])
WHITE_HIGH  = np.array([180, 60, 255])

# ToF obstacle detection
TOF_STOP_DIST        = 0.25
DUCKIE_STOP_DURATION = 1.5
DUCKIE_COOLDOWN      = 3.0

# April tag stop sign
STOP_TAG_ID  = 25
STOP_DURATION = 2.0
TAG_COOLDOWN  = 5.0

# --- CONTROL PARAMS ---
V_BASE    = 0.32     # Forward speed on straights
V_TURN    = 0.20     # Speed during sharp turns / recovery
OMEGA_MAX = 3.5      # Hard clamp on steering

# Lane geometry targets
# On a straight: yellow centroid sits ~30% from left, right white ~85% from left
# We steer to maintain BOTH these targets simultaneously.
YELLOW_TARGET     = 0.30   # where we want yellow centroid (fraction of width)
WHITE_RIGHT_TARGET = 0.82  # where we want the right white centroid

# Gains
K_YELLOW = 5.0   # gain on yellow error
K_WHITE  = 2.5   # gain on white error (secondary correction)

# How much weight to give white vs yellow when both visible
# 0.0 = pure yellow, 1.0 = pure white
WHITE_BLEND = 0.30

# Smoothing
OMEGA_ALPHA = 0.50   # low-pass filter (higher = smoother but slower response)

# ROI: use TWO horizontal bands
# NEAR band: close to bot — good for straights
# FAR band:  further ahead  — good for anticipating corners
ROI_NEAR_TOP = 0.65
ROI_NEAR_BOT = 0.90
ROI_FAR_TOP  = 0.40
ROI_FAR_BOT  = 0.65

# How much to weight the far band in steering (0=near only, 1=far only)
FAR_WEIGHT = 0.35


class SimpleLaneFollower:
    def __init__(self):
        rospy.init_node('simple_lane_follow', anonymous=True)
        self.kin = self.load_kinematics()

        self.pub = rospy.Publisher(
            f"/{HOSTNAME}/wheels_driver_node/wheels_cmd",
            WheelsCmdStamped, queue_size=1)
        self.sub = rospy.Subscriber(
            f"/{HOSTNAME}/camera_node/image/compressed",
            CompressedImage, self.cb_image,
            queue_size=1, buff_size=2**24)
        self.tag_sub = rospy.Subscriber(
            f"/{HOSTNAME}/apriltag_detector_node/detections",
            AprilTagDetectionArray, self.cb_tags, queue_size=1)
        self.tof_sub = rospy.Subscriber(
            f"/{HOSTNAME}/front_center_tof_driver_node/range",
            Range, self.cb_tof, queue_size=1)

        self.omega_filtered    = 0.0
        self.stop_until        = rospy.Time(0)
        self.last_tag_stop     = rospy.Time(0)
        self.tof_range         = None
        self.duckie_stop_until = rospy.Time(0)
        self.last_duckie_stop  = rospy.Time(0)

        rospy.loginfo("Lane Follower ready — waiting for images...")

    # ------------------------------------------------------------------
    def load_kinematics(self):
        defaults = {"gain": 1.0, "trim": 0.0, "baseline": 0.1,
                    "radius": 0.0318, "k": 27.0, "limit": 1.0}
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

        msg = WheelsCmdStamped()
        msg.header.stamp = rospy.Time.now()
        msg.vel_left  = float(np.clip(v_l, -self.kin['limit'], self.kin['limit']))
        msg.vel_right = float(np.clip(v_r, -self.kin['limit'], self.kin['limit']))
        self.pub.publish(msg)

    # ------------------------------------------------------------------
    def get_centroid_x(self, mask, min_pixels=20):
        """Return centroid x as fraction [0,1], or None if insufficient pixels."""
        pts = cv2.findNonZero(mask)
        if pts is None or len(pts) < min_pixels:
            return None
        return float(np.mean(pts[:, 0, 0])) / mask.shape[1]

    def get_band_centroids(self, img, y_top_frac, y_bot_frac):
        """Extract yellow and white centroids from a horizontal ROI band."""
        h, w = img.shape[:2]
        y1, y2 = int(h * y_top_frac), int(h * y_bot_frac)
        roi = img[y1:y2, :]
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)

        mask_y = cv2.inRange(hsv, YELLOW_LOW,  YELLOW_HIGH)
        mask_w = cv2.inRange(hsv, WHITE_LOW,   WHITE_HIGH)

        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))
        mask_y = cv2.morphologyEx(mask_y, cv2.MORPH_OPEN, kernel)
        mask_w = cv2.morphologyEx(mask_w, cv2.MORPH_OPEN, kernel)

        # For white: only consider right half of image (ignore left white edge)
        half = w // 2
        mask_w[:, :half] = 0

        return self.get_centroid_x(mask_y), self.get_centroid_x(mask_w)

    # ------------------------------------------------------------------
    def cb_tags(self, msg):
        now = rospy.Time.now()
        if now < self.stop_until:
            return
        if (now - self.last_tag_stop).to_sec() < TAG_COOLDOWN:
            return
        for det in msg.detections:
            if det.id[0] == STOP_TAG_ID:
                rospy.loginfo("Stop tag — halting.")
                self.stop_until    = now + rospy.Duration(STOP_DURATION)
                self.last_tag_stop = now
                break

    def cb_tof(self, msg):
        self.tof_range = msg.range

    # ------------------------------------------------------------------
    def cb_image(self, msg):
        img = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        img = cv2.resize(img, (320, 240))

        # ToF check
        now = rospy.Time.now()
        if self.tof_range is not None and self.tof_range < TOF_STOP_DIST:
            if (now - self.last_duckie_stop).to_sec() > DUCKIE_COOLDOWN:
                self.duckie_stop_until = now + rospy.Duration(DUCKIE_STOP_DURATION)
                self.last_duckie_stop  = now

        # Hard stops
        if now < self.stop_until or now < self.duckie_stop_until:
            self.steer(0.0, 0.0)
            tag = "STOP_TAG" if now < self.stop_until else "STOP_TOF"
            self.draw_telemetry(tag, None, None, 0.0)
            return

        # Get centroids from near and far bands
        y_near, w_near = self.get_band_centroids(img, ROI_NEAR_TOP, ROI_NEAR_BOT)
        y_far,  w_far  = self.get_band_centroids(img, ROI_FAR_TOP,  ROI_FAR_BOT)

        # Blend near and far (weighted average, ignore None)
        y_cx = self._blend(y_near, y_far, FAR_WEIGHT)
        w_cx = self._blend(w_near, w_far, FAR_WEIGHT)

        # ---- Steering decision ----
        omega_raw = 0.0
        v         = V_BASE
        case      = "LOST"

        if y_cx is not None and w_cx is not None:
            # Best case: both lines visible — blend corrections
            y_err = YELLOW_TARGET     - y_cx   # +ve = yellow too far right → turn left
            w_err = WHITE_RIGHT_TARGET - w_cx   # +ve = white too far left  → turn left
            omega_raw = K_YELLOW * y_err * (1 - WHITE_BLEND) + K_WHITE * w_err * WHITE_BLEND
            case  = "BOTH_LINES"

        elif y_cx is not None:
            # Only yellow visible (common on straights with faded white)
            y_err = YELLOW_TARGET - y_cx
            omega_raw = K_YELLOW * y_err
            case  = "YELLOW_ONLY"

        elif w_cx is not None:
            # Only right white line visible — maintain it near target
            w_err = WHITE_RIGHT_TARGET - w_cx
            omega_raw = K_WHITE * w_err * 1.5
            v     = V_TURN
            case  = "WHITE_ONLY"

        else:
            # Completely lost — turn in last known direction slowly
            omega_raw = np.sign(self.omega_filtered) * 1.5
            v         = 0.10
            case      = "LOST"

        # Clamp, filter, speed scaling
        omega_raw = float(np.clip(omega_raw, -OMEGA_MAX, OMEGA_MAX))
        self.omega_filtered = (OMEGA_ALPHA * self.omega_filtered
                               + (1.0 - OMEGA_ALPHA) * omega_raw)

        # Reduce speed in sharp turns
        turn_factor = max(0.45, 1.0 - 0.20 * abs(self.omega_filtered))
        v *= turn_factor

        self.steer(v, self.omega_filtered)
        self.draw_telemetry(case, y_cx, w_cx, self.omega_filtered)

    # ------------------------------------------------------------------
    def _blend(self, near, far, far_weight):
        """Weighted blend of two centroid values, handling None gracefully."""
        if near is not None and far is not None:
            return near * (1 - far_weight) + far * far_weight
        return near if near is not None else far  # whichever exists

    def draw_telemetry(self, case, y, w, omega):
        width = 50
        bar   = [" "] * width
        bar[int(YELLOW_TARGET      * (width - 1))] = "y"   # yellow target
        bar[int(WHITE_RIGHT_TARGET * (width - 1))] = "w"   # white target

        if y is not None:
            bar[int(np.clip(y, 0, 1) * (width - 1))] = "Y"
        if w is not None:
            bar[int(np.clip(w, 0, 1) * (width - 1))] = "W"

        print(f"\r[{''.join(bar)}] {case:12} ω={omega:+.2f}", end="", flush=True)


if __name__ == '__main__':
    try:
        SimpleLaneFollower()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass