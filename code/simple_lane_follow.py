#!/usr/bin/env python3
"""
simple_lane_follow.py - A simplified, robust lane follower for Duckiebot DB21J.
Follows the yellow center line while using white lines as boundaries.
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

# HSV Thresholds — tweak S/V lower bounds if lighting is dim
YELLOW_LOW  = np.array([18,  80,  80])
YELLOW_HIGH = np.array([38, 255, 255])
WHITE_LOW   = np.array([0,   0,  160])
WHITE_HIGH  = np.array([180, 60, 255])

# ToF obstacle detection
TOF_STOP_DIST    = 0.25   # meters; stop if object closer than this
DUCKIE_STOP_DURATION = 1.5
DUCKIE_COOLDOWN  = 3.0

# April tag stop sign
STOP_TAG_ID      = 25
STOP_DURATION    = 2.0
TAG_COOLDOWN     = 5.0

# --- CONTROL PARAMS ---
V_BASE  = 0.35    # Base forward velocity (was 0.15 — too slow)
V_TURN  = 0.22    # Speed during white-only recovery turns
OMEGA_MAX = 4.0   # Clamp steering output

# Yellow line setpoint: we want yellow centroid at ~35% from left.
# Yellow is the CENTER line, so it should appear on the left portion of our lane.
YELLOW_SETPOINT = 0.35   # target x position (fraction of width)
K_P_YELLOW = 6.5         # proportional gain on yellow error

# White boundary: right white line should stay near right edge.
# If it drifts inward (< WHITE_RIGHT_MIN), push left.
WHITE_RIGHT_MIN = 0.65

# ROI: use a taller band lower in the image for better close-range detection
ROI_TOP = 0.45
ROI_BOT = 0.85

# Low-pass filter on omega to smooth jitter
OMEGA_ALPHA = 0.55   # 0=no filtering, 1=full filtering (previous value)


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
    def get_centroid_x(self, mask):
        """Return centroid x as fraction [0,1], or None if no pixels."""
        pts = cv2.findNonZero(mask)
        if pts is None or len(pts) < 15:   # raised min pixel threshold
            return None
        return float(np.mean(pts[:, 0, 0])) / mask.shape[1]

    # ------------------------------------------------------------------
    def cb_tags(self, msg):
        now = rospy.Time.now()
        if now < self.stop_until:
            return
        if (now - self.last_tag_stop).to_sec() < TAG_COOLDOWN:
            return
        for det in msg.detections:
            if det.id[0] == STOP_TAG_ID:
                rospy.loginfo("Stop tag detected — stopping.")
                self.stop_until    = now + rospy.Duration(STOP_DURATION)
                self.last_tag_stop = now
                break

    def cb_tof(self, msg):
        self.tof_range = msg.range

    # ------------------------------------------------------------------
    def cb_image(self, msg):
        # Decode
        img = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        img = cv2.resize(img, (320, 240))
        h, w = 240, 320

        # ROI
        y1, y2 = int(h * ROI_TOP), int(h * ROI_BOT)
        roi = img[y1:y2, :]
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)

        mask_y = cv2.inRange(hsv, YELLOW_LOW,  YELLOW_HIGH)
        mask_w = cv2.inRange(hsv, WHITE_LOW,   WHITE_HIGH)

        # Morphological cleanup to reduce noise
        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))
        mask_y = cv2.morphologyEx(mask_y, cv2.MORPH_OPEN,  kernel)
        mask_w = cv2.morphologyEx(mask_w, cv2.MORPH_OPEN,  kernel)

        y_cx = self.get_centroid_x(mask_y)
        w_cx = self.get_centroid_x(mask_w)

        # ---- Steering logic ----
        now = rospy.Time.now()

        # ToF obstacle check
        if self.tof_range is not None and self.tof_range < TOF_STOP_DIST:
            if (now - self.last_duckie_stop).to_sec() > DUCKIE_COOLDOWN:
                self.duckie_stop_until = now + rospy.Duration(DUCKIE_STOP_DURATION)
                self.last_duckie_stop  = now

        # Hard stops override everything
        if now < self.stop_until or now < self.duckie_stop_until:
            self.steer(0.0, 0.0)
            tag = "STOP_TAG" if now < self.stop_until else "STOP_TOF"
            self.draw_telemetry(tag, y_cx, w_cx, 0.0)
            return

        omega_raw = 0.0
        case      = "LOST"
        v         = 0.0

        if y_cx is not None:
            # Primary: center on yellow line
            # error > 0  → yellow is right of setpoint → turn left (negative omega)
            # error < 0  → yellow is left  of setpoint → turn right (positive omega)
            error     = YELLOW_SETPOINT - y_cx   # negative = yellow too far left
            omega_raw = error * K_P_YELLOW        # steer toward setpoint
            case      = "FOLLOW_YELLOW"
            v         = V_BASE

            # Soft boundary: if right white line creeps inward, nudge left
            if w_cx is not None and w_cx < WHITE_RIGHT_MIN:
                nudge      = (WHITE_RIGHT_MIN - w_cx) * 3.0
                omega_raw -= nudge   # push left (away from right wall)

        elif w_cx is not None:
            # Recovery: only white visible
            # If white is on the right half → we're too far right → turn left
            # If white is on the left  half → we're too far left  → turn right
            if w_cx > 0.5:
                omega_raw = -2.5   # turn left
            else:
                omega_raw =  2.5   # turn right
            case = "WHITE_RECOVERY"
            v    = V_TURN

        else:
            # Completely lost — crawl forward, no steer
            omega_raw = 0.0
            case      = "LOST"
            v         = 0.08

        # Clamp and low-pass filter omega
        omega_raw      = float(np.clip(omega_raw, -OMEGA_MAX, OMEGA_MAX))
        self.omega_filtered = (OMEGA_ALPHA * self.omega_filtered
                               + (1.0 - OMEGA_ALPHA) * omega_raw)

        # Reduce speed proportionally to turn sharpness
        v *= max(0.4, 1.0 - 0.18 * abs(self.omega_filtered))

        self.steer(v, self.omega_filtered)
        self.draw_telemetry(case, y_cx, w_cx, self.omega_filtered)

    # ------------------------------------------------------------------
    def draw_telemetry(self, case, y, w, omega):
        width = 50
        bar   = [" "] * width
        bar[int(YELLOW_SETPOINT * (width - 1))] = "+"   # setpoint marker

        if y is not None:
            bar[int(np.clip(y, 0, 1) * (width - 1))] = "Y"
        if w is not None:
            bar[int(np.clip(w, 0, 1) * (width - 1))] = "W"

        print(f"\r[{''.join(bar)}] {case:18} ω={omega:+.2f}", end="", flush=True)


if __name__ == '__main__':
    try:
        SimpleLaneFollower()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass