#!/usr/bin/env python3
"""
simple_lane_follow.py - Robust lane follower for Duckiebot DB21J.
Strategy: keep yellow line centered. Never touch white lines.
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

# HSV thresholds
YELLOW_LOW  = np.array([15,  60,  60])
YELLOW_HIGH = np.array([40, 255, 255])
WHITE_LOW   = np.array([0,   0,  150])
WHITE_HIGH  = np.array([180, 60, 255])

# ToF obstacle detection
TOF_STOP_DIST        = 0.25
DUCKIE_STOP_DURATION = 1.5
DUCKIE_COOLDOWN      = 3.0

# April tag stop sign
STOP_TAG_ID   = 25
STOP_DURATION = 2.0
TAG_COOLDOWN  = 5.0

# --- CONTROL PARAMS ---
V_BASE    = 0.32
V_TURN    = 0.20
OMEGA_MAX = 3.5

# Yellow target: center of image (0.5 = perfectly centered)
YELLOW_TARGET = 0.50
K_YELLOW      = 5.5    # proportional gain on yellow centering error

# White line emergency avoidance
# If white centroid is detected within this margin from either edge, steer away hard
WHITE_MARGIN  = 0.25   # if white appears in inner 25% from either side, it's too close
K_WHITE_AVOID = 4.0    # how hard to push away from white

# ROI bands — heavily biased toward close range
ROI_NEAR_TOP = 0.72    # primary band: very close to bot
ROI_NEAR_BOT = 0.92
ROI_FAR_TOP  = 0.52    # secondary band: only used to blend lightly
ROI_FAR_BOT  = 0.72

FAR_WEIGHT = 0.15      # 15% far, 85% near

# Smoothing
OMEGA_ALPHA = 0.45

# Debug: print full debug line every N frames
DEBUG_EVERY_N = 10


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
        self.frame_count       = 0

        rospy.loginfo("=" * 60)
        rospy.loginfo("Lane Follower starting up")
        rospy.loginfo(f"  Yellow target:  {YELLOW_TARGET} (centered)")
        rospy.loginfo(f"  ROI near band:  {ROI_NEAR_TOP:.0%} – {ROI_NEAR_BOT:.0%} of image height")
        rospy.loginfo(f"  ROI far band:   {ROI_FAR_TOP:.0%} – {ROI_FAR_BOT:.0%} (weight={FAR_WEIGHT})")
        rospy.loginfo(f"  V_BASE={V_BASE}  K_YELLOW={K_YELLOW}  OMEGA_MAX={OMEGA_MAX}")
        rospy.loginfo("=" * 60)

    # ------------------------------------------------------------------
    def load_kinematics(self):
        defaults = {"gain": 1.0, "trim": 0.0, "baseline": 0.1,
                    "radius": 0.0318, "k": 27.0, "limit": 1.0}
        if os.path.exists(KIN_PATH):
            with open(KIN_PATH, 'r') as f:
                defaults.update(yaml.safe_load(f))
        rospy.loginfo(f"Kinematics: {defaults}")
        return defaults

    def steer(self, v, omega):
        k = self.kin['k']
        r = self.kin['radius']
        b = self.kin['baseline']
        g = self.kin['gain']
        t = self.kin['trim']

        v_l = (v - 0.5 * omega * b) / (r * k) * (g - t)
        v_r = (v + 0.5 * omega * b) / (r * k) * (g + t)

        v_l = float(np.clip(v_l, -self.kin['limit'], self.kin['limit']))
        v_r = float(np.clip(v_r, -self.kin['limit'], self.kin['limit']))

        msg = WheelsCmdStamped()
        msg.header.stamp = rospy.Time.now()
        msg.vel_left  = v_l
        msg.vel_right = v_r
        self.pub.publish(msg)
        return v_l, v_r

    # ------------------------------------------------------------------
    def get_centroid_x(self, mask, min_pixels=20):
        pts = cv2.findNonZero(mask)
        if pts is None or len(pts) < min_pixels:
            return None, 0
        return float(np.mean(pts[:, 0, 0])) / mask.shape[1], len(pts)

    def get_band_centroids(self, img, y_top_frac, y_bot_frac):
        h, w = img.shape[:2]
        y1, y2 = int(h * y_top_frac), int(h * y_bot_frac)
        roi = img[y1:y2, :]
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)

        mask_y = cv2.inRange(hsv, YELLOW_LOW,  YELLOW_HIGH)
        mask_w = cv2.inRange(hsv, WHITE_LOW,   WHITE_HIGH)

        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))
        mask_y = cv2.morphologyEx(mask_y, cv2.MORPH_OPEN, kernel)
        mask_w = cv2.morphologyEx(mask_w, cv2.MORPH_OPEN, kernel)

        y_cx, y_px = self.get_centroid_x(mask_y)
        w_cx, w_px = self.get_centroid_x(mask_w)
        return y_cx, y_px, w_cx, w_px

    # ------------------------------------------------------------------
    def cb_tags(self, msg):
        now = rospy.Time.now()
        if now < self.stop_until:
            return
        if (now - self.last_tag_stop).to_sec() < TAG_COOLDOWN:
            return
        for det in msg.detections:
            if det.id[0] == STOP_TAG_ID:
                rospy.loginfo(f"[APRILTAG] Stop tag {STOP_TAG_ID} detected — stopping for {STOP_DURATION}s")
                self.stop_until    = now + rospy.Duration(STOP_DURATION)
                self.last_tag_stop = now
                break

    def cb_tof(self, msg):
        prev = self.tof_range
        self.tof_range = msg.range
        # Log only when crossing the threshold
        if prev is not None:
            if prev >= TOF_STOP_DIST > self.tof_range:
                rospy.logwarn(f"[TOF] Object detected at {self.tof_range:.3f}m — stopping!")
            elif prev < TOF_STOP_DIST <= self.tof_range:
                rospy.loginfo(f"[TOF] Object cleared ({self.tof_range:.3f}m) — resuming.")

    # ------------------------------------------------------------------
    def cb_image(self, msg):
        self.frame_count += 1
        img = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        img = cv2.resize(img, (320, 240))

        now = rospy.Time.now()

        # ToF trigger
        if self.tof_range is not None and self.tof_range < TOF_STOP_DIST:
            if (now - self.last_duckie_stop).to_sec() > DUCKIE_COOLDOWN:
                self.duckie_stop_until = now + rospy.Duration(DUCKIE_STOP_DURATION)
                self.last_duckie_stop  = now

        # Hard stops
        if now < self.stop_until or now < self.duckie_stop_until:
            self.steer(0.0, 0.0)
            tag = "STOP_TAG" if now < self.stop_until else "STOP_TOF"
            self._print_telemetry(tag, None, 0, None, 0, 0.0, 0.0, 0.0, 0.0, 0.0)
            return

        # Near band (primary, 85%)
        y_near, y_near_px, w_near, w_near_px = self.get_band_centroids(img, ROI_NEAR_TOP, ROI_NEAR_BOT)
        # Far band (secondary, 15%)
        y_far,  y_far_px,  w_far,  w_far_px  = self.get_band_centroids(img, ROI_FAR_TOP,  ROI_FAR_BOT)

        # Blend centroids
        y_cx = self._blend(y_near, y_far, FAR_WEIGHT)
        w_cx = self._blend(w_near, w_far, FAR_WEIGHT)

        # ---- Steering ----
        omega_raw  = 0.0
        omega_y    = 0.0
        omega_w    = 0.0
        v          = V_BASE
        case       = "LOST"

        if y_cx is not None:
            # Center yellow in the frame
            y_err   = YELLOW_TARGET - y_cx   # +ve = yellow right of center → turn left (neg omega)
            omega_y = K_YELLOW * y_err
            omega_raw = omega_y
            case    = "FOLLOW_YELLOW"
            v       = V_BASE

            # White avoidance — if white is too close to center, push hard away
            if w_cx is not None:
                if w_cx < WHITE_MARGIN:
                    # White on far left → we're drifting left → turn right (positive omega)
                    omega_w    = K_WHITE_AVOID * (WHITE_MARGIN - w_cx)
                    omega_raw += omega_w
                    case       = "AVOID_WHITE_LEFT"
                elif w_cx > (1.0 - WHITE_MARGIN):
                    # White on far right → we're drifting right → turn left (negative omega)
                    omega_w    = -K_WHITE_AVOID * (w_cx - (1.0 - WHITE_MARGIN))
                    omega_raw += omega_w
                    case       = "AVOID_WHITE_RIGHT"

        elif w_cx is not None:
            # No yellow — use white to recover
            if w_cx < 0.5:
                omega_raw = 2.0   # white on left → turn right
                case = "RECOVER_WHITE_LEFT"
            else:
                omega_raw = -2.0  # white on right → turn left
                case = "RECOVER_WHITE_RIGHT"
            v = V_TURN

        else:
            # Completely lost
            omega_raw = np.sign(self.omega_filtered) * 1.5 if self.omega_filtered != 0 else 0.0
            v   = 0.10
            case = "LOST"

        omega_raw = float(np.clip(omega_raw, -OMEGA_MAX, OMEGA_MAX))
        self.omega_filtered = (OMEGA_ALPHA * self.omega_filtered
                               + (1.0 - OMEGA_ALPHA) * omega_raw)

        v *= max(0.45, 1.0 - 0.18 * abs(self.omega_filtered))
        v_l, v_r = self.steer(v, self.omega_filtered)

        self._print_telemetry(case, y_cx, y_near_px + (y_far_px or 0),
                               w_cx, w_near_px + (w_far_px or 0),
                               omega_y, omega_w, omega_raw,
                               self.omega_filtered, v)

    # ------------------------------------------------------------------
    def _blend(self, near, far, far_weight):
        if near is not None and far is not None:
            return near * (1 - far_weight) + far * far_weight
        return near if near is not None else far

    def _print_telemetry(self, case, y_cx, y_px, w_cx, w_px,
                          omega_y, omega_w, omega_raw, omega_filt, v):
        # Always: compact one-liner
        w = 50
        bar = [" "] * w
        bar[int(YELLOW_TARGET * (w - 1))] = "+"   # target marker

        if y_cx is not None:
            bar[int(np.clip(y_cx, 0, 1) * (w - 1))] = "Y"
        if w_cx is not None:
            bar[int(np.clip(w_cx, 0, 1) * (w - 1))] = "W"

        print(f"\r[{''.join(bar)}] {case:22} ω={omega_filt:+.2f} v={v:.2f}   ",
              end="", flush=True)

        # Every N frames: full debug block via rospy.loginfo
        if self.frame_count % DEBUG_EVERY_N == 0:
            y_str = f"{y_cx:.3f} ({y_px}px)" if y_cx is not None else "NONE"
            w_str = f"{w_cx:.3f} ({w_px}px)" if w_cx is not None else "NONE"
            tof_str = f"{self.tof_range:.3f}m" if self.tof_range is not None else "N/A"
            rospy.loginfo(
                f"\n--- Frame {self.frame_count} ---\n"
                f"  Case       : {case}\n"
                f"  Yellow cx  : {y_str}  (target={YELLOW_TARGET})\n"
                f"  White  cx  : {w_str}\n"
                f"  omega_y    : {omega_y:+.3f}  (yellow correction)\n"
                f"  omega_w    : {omega_w:+.3f}  (white avoidance)\n"
                f"  omega_raw  : {omega_raw:+.3f}\n"
                f"  omega_filt : {omega_filt:+.3f}\n"
                f"  velocity   : {v:.3f}\n"
                f"  ToF range  : {tof_str}\n"
                f"  stop_until : {'ACTIVE' if rospy.Time.now() < self.stop_until else 'clear'}\n"
            )


if __name__ == '__main__':
    try:
        SimpleLaneFollower()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass