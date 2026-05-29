#!/usr/bin/env python3
"""
simple_lane_follow.py - Minimal lane follower for Duckiebot DB21J.  (v2)

Track: solid white edges, dashed yellow centerline.
Strategy: keep the dashed yellow centerline centered in the camera frame.
  Centering on the middle line == staying equidistant from both white edges,
  so a single target (yellow at frame x = 0.5) suffices.

Control law (Duckietown convention: positive omega = turn LEFT / CCW):
  error = 0.5 - y_center          # frame-normalized centroid of yellow
  omega = K_P * error             # K_P > 0
    y_center < 0.5 (line on left)  -> error > 0 -> omega > 0 -> turn LEFT  toward line
    y_center > 0.5 (line on right) -> error < 0 -> omega < 0 -> turn RIGHT toward line

Lost line (sharp curve, line off-frame): keep a decayed copy of the last omega
  so we keep turning INTO the curve, then stop after LOST_LIMIT blank frames.
  Stopped beats off-track.

Safety: a shutdown hook publishes zero wheel commands so the bot does NOT keep
  driving after the script is killed (Ctrl-C).
"""

import time
import os
import rospy
import cv2
import numpy as np
import yaml
from sensor_msgs.msg import CompressedImage
from duckietown_msgs.msg import WheelsCmdStamped

HOSTNAME = "nasavpns"
KIN_PATH = f"/data/config/calibrations/kinematics/{HOSTNAME}.yaml"

# --- Yellow HSV (dashed centerline). Values proven on this bot. ---
YELLOW_LOW        = np.array([15, 80, 100])
YELLOW_HIGH       = np.array([40, 255, 255])
YELLOW_MIN_PIXELS = 20      # below this, the line is treated as not visible this frame

# --- Control ---
V_BASE     = 0.15   # base forward velocity (proven to clear the motor deadband)
K_P        = 2.5    # proportional gain -- THE knob to tune (see notes)
OMEGA_MAX  = 3.0    # safety cap, comfortably above the K_P working range
LOST_DECAY = 0.85   # omega multiplier applied each blank frame while coasting
LOST_LIMIT = 8      # consecutive blank frames before we stop
LOST_SPEED = 0.6    # fraction of V_BASE while coasting through a lost stretch

# --- ROI (tall band: averages over several dashes, previews upcoming curves) ---
ROI_TOP = 0.40
ROI_BOT = 0.90


class SimpleLaneFollower:
    def __init__(self):
        # No anonymous suffix: re-running the script cleanly replaces the old
        # instance instead of leaving two nodes fighting over wheels_cmd.
        rospy.init_node('simple_lane_follow')
        self.kin = self.load_kinematics()

        self.pub = rospy.Publisher(
            f"/{HOSTNAME}/wheels_driver_node/wheels_cmd",
            WheelsCmdStamped, queue_size=1)
        self.sub = rospy.Subscriber(
            f"/{HOSTNAME}/camera_node/image/compressed",
            CompressedImage, self.cb_image, queue_size=1, buff_size=2**24)

        self.last_omega = 0.0
        self.lost_count = 0

        rospy.on_shutdown(self.stop)
        rospy.loginfo("simple_lane_follow up. Waiting for images...")

    # ------------------------------------------------------------------
    def load_kinematics(self):
        d = {"gain": 1.0, "trim": 0.0, "baseline": 0.1,
             "radius": 0.0318, "k": 27.0, "limit": 1.0}
        if os.path.exists(KIN_PATH):
            with open(KIN_PATH) as f:
                loaded = yaml.safe_load(f) or {}
            d.update(loaded)
        return d

    # ------------------------------------------------------------------
    def steer(self, v, omega):
        """v, omega -> wheel duty cycles via canonical Duckietown inverse kinematics.

        trim is applied MULTIPLICATIVELY as (gain +/- trim), matching how the
        kinematics calibration computes it.
        """
        k   = self.kin['k']
        r   = self.kin['radius']
        b   = self.kin['baseline']
        g   = self.kin['gain']
        t   = self.kin['trim']
        lim = self.kin['limit']

        k_r_inv = (g + t) / k
        k_l_inv = (g - t) / k
        omega_r = (v + 0.5 * omega * b) / r
        omega_l = (v - 0.5 * omega * b) / r
        u_r = omega_r * k_r_inv
        u_l = omega_l * k_l_inv

        msg = WheelsCmdStamped()
        msg.header.stamp = rospy.Time.now()
        msg.vel_left  = float(np.clip(u_l, -lim, lim))
        msg.vel_right = float(np.clip(u_r, -lim, lim))
        self.pub.publish(msg)

    # ------------------------------------------------------------------
    def stop(self):
        """Publish zero a few times on shutdown so the motors actually stop."""
        msg = WheelsCmdStamped()
        msg.vel_left = 0.0
        msg.vel_right = 0.0
        for _ in range(5):
            self.pub.publish(msg)
            time.sleep(0.02)

    # ------------------------------------------------------------------
    def yellow_centroid(self, mask):
        """Normalized x (0=left, 1=right) of the yellow centroid, or None."""
        if cv2.countNonZero(mask) < YELLOW_MIN_PIXELS:
            return None
        pts = cv2.findNonZero(mask)
        return float(np.mean(pts[:, 0, 0]) / mask.shape[1])

    # ------------------------------------------------------------------
    def cb_image(self, msg):
        img = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        if img is None:          # malformed/empty frame -> skip, don't crash
            return
        img = cv2.resize(img, (160, 120))   # (width, height)
        h = 120

        roi = img[int(h * ROI_TOP):int(h * ROI_BOT), :]
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        mask_y = cv2.inRange(hsv, YELLOW_LOW, YELLOW_HIGH)

        y_center = self.yellow_centroid(mask_y)

        if y_center is not None:
            self.lost_count = 0
            error = 0.5 - y_center
            omega = float(np.clip(K_P * error, -OMEGA_MAX, OMEGA_MAX))
            self.last_omega = omega
            v = V_BASE
            case = "FOLLOW"
        else:
            self.lost_count += 1
            if self.lost_count >= LOST_LIMIT:
                omega, v, case = 0.0, 0.0, "STOPPED"
            else:
                omega = self.last_omega * LOST_DECAY   # keep turning into the curve
                self.last_omega = omega
                v = V_BASE * LOST_SPEED
                case = "LOST"

        self.steer(v, omega)
        self.telemetry(case, y_center, omega, v)

    # ------------------------------------------------------------------
    def telemetry(self, case, y, omega, v):
        width = 40
        bar = [" "] * width
        bar[width // 2] = "|"
        if y is not None:
            bar[min(int(y * (width - 1)), width - 1)] = "Y"
        print(f"\r[{''.join(bar)}] {case:8} v:{v:+.3f} w:{omega:+.2f}",
              end="", flush=True)


if __name__ == '__main__':
    try:
        follower = SimpleLaneFollower()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
