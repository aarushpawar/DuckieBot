#!/usr/bin/env python3
"""
simple_lane_follow.py - BARE BONES, STRIPPED DOWN LINE RIDER
Focuses 100% on keeping the yellow dashed line in the dead center of the screen.
All AprilTag and ToF code has been completely commented out to isolate tracking.
"""

import rospy
import cv2
import numpy as np
import yaml
import os
from sensor_msgs.msg import CompressedImage
from duckietown_msgs.msg import WheelsCmdStamped

# from apriltag_ros.msg import AprilTagDetectionArray  # COMMENTED OUT TO ISOLATE
# from sensor_msgs.msg import Range                    # COMMENTED OUT TO ISOLATE

# --- CONFIGURATION ---
HOSTNAME = "nasavpns"
KIN_PATH = f"/data/config/calibrations/kinematics/{HOSTNAME}.yaml"

# Simple HSV thresholds
YELLOW_LOW = np.array([15, 60, 60])
YELLOW_HIGH = np.array([40, 255, 255])
WHITE_LOW = np.array([0, 0, 150])
WHITE_HIGH = np.array([180, 60, 255])

# --- CRITICAL CONTROL TUNING ---
V_BASE = 0.55  # FAST BASE SPEED. Change this to 0.70+ if you want it even faster!
K_YELLOW = 6.5  # How aggressively it snaps back to the center yellow line
OMEGA_MAX = 4.5  # Maximum steering speed limit

# Camera view crop (0.0 is top of image, 1.0 is bottom)
ROI_TOP = 0.60  # Look immediately in front of the wheels
ROI_BOT = 0.85


class SimpleLaneFollower:
    def __init__(self):
        rospy.init_node('simple_lane_follow', anonymous=True)
        self.kin = self.load_kinematics()

        # ONLY ONE PUBLISHER AND ONE SUBSCRIBER (Pure Isolation)
        self.pub = rospy.Publisher(f"/{HOSTNAME}/wheels_driver_node/wheels_cmd", WheelsCmdStamped, queue_size=1)
        self.sub = rospy.Subscriber(f"/{HOSTNAME}/camera_node/image/compressed", CompressedImage, self.cb_image,
                                    queue_size=1, buff_size=2 ** 24)

        # Track variables for live telemetry printout
        self.v_l_current = 0.0
        self.v_r_current = 0.0

        rospy.loginfo("=" * 50)
        rospy.loginfo(" STRIPPED DOWN LANE FOLLOWER INITIALIZED")
        rospy.loginfo(f" Base Speed: {V_BASE} | Target: Yellow Center (0.50)")
        rospy.loginfo("=" * 50)

    def load_kinematics(self):
        defaults = {"gain": 1.0, "trim": 0.0, "baseline": 0.1, "radius": 0.0318, "k": 27.0, "limit": 1.0}
        if os.path.exists(KIN_PATH):
            with open(KIN_PATH, 'r') as f:
                defaults.update(yaml.safe_load(f))
        return defaults

    def steer(self, v, omega):
        """Converts linear velocity (v) and angular velocity (omega) into motor inputs."""
        # Standard Kinematics: Positive Omega = Turn LEFT | Negative Omega = Turn RIGHT
        k = self.kin['k']
        r = self.kin['radius']
        b = self.kin['baseline']
        g = self.kin['gain']
        t = self.kin['trim']

        v_l = (v - 0.5 * omega * b) / (r * k) * (g - t)
        v_r = (v + 0.5 * omega * b) / (r * k) * (g + t)

        self.v_l_current = float(np.clip(v_l, -self.kin['limit'], self.kin['limit']))
        self.v_r_current = float(np.clip(v_r, -self.kin['limit'], self.kin['limit']))

        msg = WheelsCmdStamped()
        msg.header.stamp = rospy.Time.now()
        msg.vel_left = self.v_l_current
        msg.vel_right = self.v_r_current
        self.pub.publish(msg)

    def get_centroid(self, mask):
        """Finds the horizontal center of a colored mask (normalized 0.0 to 1.0)"""
        pts = cv2.findNonZero(mask)
        if pts is None or len(pts) < 30:  # Ignore tiny specks of noise
            return None
        return float(np.mean(pts[:, 0, 0])) / mask.shape[1]

    def cb_image(self, msg):
        # 1. Decode image and resize to a lightweight processing size
        img = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        img = cv2.resize(img, (160, 120))
        h, w = 120, 160

        # 2. Crop to our simple look-down Region of Interest
        y1, y2 = int(h * ROI_TOP), int(h * ROI_BOT)
        roi = img[y1:y2, :]
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)

        # 3. Create simple color masks
        mask_y = cv2.inRange(hsv, YELLOW_LOW, YELLOW_HIGH)
        mask_w = cv2.inRange(hsv, WHITE_LOW, WHITE_HIGH)

        # 4. Grab centers (0.0 = Far Left of screen, 1.0 = Far Right of screen)
        y_cx = self.get_centroid(mask_y)
        w_cx = self.get_centroid(mask_w)

        omega = 0.0
        v = V_BASE
        case = "LOST"

        # 5. NO-FLUFF NAVIGATION LOGIC
        if y_cx is not None:
            # TARGET IS 0.50 (Dead Center of Screen)
            # If yellow is right of center (e.g. 0.7), error is negative (-0.2) -> omega is negative -> turns RIGHT.
            # If yellow is left of center (e.g. 0.3), error is positive (+0.2) -> omega is positive -> turns LEFT.
            error = 0.50 - y_cx
            omega = K_YELLOW * error
            case = "RIDING_YELLOW"

        elif w_cx is not None:
            # Fallback ONLY if the yellow dashed line is temporarily missing between gaps
            if w_cx > 0.50:
                omega = 2.5  # White line is on our right side -> steer LEFT away from it
                case = "LOST_Y_AVOID_WHITE_R"
            else:
                omega = -2.5  # White line is on our left side -> steer RIGHT away from it
                case = "LOST_Y_AVOID_WHITE_L"
            v = V_BASE * 0.6  # Slow down slightly during blind recovery

        else:
            # Completely blind, maintain previous turn direction slowly to search
            omega = 1.0 if self.v_l_current < self.v_r_current else -1.0
            v = V_BASE * 0.4
            case = "BLIND_SEARCH"

        # 6. Clip steering to prevent wild over-corrections
        omega = float(np.clip(omega, -OMEGA_MAX, OMEGA_MAX))

        # 7. Apply a minor automatic speed choke *only* if making an extreme turn
        v_final = v * max(0.5, 1.0 - 0.12 * abs(omega))

        # 8. Command the motors
        self.steer(v_final, omega)

        # 9. Clear, high-information debug line (updates smoothly in terminal)
        self._print_debug(case, y_cx, w_cx, omega, v_final)

    def _print_debug(self, case, y_cx, w_cx, omega, v):
        # Create an ASCII track visualizer
        width = 30
        bar = [" "] * width
        bar[width // 2] = "+"  # This represents the dead center target

        if y_cx is not None:
            bar[int(np.clip(y_cx, 0, 1) * (width - 1))] = "Y"
        if w_cx is not None:
            bar[int(np.clip(w_cx, 0, 1) * (width - 1))] = "W"

        track_view = "".join(bar)

        # Output everything you requested straight to the screen
        print(
            f"\r[{track_view}] Mode: {case:21} | See Yellow: {'YES' if y_cx is not None else 'NO '} | See White: {'YES' if w_cx is not None else 'NO '} | Omega: {omega:+.2f} | vL: {self.v_l_current:+.2f} vR: {self.v_r_current:+.2f} ",
            end="", flush=True)


if __name__ == '__main__':
    try:
        follower = SimpleLaneFollower()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass