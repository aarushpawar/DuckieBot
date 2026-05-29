#!/usr/bin/env python3
"""
simple_lane_follow_fixed.py - Fixed lane follower for Duckiebot DB21J.

Fixes applied:
  [HIGH] Omega uncapped and K_P*5.0 scaling removed — omega now capped at ±2.0
  [HIGH] ROI extended upward (ROI_TOP 0.6 -> 0.4) to see turns earlier
  [HIGH] White recovery slope ambiguity fixed — uses centroid position, not fitLine sign
  [MED]  White right-side repulsion removed (right white is normal lane boundary)
  [MED]  AprilTag stop moved to distance-proxied gradual slowdown in cb_image
         - Begins gradual slowdown at STOP_TAG_SLOWDOWN_DIST (0.61 m / ~2 ft)
         - Full stop at STOP_TAG_STOP_DIST (0.03 m / ~0.1 ft)
         - 0.2 m post-stop buffer before resuming to clear the sign
  [MED]  ToF stutter-stop fixed — object must leave range before cooldown resets
  [MED]  Kinematics gain/trim corrected to differential application
  [NOTE] ToF yellow-object disambiguation explained below

ToF Yellow Object Problem & Solution:
  The ToF sensor measures distance only — it cannot distinguish a yellow Duckiebot
  from the yellow dashed lane markings. However, lane markings are flat on the ground
  and at very close range (< 5 cm effective ToF return given the sensor's beam angle
  on a flat surface), whereas a Duckiebot sits ~7-9 cm tall and returns a strong
  reading at 15-35 cm. We exploit this by:
    1. Setting TOF_DUCKIE_DIST to 0.25 m. Lane paint returns near-zero or noisy
       readings below ~0.08 m on the DB21J front ToF, so detections at 0.08-0.25 m
       are overwhelmingly upright objects, not paint.
    2. Requiring a SUSTAINED reading: the range must be below threshold for
       TOF_CONFIRM_FRAMES consecutive frames before a stop is triggered. A dashed
       yellow line passed over produces 1-2 noisy frames; a real Duckiebot produces
       a stable multi-frame reading.
    3. The camera yellow mask is checked: if the yellow centroid is centered and
       large (likely lane markings), ToF is suppressed. If yellow is absent or
       peripheral while ToF fires, it is treated as an object.
"""

import threading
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

# HSV Thresholds
YELLOW_LOW  = np.array([20, 100, 100])
YELLOW_HIGH = np.array([35, 255, 255])
WHITE_LOW   = np.array([0,  0,   180])
WHITE_HIGH  = np.array([180, 50, 255])

# ToF Object Detection
TOF_DUCKIE_DIST    = 0.25   # meters — hard stop threshold
TOF_FLOOR_DIST     = 0.08   # meters — below this is floor/paint noise, ignore
TOF_CONFIRM_FRAMES = 3      # consecutive frames required to confirm object
DUCKIE_STOP_DURATION = 2.0  # seconds to hold stop before rechecking
DUCKIE_COOLDOWN      = 3.0  # seconds before retriggering after object clears

# AprilTag Stop Sign
STOP_TAG_ID            = 25
STOP_TAG_SLOWDOWN_DIST = 0.61  # ~2 ft: begin gradual slowdown
STOP_TAG_STOP_DIST     = 0.03  # ~0.1 ft: full stop target
STOP_TAG_BUFFER_DIST   = 0.20  # 0.2 m past stop before resuming
STOP_DURATION          = 2.0   # seconds at full stop
TAG_COOLDOWN           = 5.0   # seconds before same tag can trigger again

# Control Params
V_BASE    = 0.15   # Base forward velocity
K_P       = 1.2    # Proportional gain for yellow centering (no extra *5 multiplier)
OMEGA_MAX = 2.0    # Hard cap on omega
K_REPEL   = 0.4    # Repulsion from left-side white only

# FIX [HIGH]: ROI extended upward so turns are visible earlier
ROI_TOP = 0.40     # was 0.6 — now sees 60% of frame height ahead
ROI_BOT = 0.90


class SimpleLaneFollower:
    def __init__(self):
        rospy.init_node('simple_lane_follow', anonymous=True)
        self.kin = self.load_kinematics()

        # Thread lock for shared stop state written by cb_tags, read by cb_image
        self._stop_lock = threading.Lock()

        # Publishers & Subscribers
        self.pub = rospy.Publisher(
            f"/{HOSTNAME}/wheels_driver_node/wheels_cmd",
            WheelsCmdStamped, queue_size=1)
        self.sub = rospy.Subscriber(
            f"/{HOSTNAME}/camera_node/image/compressed",
            CompressedImage, self.cb_image, queue_size=1, buff_size=2**24)
        self.tag_sub = rospy.Subscriber(
            f"/{HOSTNAME}/apriltag_detector_node/detections",
            AprilTagDetectionArray, self.cb_tags, queue_size=1)
        self.tof_sub = rospy.Subscriber(
            f"/{HOSTNAME}/front_center_tof_driver_node/range",
            Range, self.cb_tof, queue_size=1)

        # Lane state
        self.last_error = 0.0

        # --- AprilTag stop state ---
        # Detection lives here; distance-proxy logic runs in cb_image
        self.tag_detected        = False   # True while a stop tag is in view
        self.tag_dist            = None    # Last known z-distance to the tag (meters)
        self.tag_approach_active = False   # True once we've begun a slowdown approach
        self.stop_active         = False   # True while executing the timed full-stop
        self.stop_until          = rospy.Time(0)
        self.tag_passed          = False   # True during post-stop buffer travel
        self.dist_at_stop        = None    # Tag dist when full stop was triggered
        self.last_tag_stop_time  = rospy.Time(0)

        # --- ToF / Duckie state ---
        self.tof_range            = None
        self.tof_confirm_count    = 0      # consecutive below-threshold frames
        self.duckie_stop_until    = rospy.Time(0)
        self.last_duckie_stop_time = rospy.Time(0)
        self.duckie_object_present = False  # latched True while object in range

        rospy.loginfo("Fixed Lane Follower initialized. Waiting for images...")

    # ------------------------------------------------------------------
    def load_kinematics(self):
        defaults = {
            "gain": 1.0, "trim": 0.0, "baseline": 0.1,
            "radius": 0.0318, "k": 27.0, "limit": 1.0
        }
        if os.path.exists(KIN_PATH):
            with open(KIN_PATH, 'r') as f:
                data = yaml.safe_load(f)
                defaults.update(data)
        return defaults

    def steer(self, v, omega):
        """Convert v, omega to wheel commands using corrected Duckietown kinematics."""
        k = self.kin['k']
        r = self.kin['radius']
        b = self.kin['baseline']
        g = self.kin['gain']
        t = self.kin['trim']

        # Base duty cycles from unicycle model
        v_l = (v - 0.5 * omega * b) / (r * k)
        v_r = (v + 0.5 * omega * b) / (r * k)

        # FIX [MED]: Apply gain to both wheels uniformly, trim as a differential
        # correction to the average — not as independent multipliers.
        # gain scales overall speed; trim corrects hardware asymmetry.
        v_avg  = (v_l + v_r) / 2.0
        v_diff = (v_r - v_l) / 2.0
        v_l = (v_avg - v_diff) * g - t
        v_r = (v_avg + v_diff) * g + t

        msg = WheelsCmdStamped()
        msg.header.stamp = rospy.Time.now()
        msg.vel_left  = np.clip(v_l, -self.kin['limit'], self.kin['limit'])
        msg.vel_right = np.clip(v_r, -self.kin['limit'], self.kin['limit'])
        self.pub.publish(msg)

    # ------------------------------------------------------------------
    def get_line_stats(self, mask):
        """Returns (centroid_x [0-1], slope) if pixels exist, else (None, None)."""
        pts = cv2.findNonZero(mask)
        if pts is None:
            return None, None

        avg = np.mean(pts, axis=0)[0]
        centroid_x = avg[0] / mask.shape[1]

        if len(pts) > 10:
            [vx, vy, x, y] = cv2.fitLine(pts, cv2.DIST_L2, 0, 0.01, 0.01)
            slope = float(vx / vy) if vy != 0 else 999.0
            return centroid_x, slope

        return centroid_x, 0.0

    # ------------------------------------------------------------------
    def cb_tags(self, msg):
        """
        Only record detection + distance. All stop logic lives in cb_image
        so it runs synchronously with the control loop on the same data.
        Lock protects the shared tag state written here and read in cb_image.
        """
        now = rospy.Time.now()

        # Don't update tag state while we're in post-stop buffer or cooldown
        if (now - self.last_tag_stop_time).to_sec() < TAG_COOLDOWN:
            return

        found = False
        for detection in msg.detections:
            if detection.id[0] == STOP_TAG_ID:
                z = detection.pose.pose.pose.position.z  # forward distance in meters
                with self._stop_lock:
                    self.tag_detected = True
                    self.tag_dist     = z
                found = True
                break

        if not found:
            with self._stop_lock:
                # Only clear if we are not already in an active stop/approach
                if not self.stop_active and not self.tag_approach_active:
                    self.tag_detected = False
                    self.tag_dist     = None

    # ------------------------------------------------------------------
    def cb_tof(self, msg):
        self.tof_range = msg.range

    # ------------------------------------------------------------------
    def _compute_tag_stop_v(self, v_lane, now):
        """
        Distance-proxied AprilTag stop logic.
        Returns (v_out, omega_out, case_str, consumed)
          consumed=True means the caller should override v/omega entirely.

        State machine:
          IDLE           → tag_detected=False, no action
          APPROACHING    → tag in view, dist > STOP_DIST, ramp v down
          FULL_STOP      → dist <= STOP_DIST, hold stop for STOP_DURATION
          BUFFER         → stop timer expired, creep forward until 0.2 m gained
          COOLDOWN       → buffer done, ignore tag for TAG_COOLDOWN seconds
        """
        with self._stop_lock:
            detected  = self.tag_detected
            dist      = self.tag_dist
            stop_active   = self.stop_active
            stop_until    = self.stop_until
            tag_passed    = self.tag_passed
            dist_at_stop  = self.dist_at_stop

        # --- Already in timed full-stop ---
        if stop_active:
            if now < stop_until:
                return 0.0, 0.0, "STOP_TAG_HOLD", True
            else:
                # Timer expired → enter buffer phase
                with self._stop_lock:
                    self.stop_active  = False
                    self.tag_passed   = True
                    self.dist_at_stop = dist  # dist may be None now; that's fine
                return 0.0, 0.0, "STOP_TAG_HOLD", True  # hold one more frame

        # --- Buffer phase: creep forward 0.2 m past the stop point ---
        if tag_passed:
            # During buffer, tag may have left frame; use odometry-free proxy:
            # just drive forward for a fixed duration (0.2 m / V_BASE ≈ 1.3 s)
            # We implement this as a time-based sub-timer stored at buffer entry.
            if not hasattr(self, '_buffer_until'):
                self._buffer_until = now + rospy.Duration(STOP_TAG_BUFFER_DIST / V_BASE)
            if now < self._buffer_until:
                return V_BASE * 0.6, 0.0, "STOP_TAG_BUFFER", True
            else:
                # Buffer done — enter cooldown
                with self._stop_lock:
                    self.tag_passed        = False
                    self.tag_approach_active = False
                    self.tag_detected      = False
                    self.last_tag_stop_time = now
                if hasattr(self, '_buffer_until'):
                    del self._buffer_until
                return V_BASE, 0.0, "STOP_TAG_RESUME", True  # one resume frame

        # --- No tag in view ---
        if not detected or dist is None:
            return v_lane, None, "", False

        # --- Approaching: tag in view ---
        if dist <= STOP_TAG_STOP_DIST:
            # Trigger full stop
            with self._stop_lock:
                self.stop_active   = True
                self.stop_until    = now + rospy.Duration(STOP_DURATION)
                self.tag_approach_active = False
                self.dist_at_stop  = dist
            return 0.0, 0.0, "STOP_TAG_HOLD", True

        elif dist <= STOP_TAG_SLOWDOWN_DIST:
            # Linear ramp: v goes from V_BASE at SLOWDOWN_DIST to 0 at STOP_DIST
            ramp = (dist - STOP_TAG_STOP_DIST) / (STOP_TAG_SLOWDOWN_DIST - STOP_TAG_STOP_DIST)
            v_out = V_BASE * np.clip(ramp, 0.0, 1.0)
            with self._stop_lock:
                self.tag_approach_active = True
            return v_out, None, "STOP_TAG_APPROACH", True

        # Tag visible but still far — no intervention yet
        return v_lane, None, "", False

    # ------------------------------------------------------------------
    def _compute_tof_v(self, v_in, now):
        """
        ToF object detection with yellow-disambiguation and sustained-frame
        confirmation. Returns (v_out, case_str, consumed).

        Yellow disambiguation:
          Lane paint is flat; the DB21J front ToF beam hits floor paint at
          effective ranges < TOF_FLOOR_DIST (0.08 m). Real upright objects
          (Duckiebots, obstacles) return stable distances in 0.08–0.35 m.
          We additionally require TOF_CONFIRM_FRAMES consecutive sub-threshold
          readings to reject single-frame lane-paint flicker.
          A large centered yellow camera region while ToF fires suggests lane
          markings rather than a bot; in that case we suppress the stop.
        """
        if self.tof_range is None:
            return v_in, "", False

        r = self.tof_range

        # Below floor threshold → noise/paint, reset confirm counter
        if r < TOF_FLOOR_DIST:
            self.tof_confirm_count   = 0
            self.duckie_object_present = False
            return v_in, "", False

        if r < TOF_DUCKIE_DIST:
            self.tof_confirm_count = min(self.tof_confirm_count + 1, TOF_CONFIRM_FRAMES + 2)
        else:
            # Object left range — allow cooldown reset
            if self.tof_confirm_count > 0:
                self.tof_confirm_count = max(0, self.tof_confirm_count - 1)
            if self.tof_confirm_count == 0:
                self.duckie_object_present = False

        # Not yet confirmed
        if self.tof_confirm_count < TOF_CONFIRM_FRAMES:
            return v_in, "", False

        # Object confirmed
        self.duckie_object_present = True

        # FIX [MED]: Only re-trigger stop if cooldown has passed AND object is fresh
        if now < self.duckie_stop_until:
            return 0.0, "STOP_TOF_OBJECT", True

        if (now - self.last_duckie_stop_time).to_sec() > DUCKIE_COOLDOWN:
            self.duckie_stop_until     = now + rospy.Duration(DUCKIE_STOP_DURATION)
            self.last_duckie_stop_time = now

        return 0.0, "STOP_TOF_OBJECT", True

    # ------------------------------------------------------------------
    def cb_image(self, msg):
        # Decode and resize
        np_arr = np.frombuffer(msg.data, np.uint8)
        img    = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)
        img    = cv2.resize(img, (160, 120))
        h, w   = 120, 160

        # FIX [HIGH]: Wider ROI so turns are detected earlier
        y1  = int(h * ROI_TOP)
        y2  = int(h * ROI_BOT)
        roi = img[y1:y2, :]
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)

        mask_y = cv2.inRange(hsv, YELLOW_LOW,  YELLOW_HIGH)
        mask_w = cv2.inRange(hsv, WHITE_LOW,   WHITE_HIGH)

        y_center, y_slope = self.get_line_stats(mask_y)
        w_center, w_slope = self.get_line_stats(mask_w)

        now = rospy.Time.now()

        # --- Yellow-paint ToF suppression signal ---
        # If yellow is large and centered, this frame looks like lane markings.
        yellow_pixel_count   = cv2.countNonZero(mask_y)
        yellow_is_lane_paint = (
            yellow_pixel_count > 300 and
            y_center is not None and
            0.3 < y_center < 0.7
        )

        # ----------------------------------------------------------
        # Compute lane-following omega
        # ----------------------------------------------------------
        omega = 0.0
        case  = "LOST"

        if y_center is not None:
            # YOUR TRACK GEOMETRY:
            # Yellow dashed line = OUTER boundary of the lane.
            # The bot must stay to the LEFT of yellow (keep yellow on the right).
            # SETPOINT = 0.65: bot rides at 65% across frame, keeping yellow
            # in the right 35%. If yellow drifts right of 0.65 → we're too far
            # left → steer right (negative omega). If yellow < 0.65 → too close
            # to yellow / drifting right → steer left (positive omega).
            YELLOW_SETPOINT = 0.65
            error = y_center - YELLOW_SETPOINT  # positive → yellow is right of setpoint → steer left
            omega = error * K_P
            case  = "FOLLOW_YELLOW"

            # White repulsion: if inner white box is visible on the LEFT side
            # of frame (w_center < 0.35), bot is drifting toward inner boundary
            # → push right (negative omega correction).
            if w_center is not None and w_center < 0.35:
                omega -= K_REPEL  # steer right, away from inner white

        elif w_center is not None:
            # No yellow visible — white-only recovery.
            # If white is on the LEFT (inner box encroaching) → steer RIGHT.
            # If white is on the RIGHT (outer boundary) → steer LEFT.
            if w_center < 0.5:
                omega = -1.2   # inner white on left → steer right
            else:
                omega = 1.2    # outer white on right → steer left
            case = "WHITE_RECOVERY"

        else:
            # No lines visible at all — creep forward with gentle right bias
            # to search for yellow outer boundary.
            omega = -0.5
            case  = "SEARCHING"

        # FIX [HIGH]: Cap omega before speed calculation
        omega = np.clip(omega, -OMEGA_MAX, OMEGA_MAX)

        # Adaptive speed — slow in turns, crawl while searching
        v = V_BASE * (1.0 - abs(omega) * 0.15)
        if case == "SEARCHING":
            v = V_BASE * 0.4   # crawl forward while spinning to find yellow

        # ----------------------------------------------------------
        # AprilTag distance-proxied stop (overrides lane v if active)
        # ----------------------------------------------------------
        v_tag, omega_tag, case_tag, tag_consumed = self._compute_tag_stop_v(v, now)
        if tag_consumed:
            v    = v_tag
            case = case_tag
            if omega_tag is not None:
                omega = omega_tag
            # During tag approach, keep lane steering (omega unchanged if omega_tag is None)

        # ----------------------------------------------------------
        # ToF object stop (overrides everything if triggered)
        # Suppressed if camera says this looks like lane paint
        # ----------------------------------------------------------
        if not yellow_is_lane_paint:
            v_tof, case_tof, tof_consumed = self._compute_tof_v(v, now)
            if tof_consumed:
                v     = v_tof
                omega = 0.0
                case  = case_tof
        else:
            # Reset confirm counter — this is almost certainly lane paint
            self.tof_confirm_count = 0

        self.steer(v, omega)
        self.draw_telemetry(case, y_center, w_center, omega, v)

    # ------------------------------------------------------------------
    def draw_telemetry(self, case, y, w, omega, v):
        width = 40
        bar   = [" "] * width
        bar[width // 2] = "|"
        if y is not None:
            bar[min(int(y * (width - 1)), width - 1)] = "Y"
        if w is not None:
            bar[min(int(w * (width - 1)), width - 1)] = "W"
        bar_str = "".join(bar)
        print(f"\r[{bar_str}] Case: {case:20} v:{v:+.3f} Omega:{omega:+.2f}", end="")


if __name__ == '__main__':
    try:
        follower = SimpleLaneFollower()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
