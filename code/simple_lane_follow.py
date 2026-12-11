#!/usr/bin/env python3
"""
simple_lane_follow.py - Lane follower for Duckiebot DB21J.

Track layout: [LEFT white] [yellow dashed center] [RIGHT white]
Goal: drive in right lane, centered between yellow and right white line.

Dashboard: http://HOSTNAME.local:8765/ (MJPEG stream, 6-panel OpenCV view)
Note: requires -p 8765:8765 in docker run to expose the port.
"""

import argparse
import os
import threading
import time

import cv2
import numpy as np
import yaml
import rospy
from sensor_msgs.msg import CompressedImage
from duckietown_msgs.msg import WheelsCmdStamped

try:
    from flask import Flask, Response
    FLASK_AVAILABLE = True
except ImportError:
    FLASK_AVAILABLE = False

# --- Robot ---
DEFAULT_HOSTNAME = "nasavpns"

# --- HSV thresholds ---
YELLOW_LOW  = np.array([20,  100, 100])
YELLOW_HIGH = np.array([35,  255, 255])
WHITE_LOW   = np.array([0,   0,   180])
WHITE_HIGH  = np.array([180, 40,  255])   # S<40 matches backup node (more precise)

# --- ROI ---
ROI_TOP = 0.55   # matches backup node (captures more road context)
ROI_BOT = 0.90

# --- Detection thresholds ---
MIN_YELLOW_PX   = 50
MIN_WHITE_AREA  = 50    # min blob area for connected-components white detection
LEFT_DISCARD_THRESH = 0.35  # rightmost white blob discarded if x < this → it's the left line

# --- Control ---
V_BASE       = 0.15
LANE_HALF_W  = 0.20    # estimated half-corridor width; updated adaptively when both lines seen
LANE_TARGET  = 0.5     # target normalized x for lane center
K_LANE       = 2.5     # proportional gain on lane-center error
OMEGA_SEARCH = -0.8    # slow right spin when fully lost (negative = CW = right turn)
V_SEARCH_FRAC = 0.4

# --- Memory ---
DECAY_FRAMES = 20      # frames before last-known position expires (~0.7s at 30fps)

# --- Dashboard ---
DASHBOARD_PORT = 8765
CELL_W, CELL_H = 160, 80   # each of the 6 panels; grid = 480×160 px total

_MORPH_KERNEL = np.ones((3, 3), np.uint8)


class SimpleLaneFollower:
    def __init__(self, hostname=DEFAULT_HOSTNAME):
        self.hostname = hostname
        rospy.init_node('simple_lane_follow', anonymous=True)
        self.kin = self._load_kinematics()

        self.pub = rospy.Publisher(
            f"/{self.hostname}/wheels_driver_node/wheels_cmd",
            WheelsCmdStamped, queue_size=1)

        # Line tracking state
        self.last_yellow_x      = None
        self.last_right_white_x = None
        self.yellow_age         = 0
        self.right_white_age    = 0
        self.lane_half_w        = LANE_HALF_W

        # Dashboard state
        self._debug_jpeg  = None
        self._debug_lock  = threading.Lock()
        self._frame_count = 0
        self._fps         = 0.0
        self._fps_ts      = time.time()

        # ROS can deliver an image as soon as the subscriber is registered.
        self.sub = rospy.Subscriber(
            f"/{self.hostname}/camera_node/image/compressed",
            CompressedImage, self._cb_image,
            queue_size=1, buff_size=2**24)

        if FLASK_AVAILABLE:
            self._start_flask()
        else:
            rospy.logwarn("Flask not available — dashboard disabled")

        rospy.loginfo("Simple Lane Follower ready.")

    # ------------------------------------------------------------------
    # Kinematics
    # ------------------------------------------------------------------

    def _load_kinematics(self):
        defaults = {"gain": 1.0, "trim": 0.0, "baseline": 0.1,
                    "radius": 0.0318, "k": 27.0, "limit": 1.0}
        kin_path = f"/data/config/calibrations/kinematics/{self.hostname}.yaml"
        if os.path.exists(kin_path):
            with open(kin_path) as f:
                loaded = yaml.safe_load(f)
                if isinstance(loaded, dict):
                    defaults.update(loaded)
        return defaults

    def _steer(self, v, omega):
        """Convert v (m/s), omega (rad/s) → WheelsCmdStamped. +omega = left turn."""
        k, r, b = self.kin['k'], self.kin['radius'], self.kin['baseline']
        g, t    = self.kin['gain'], self.kin['trim']
        v_l = (v - 0.5 * omega * b) / (r * k) * (g - t)
        v_r = (v + 0.5 * omega * b) / (r * k) * (g + t)
        msg = WheelsCmdStamped()
        msg.header.stamp = rospy.Time.now()
        msg.vel_left  = float(np.clip(v_l, -self.kin['limit'], self.kin['limit']))
        msg.vel_right = float(np.clip(v_r, -self.kin['limit'], self.kin['limit']))
        self.pub.publish(msg)

    # ------------------------------------------------------------------
    # Line detection
    # ------------------------------------------------------------------

    def _detect_yellow(self, hsv_roi):
        """Returns (centroid_x [0-1] or None, binary mask)."""
        mask = cv2.morphologyEx(
            cv2.inRange(hsv_roi, YELLOW_LOW, YELLOW_HIGH),
            cv2.MORPH_OPEN, _MORPH_KERNEL)
        pts = cv2.findNonZero(mask)
        if pts is None or len(pts) < MIN_YELLOW_PX:
            return None, mask
        cx = float(np.mean(pts[:, 0, 0])) / mask.shape[1]
        return cx, mask

    def _detect_right_white(self, hsv_roi):
        """
        Returns (centroid_x [0-1] or None, single-blob mask).
        Uses connected components to isolate the rightmost white blob,
        discarding anything that looks like the left boundary line.
        """
        mask_all = cv2.morphologyEx(
            cv2.inRange(hsv_roi, WHITE_LOW, WHITE_HIGH),
            cv2.MORPH_OPEN, _MORPH_KERNEL)

        num_labels, labels, stats, centroids = cv2.connectedComponentsWithStats(
            mask_all, connectivity=8)

        h, w = mask_all.shape
        best_cx   = -1.0
        best_label = -1

        for i in range(1, num_labels):   # 0 = background
            if stats[i, cv2.CC_STAT_AREA] < MIN_WHITE_AREA:
                continue
            cx_norm = centroids[i][0] / w
            if cx_norm > best_cx:
                best_cx    = cx_norm
                best_label = i

        right_mask = np.zeros((h, w), dtype=np.uint8)
        if best_label == -1 or best_cx < LEFT_DISCARD_THRESH:
            return None, right_mask

        right_mask[labels == best_label] = 255
        return best_cx, right_mask

    # ------------------------------------------------------------------
    # Lane center fusion
    # ------------------------------------------------------------------

    def _compute_lane_center(self, yellow_x, right_white_x, both_fresh=False):
        """
        Returns (lane_center [0-1] or None, case_str).
        lane_half_w is only updated when both_fresh=True (both detected this frame).
        Crossed detection (right_white_x <= yellow_x) falls through to YELLOW_ONLY.
        """
        if yellow_x is not None and right_white_x is not None:
            if right_white_x > yellow_x:
                if both_fresh:
                    self.lane_half_w = float(np.clip(
                        (right_white_x - yellow_x) / 2.0, 0.05, 0.40))
                return (yellow_x + right_white_x) / 2.0, "BOTH"
            # Crossed: right_white is actually the left line — treat as yellow-only

        if yellow_x is not None:
            return yellow_x + self.lane_half_w, "YELLOW_ONLY"

        if right_white_x is not None:
            return right_white_x - self.lane_half_w, "WHITE_ONLY"

        return None, "LOST"

    # ------------------------------------------------------------------
    # Main callback
    # ------------------------------------------------------------------

    def _cb_image(self, msg):
        # Decode & resize
        arr = np.frombuffer(msg.data, np.uint8)
        img = cv2.imdecode(arr, cv2.IMREAD_COLOR)
        if img is None:
            return
        img = cv2.resize(img, (160, 120))

        # ROI
        y1, y2 = int(120 * ROI_TOP), int(120 * ROI_BOT)
        roi = img[y1:y2, :]
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)

        # Detection
        detected_yellow, mask_y = self._detect_yellow(hsv)
        detected_rw,     mask_rw = self._detect_right_white(hsv)

        # Decay tracking — yellow
        if detected_yellow is not None:
            self.last_yellow_x = detected_yellow
            self.yellow_age    = 0
            yellow_x = detected_yellow
        else:
            self.yellow_age += 1
            yellow_x = self.last_yellow_x if self.yellow_age < DECAY_FRAMES else None

        # Decay tracking — right white
        if detected_rw is not None:
            self.last_right_white_x = detected_rw
            self.right_white_age    = 0
            right_white_x = detected_rw
        else:
            self.right_white_age += 1
            right_white_x = (self.last_right_white_x
                             if self.right_white_age < DECAY_FRAMES else None)

        # Lane center + control
        both_fresh = (detected_yellow is not None and detected_rw is not None)
        lane_center, case = self._compute_lane_center(yellow_x, right_white_x, both_fresh)

        if lane_center is not None:
            lane_center = float(np.clip(lane_center, 0.0, 1.0))
            # error > 0 → lane is left of target → turn left (+omega) → correct
            omega = K_LANE * (LANE_TARGET - lane_center)
        else:
            omega = OMEGA_SEARCH   # slow right spin to find the track

        v = (V_BASE * V_SEARCH_FRAC if case == "LOST"
             else max(V_BASE * 0.35, V_BASE * (1.0 - abs(omega) * 0.18)))

        self._steer(v, omega)
        self._draw_telemetry(case, yellow_x, right_white_x, omega)

        # FPS
        now = time.time()
        self._frame_count += 1
        if now - self._fps_ts >= 1.0:
            self._fps       = self._frame_count / (now - self._fps_ts)
            self._frame_count = 0
            self._fps_ts    = now

        # Dashboard
        if FLASK_AVAILABLE:
            dash = self._build_dashboard(
                img, roi, y1, mask_y, mask_rw,
                yellow_x, right_white_x, lane_center, omega, case)
            ok, buf = cv2.imencode(".jpg", dash,
                                   [int(cv2.IMWRITE_JPEG_QUALITY), 75])
            if ok:
                with self._debug_lock:
                    self._debug_jpeg = buf.tobytes()

    # ------------------------------------------------------------------
    # Dashboard
    # ------------------------------------------------------------------

    def _fit_line_endpoints(self, mask):
        """Returns (pt_top, pt_bot) in mask-pixel coords, or None."""
        pts = cv2.findNonZero(mask)
        if pts is None or len(pts) < 10:
            return None
        h, w = mask.shape
        vx, vy, x0, y0 = cv2.fitLine(pts, cv2.DIST_L2, 0, 0.01, 0.01).flatten()
        if abs(vy) < 1e-6:
            return (int(x0), 0), (int(x0), h - 1)
        t_top = (0       - y0) / vy
        t_bot = (h - 1   - y0) / vy
        pt_top = (int(np.clip(x0 + t_top * vx, 0, w - 1)), 0)
        pt_bot = (int(np.clip(x0 + t_bot * vx, 0, w - 1)), h - 1)
        return pt_top, pt_bot

    def _build_dashboard(self, img, roi, y1, mask_y, mask_rw,
                         yellow_x, right_white_x, lane_center, omega, case):
        cw, ch = CELL_W, CELL_H
        roi_h, roi_w = roi.shape[:2]

        def cell(panel):
            return cv2.resize(panel, (cw, ch), interpolation=cv2.INTER_NEAREST)

        def caption(panel, text, color=(200, 200, 200)):
            cv2.putText(panel, text, (3, ch - 5),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.32, color, 1, cv2.LINE_AA)

        # P1 — raw frame + ROI box
        p1 = img.copy()
        cv2.rectangle(p1, (0, y1), (159, int(120 * ROI_BOT) - 1), (0, 255, 0), 1)
        p1 = cell(p1)
        caption(p1, "RAW + ROI")

        # P2 — yellow mask
        p2 = cell(cv2.cvtColor(mask_y, cv2.COLOR_GRAY2BGR))
        caption(p2, "YELLOW MASK", (0, 220, 255))

        # P3 — right-white-only mask
        p3 = cell(cv2.cvtColor(mask_rw, cv2.COLOR_GRAY2BGR))
        caption(p3, "RIGHT WHITE", (200, 200, 255))

        # P4 — color ROI + fitted lines
        p4 = roi.copy()
        endpts = self._fit_line_endpoints(mask_y)
        if endpts:
            cv2.line(p4, endpts[0], endpts[1], (0, 220, 255), 2)    # cyan = yellow line
        endpts = self._fit_line_endpoints(mask_rw)
        if endpts:
            cv2.line(p4, endpts[0], endpts[1], (200, 200, 255), 2)  # white = right line
        if lane_center is not None:
            cx = int(lane_center * roi_w)
            cv2.line(p4, (cx, 0), (cx, roi_h - 1), (0, 255, 0), 1) # green = lane center
        p4 = cell(p4)
        caption(p4, "LANE LINES")

        # P5 — lane corridor (horizontal rungs)
        p5 = roi.copy()
        if yellow_x is not None and right_white_x is not None:
            xl = int(yellow_x     * roi_w)
            xr = int(right_white_x * roi_w)
            cv2.line(p5, (xl, 0), (xl, roi_h - 1), (0, 220, 255), 1)
            cv2.line(p5, (xr, 0), (xr, roi_h - 1), (200, 200, 255), 1)
            for i in range(5):
                row = int(roi_h * (i + 0.5) / 5)
                cv2.line(p5, (xl, row), (xr, row), (0, 255, 180), 1)
        elif yellow_x is not None:
            xl = int(yellow_x * roi_w)
            cv2.line(p5, (xl, 0), (xl, roi_h - 1), (0, 220, 255), 1)
        elif right_white_x is not None:
            xr = int(right_white_x * roi_w)
            cv2.line(p5, (xr, 0), (xr, roi_h - 1), (200, 200, 255), 1)
        p5 = cell(p5)
        caption(p5, "CORRIDOR")

        # P6 — steering arrow
        p6 = np.full((ch, cw, 3), 30, dtype=np.uint8)
        base = (cw // 2, ch - 6)
        # +omega = left turn → arrow leans left (negative x offset)
        lean  = int(np.clip(-omega * 18, -cw * 0.38, cw * 0.38))
        tip   = (int(np.clip(base[0] + lean, 5, cw - 5)), 8)
        color = ((0, 200, 80)   if case == "BOTH"
            else (0, 180, 255)  if case in ("YELLOW_ONLY", "WHITE_ONLY")
            else (60, 60, 200))
        cv2.arrowedLine(p6, base, tip, color, 2, tipLength=0.28)
        cv2.putText(p6, f"w={omega:+.2f}", (3, 12),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.32, (150, 255, 150), 1, cv2.LINE_AA)
        caption(p6, case, color)

        row1 = np.hstack([p1, p2, p3])
        row2 = np.hstack([p4, p5, p6])
        return np.vstack([row1, row2])

    # ------------------------------------------------------------------
    # Flask server
    # ------------------------------------------------------------------

    def _start_flask(self):
        app  = Flask(__name__)
        node = self

        @app.route("/")
        def index():
            return Response(
                "<html><body style='background:#111;margin:0'>"
                "<img src='/stream' style='width:100%;display:block'>"
                "</body></html>",
                mimetype="text/html")

        @app.route("/stream")
        def stream():
            def generate():
                last = None
                try:
                    while True:
                        with node._debug_lock:
                            data = node._debug_jpeg
                        if data is not None and data is not last:
                            last = data
                            yield (b"--frame\r\n"
                                   b"Content-Type: image/jpeg\r\n\r\n"
                                   + data + b"\r\n")
                        time.sleep(0.05)
                except GeneratorExit:
                    pass
            return Response(generate(),
                            mimetype="multipart/x-mixed-replace; boundary=frame")

        def _run():
            try:
                app.run(host="0.0.0.0", port=DASHBOARD_PORT,
                        debug=False, use_reloader=False)
            except OSError as e:
                rospy.logwarn(f"Dashboard unavailable: {e}")

        threading.Thread(target=_run, daemon=True).start()
        rospy.loginfo(f"Dashboard → http://{self.hostname}.local:{DASHBOARD_PORT}/")

    # ------------------------------------------------------------------
    # ASCII telemetry
    # ------------------------------------------------------------------

    def _draw_telemetry(self, case, yellow_x, right_white_x, omega):
        W = 40
        bar = [" "] * W
        bar[W // 2] = "|"
        if yellow_x is not None:
            bar[int(np.clip(yellow_x, 0, 1) * (W - 1))] = "Y"
        if right_white_x is not None:
            bar[int(np.clip(right_white_x, 0, 1) * (W - 1))] = "W"
        print(f"\r[{''.join(bar)}] {case:12} w={omega:+.2f}  fps={self._fps:.0f}",
              end="", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Run the standalone Duckiebot lane follower.")
    parser.add_argument(
        "--hostname", metavar="HOSTNAME",
        default=os.environ.get("DUCKIE_HOSTNAME") or DEFAULT_HOSTNAME,
        help=f"Robot hostname without .local (overrides DUCKIE_HOSTNAME, defaults to {DEFAULT_HOSTNAME})")
    args = parser.parse_args(rospy.myargv()[1:])

    try:
        node = SimpleLaneFollower(args.hostname)
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
