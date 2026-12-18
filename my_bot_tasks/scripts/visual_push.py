#!/usr/bin/env python3
"""Multi-object autonomous delivery loop:
SPIN_180 > SEARCH > APPROACH > SEAT > CLOSE > CLEAR_SPACE > SCAN_AFTER_GRAB >
(GO_START > FIND_BAY only if the bay was not seen) > PUSH > ENTER > RELEASE >
REVERSE > RETURN_START > (next object or DONE)

The bay (yellow strip) is locked ONCE from a good view and reused for every object.
DETOUR returns to whichever state called it (GO_START, PUSH, or RETURN_START).
Usage:
  ros2 run my_bot_tasks visual_push.py all
  ros2 run my_bot_tasks visual_push.py small_sphere
"""

import json
import math
import sys
from collections import deque

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float64MultiArray, String

# blind: front LiDAR returns closer than this are treated as the held object
# carry_w: max turn rate (rad/s) while carrying, so a big object does not bind or stall
TARGETS = {
    "small_sphere": {
        "radius": 0.10, "reach": 0.28, "extra": 0.04, "blind": 0.38, "blind_deg": 38,
        "close_lead": 0.12, "clear": 0.70, "carry_w": None,
        "open": [0.55, -0.55], "closed": [-0.17, 0.17],
    },
    "cylinder": {
        "radius": 0.10, "reach": 0.28, "extra": 0.10, "blind": 0.38, "blind_deg": 38,
        "close_lead": 0.12, "clear": 0.70, "carry_w": None,
        "open": [0.55, -0.55], "closed": [-0.17, 0.17],
    },
    "large_sphere": {
        "radius": 0.30, "reach": 0.54, "extra": 0.12, "blind": 0.75, "blind_deg": 60,
        "close_lead": 0.0, "clear": 0.95, "carry_w": 0.35,
        "open": [0.80, -0.80], "closed": [0.38, -0.38],
    },
}
DEFAULT_ORDER = ["small_sphere", "cylinder", "large_sphere"]
SEAT_AT = 1.00
STAGE = 0.70            # line-up point before the strip
BEYOND = 0.75           # push clearly past the yellow strip
EXIT_PROGRESS = -1.20   # fully clear of the bay
NEAR_BAY = -1.00        # no spinning beyond this line
EMPTY_STATES = ("SPIN_180", "APPROACH", "SEARCH", "RETURN_START")   # detour callers with open flaps
DETOUR_LEG = 1.20       # metres driven past an obstacle
PINNED = 0.75           # LiDAR distance ahead that means "divert now"
STUCK_STATES = ("SPIN_180", "APPROACH", "SEARCH", "GO_START", "PUSH", "RETURN_START", "DETOUR")
GOOD_SPAN = 0.40        # strip width (m) that counts as a reliable view
SURVEY_TIME = 13.0
SEARCH_LIMIT = 30.0     # give up looking for the target after this many seconds
SCAN_SPEED = 0.50
ONE_SPIN = 2.0 * math.pi
PUSH_LIMIT = 45.0       # sim seconds before PUSH commits to ENTER
ENTER_LIMIT = 25.0
ENTER_SPEED = 0.48      # stronger push so the large_sphere does not stall
CARRY = ("CLOSE", "CLEAR_SPACE", "SCAN_AFTER_GRAB", "GO_START", "FIND_BAY", "PUSH", "DETOUR", "ENTER",
         "RELOCATE")


def clamp(value, limit):
    return max(-limit, min(limit, value))


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def fmt(point):
    return "none" if point is None else f"({point[0]:.2f}, {point[1]:.2f})"


class VisualPusher(Node):
    def __init__(self, targets):
        super().__init__("visual_pusher", parameter_overrides=[
            Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        # Declared so the usual command line still works; strip only is used
        self.declare_parameter("use_bay_wall", False)
        self.home = (
            self.declare_parameter("home_x", 0.0).value,
            self.declare_parameter("home_y", 0.0).value,
        )
        self.start_radius = self.declare_parameter("start_radius", 0.65).value
        self.reverse_timeout = self.declare_parameter("reverse_timeout", 25.0).value
        self.large_angle = self.declare_parameter(
            "closed_angle", float(TARGETS["large_sphere"]["closed"][0])).value

        self.queue = list(targets)
        self.idx = 0
        self.target = self.queue[0]
        self.cfg = self._make_cfg(self.target)

        self.state = "SPIN_180"
        self.since = None
        self.pose = None
        self.history = deque(maxlen=200)
        self.points = []
        self.scanned = False
        self.objects = {}
        self.bay_mid = None
        self.bay_normal = None
        self.bay_span = 0.0
        self.live_span = 0.0
        self.spin_last = None
        self.spun = 0.0
        self.err = 0.0
        self.heading_err = 0.0
        self.turning = False
        self.straight = False     # steer_to hysteresis: inside the deadband
        self.lost = 0
        self.dist = math.inf
        self.seat_length = 0.0
        self.closing = False
        self.mark = (0.0, 0.0)
        self.turn = 1.0          # LEFT bias for all diversions
        self.leg = None
        self.detour_back = "PUSH"
        self.detour_t0 = 0.0
        self.detour_from = None   # where the previous detour started
        self.repeats = 0
        self.phase = "back"
        self.forced = False
        self.mark_back = (0.0, 0.0)
        self.phase_t0 = 0.0
        self.turn_extra = None
        self.ranges = []
        self.track = deque()      # (time, pose, ranges) while commanding motion
        self.search_dir = 1.0
        self.search_t0 = None     # cumulative SEARCH timer for the current target
        self.go_start_t0 = 0.0
        self.push_t0 = None
        self.retries = 0
        self.v = 0.0
        self.w = 0.0
        self.done = False

        self.create_subscription(String, "/perception/detections", self.on_det, 10)
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/diff_drive_controller/odom", self.on_odom,
                                 qos_profile_sensor_data)
        self.cmd_pub = self.create_publisher(TwistStamped, "/diff_drive_controller/cmd_vel", 10)
        self.flap_pub = self.create_publisher(Float64MultiArray, "/flap_controller/commands", 10)
        self.create_timer(0.1, self.loop)
        self.get_logger().info(f"Targets queue={self.queue}")

    def _make_cfg(self, target):
        cfg = dict(TARGETS[target])
        if target == "large_sphere":
            cfg["closed"] = [self.large_angle, -self.large_angle]
        return cfg

    # ---------------------------------------------------------------- inputs
    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = (p.x, p.y, yaw)
        self.history.append((msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, self.pose))

    def on_scan(self, msg):
        self.points = []
        for i, r in enumerate(msg.ranges):
            if max(msg.range_min, 0.13) < r < msg.range_max:
                a = wrap(msg.angle_min + i * msg.angle_increment)
                self.points.append((r * math.cos(a), r * math.sin(a), r, math.degrees(a)))
        self.ranges = [min(r, 10.0) if r == r else 10.0 for r in msg.ranges]
        self.scanned = True

    def on_det(self, msg):
        data = json.loads(msg.data)
        self.objects = data.get("objects", {})
        bay = data.get("bay")
        self.live_span = float(bay.get("span", 0.0)) if bay else 0.0
        if self.live_span < 0.08 or not self.history:
            return
        if self.state in ("ENTER", "RELEASE", "REVERSE", "DONE"):
            return
        # PERMANENT lock: once a reliable (wide) view is stored it is never overwritten,
        # not even for the next objects
        if self.bay_mid is not None and self.bay_span >= GOOD_SPAN:
            return
        good = self.live_span >= GOOD_SPAN
        # Only a sliver is stored so far: accept anything not narrower than it
        if self.bay_mid is not None and not good and self.live_span < self.bay_span - 0.05:
            return
        x, y, yaw = min(self.history, key=lambda s: abs(s[0] - data["stamp"]))[1]
        c, s = math.cos(yaw), math.sin(yaw)
        fx, fy = bay["mid"]
        mid = (x + c * fx - s * fy, y + s * fx + c * fy)
        if good:
            # The detector's normal already points away from the viewer, into the bay
            nx, ny = bay["normal"]
            normal = (c * nx - s * ny, s * nx + c * ny)
        else:
            # A sliver has no reliable direction: use robot -> strip
            d = math.dist((x, y), mid) or 1.0
            normal = ((mid[0] - x) / d, (mid[1] - y) / d)
        self.bay_mid, self.bay_normal, self.bay_span = mid, normal, self.live_span
        self.get_logger().info(
            f"Bay lock span={self.live_span:.2f} mid={fmt(mid)} normal={fmt(normal)}"
            f"{' (PERMANENT)' if good else ' (sliver, may be upgraded)'}",
            throttle_duration_sec=2.0)

    # ---------------------------------------------------------------- helpers
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def go(self, state):
        self.get_logger().info(
            f"[{self.target}] {self.state} -> {state} (bay_mid={fmt(self.bay_mid)})")
        self.state = state
        self.since = self.now()
        self.lost = 0
        self.turning = False
        self.straight = False
        self.mark = self.pose[:2]
        self.track.clear()
        if state in ("SPIN_180", "SCAN_AFTER_GRAB", "FIND_BAY"):
            self.spin_last, self.spun = None, 0.0

    def count_spin(self):
        yaw = self.pose[2]
        if self.spin_last is not None:
            self.spun += abs(wrap(yaw - self.spin_last))
        self.spin_last = yaw

    def travelled(self):
        return math.dist(self.pose[:2], self.mark)

    def drive(self, v, w):
        # Gentle turn rate while carrying a big object (large_sphere binds / stalls otherwise)
        cap = self.cfg.get("carry_w")
        if cap and self.carrying():
            w = clamp(w, cap)
        self.v += clamp(v - self.v, 0.12)
        self.w += clamp(w - self.w, 0.25)
        if v == 0.0:
            self.v = 0.0
        if w == 0.0:
            self.w = 0.0
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_footprint"
        msg.twist.linear.x = float(self.v)
        msg.twist.angular.z = float(self.w)
        self.cmd_pub.publish(msg)

    def carrying(self):
        """True when the flaps should be closed around an object."""
        if self.state == "DETOUR" and self.detour_back in EMPTY_STATES:
            return False
        return self.state in CARRY

    def obstacles(self):
        if self.carrying() or self.state == "SEAT":
            return [p for p in self.points
                    if not (p[2] < self.cfg["blind"] and abs(p[3]) <= self.cfg["blind_deg"])]
        # Flaps open: everything is real, except the target itself while it is in view
        obj = self.objects.get(self.target)
        if not obj or "dist" not in obj:
            return self.points
        bearing = -0.6 * obj["cx_norm"]
        reach = obj["dist"] + self.cfg["radius"]
        tx, ty = reach * math.cos(bearing) - 0.05, reach * math.sin(bearing)
        limit = self.cfg["radius"] + 0.15
        return [p for p in self.points if math.hypot(p[0] - tx, p[1] - ty) > limit]

    def ahead(self):
        half = 0.33 if self.carrying() or self.state == "SEAT" else 0.45
        return min((x for x, y, _, _ in self.obstacles() if x > 0 and abs(y) < half),
                   default=math.inf)

    def side_clearance(self, side):
        """Clearance on left (+1) or right (-1) in the 25-100 degree arc."""
        points = self.obstacles()
        if side > 0:
            return min((r for _, _, r, d in points if 25 < d <= 100), default=math.inf)
        return min((r for _, _, r, d in points if -100 <= d < -25), default=math.inf)

    def snag(self):
        """Something where an open flap would catch it (side-front arcs 15-55 degrees)."""
        return any(15 <= abs(d) <= 55 and r < 0.50 for _, _, r, d in self.obstacles())

    def pinned(self):
        return self.ahead() < PINNED or self.snag()

    def stuck(self):
        """Commanding motion for 3 s but the surroundings have not changed."""
        now = self.now()
        if abs(self.v) < 0.05 and abs(self.w) < 0.2:
            self.track.clear()
            return False
        self.track.append((now, self.pose, self.ranges))
        while len(self.track) > 2 and now - self.track[1][0] >= 3.0:
            self.track.popleft()
        t0, pose0, ranges0 = self.track[0]
        if now - t0 < 3.0:
            return False
        no_odom = (math.dist(self.pose[:2], pose0[:2]) < 0.08
                   and abs(wrap(self.pose[2] - pose0[2])) < 0.15)
        # Wheels can slip and fake odometry, so also compare the scans
        same_scan = (len(ranges0) == len(self.ranges) > 0 and
                     sum(abs(a - b) for a, b in zip(ranges0, self.ranges))
                     / len(self.ranges) < 0.03)
        return no_odom or same_scan

    def behind(self):
        return min((-x for x, y, _, _ in self.points if x < 0 and abs(y) < 0.30),
                   default=math.inf)

    def inside_bay(self):
        if self.bay_mid is None:
            return False
        _, _, _, _, progress, side = self.bay_frame()
        return NEAR_BAY < progress < 1.3 and abs(side) < 0.80

    def open_side(self):
        """Default to LEFT (+1.0) unless left is genuinely blocked."""
        left = self.side_clearance(1.0)
        right = self.side_clearance(-1.0)
        # Only go right if left < 0.55 AND right > 0.85
        if left < 0.55 and right > 0.85:
            return -1.0
        return 1.0

    def bay_frame(self):
        mx, my = self.bay_mid
        nx, ny = self.bay_normal
        dx, dy = self.pose[0] - mx, self.pose[1] - my
        return mx, my, nx, ny, dx * nx + dy * ny, -dx * ny + dy * nx

    def detour(self, back, forced=False):
        # LEFT bias: prefer diverting left unless forced by geometry
        side = self.open_side()
        near_last = (self.detour_from is not None and back == self.detour_back
                     and math.dist(self.pose[:2], self.detour_from) < 1.5)
        if near_last and self.repeats < 4:
            self.repeats += 1          # same obstacle: keep turning the same way
        else:
            self.repeats = 0
            self.turn = side
        self.detour_from = self.pose[:2]
        self.detour_back = back
        self.detour_t0 = self.now()
        self.go("DETOUR")
        self.back_off(forced)

    def back_off(self, forced):
        self.phase, self.forced = "back", forced
        self.mark_back, self.phase_t0 = self.pose[:2], self.now()
        self.turn_extra = None
        self.track.clear()

    def leave_detour(self, obj):
        back = self.detour_back
        if back == "APPROACH":
            if self.pinned():
                self.search_dir, back = self.turn, "SEARCH"    # turn further away
            elif not obj:
                self.search_dir, back = -self.turn, "SEARCH"   # look back for it
        self.go(back)

    def start_push(self):
        self.push_t0 = self.now()
        self.retries = 0
        self.go("PUSH")

    def steer_to(self, x, y, speed):
        err = wrap(math.atan2(y - self.pose[1], x - self.pose[0]) - self.pose[2])
        self.heading_err = err
        if abs(err) > 1.2:
            self.turning = True
        elif abs(err) < 0.5:
            self.turning = False
        if self.turning:
            self.drive(0.0, math.copysign(0.80, err))
            return
        # Deadband with hysteresis: go straight inside 0.14 rad, only steer again past 0.22 rad
        if abs(err) < 0.14:
            self.straight = True
        elif abs(err) > 0.22:
            self.straight = False
        turn = 0.0 if self.straight else clamp(1.2 * err, 0.70)
        self.drive(speed * max(0.5, 1.0 - 0.5 * abs(err)), turn)

    def diagnostics(self, final):
        if self.bay_mid is None:
            where = "gap=n/a side=n/a progress=n/a"
        else:
            mx, my, nx, ny, progress, side = self.bay_frame()
            gap = math.dist(self.pose[:2], (mx - STAGE * nx, my - STAGE * ny))
            where = f"gap={gap:.2f} side={side:.2f} progress={progress:.2f}"
        self.get_logger().info(
            f"[{self.target}] {self.state} {where} final={final:.2f} "
            f"ahead={self.ahead():.2f} heading_err={self.heading_err:.2f} "
            f"span={self.bay_span:.2f} v={self.v:.2f} w={self.w:.2f}",
            throttle_duration_sec=1.0)

    # ---------------------------------------------------------------- state machine
    def loop(self):
        if self.now() == 0.0:
            return
        if self.pose is None or not self.scanned:
            self.get_logger().warn("Waiting for /scan and odom...", throttle_duration_sec=2.0)
            return
        if self.since is None:
            self.since, self.mark = self.now(), self.pose[:2]
        t = self.now() - self.since
        cfg = self.cfg
        obj = self.objects.get(self.target)
        final = BEYOND + cfg["radius"] - cfg["reach"]
        clear = cfg["clear"]
        self.diagnostics(final)

        if cfg["close_lead"] > 0.0 and self.state == "SEAT" and not self.closing:
            remaining = self.seat_length - self.travelled()
            if (remaining <= min(cfg["close_lead"], 0.55 * self.seat_length)
                    and self.travelled() >= 0.08):
                self.closing = True
        closed = self.carrying() or (self.state == "SEAT" and self.closing)
        self.flap_pub.publish(Float64MultiArray(data=cfg["closed"] if closed else cfg["open"]))

        if self.state in STUCK_STATES and self.stuck():
            self.get_logger().warn(f"STUCK in {self.state}: backing off")
            self.track.clear()
            if self.state == "DETOUR":
                if self.phase == "back":
                    self.phase = "turn"        # cannot reverse further: try turning
                else:
                    self.back_off(True)
                return
            if not self.inside_bay():
                self.drive(0.0, 0.0)
                self.detour(self.state, forced=True)
                return
            if self.state == "RETURN_START":
                self.go_start_t0 = self.now()
                self.go("REVERSE")
                return

        if self.state == "SPIN_180":
            # Turn 180 degrees to face the field; approach the target as soon as it is seen
            self.count_spin()
            if obj:
                self.err, self.dist = obj["cx_norm"], obj.get("dist", math.inf)
                self.go("APPROACH")
            elif self.spun < math.pi:
                self.drive(0.0, SCAN_SPEED)
            else:
                self.drive(0.0, 0.0)
                self.go("SEARCH")

        elif self.state == "SEARCH":
            if self.search_t0 is None:
                self.search_t0 = self.now()
            if self.now() - self.search_t0 > SEARCH_LIMIT and not obj:
                self.drive(0.0, 0.0)
                self.get_logger().warn(
                    f"SEARCH timeout for {self.target} after {SEARCH_LIMIT:.0f}s: "
                    f"skipping to RETURN_START")
                self.search_t0 = None
                self.go("RETURN_START")
            elif self.pinned() and not self.inside_bay():
                self.drive(0.0, 0.0)
                self.detour("SEARCH")
            elif obj:
                self.err, self.dist = obj["cx_norm"], obj.get("dist", math.inf)
                self.go("APPROACH")
            elif t % 18 < SURVEY_TIME:
                self.drive(0.0, 0.60 * self.search_dir)
            elif self.ahead() > 0.75:
                self.drive(0.55, 0.0)
            else:
                self.drive(0.0, 0.85 * self.open_side())

        elif self.state == "APPROACH":
            if not obj:
                self.lost += 1
                if self.lost > 5:
                    self.drive(0.0, 0.0)
                    self.go("SEARCH")
                else:
                    self.drive(self.v * 0.5, 0.0)
                return
            self.lost = 0
            self.err += 0.4 * (obj["cx_norm"] - self.err)      # smoothed bearing
            self.dist = obj.get("dist", self.dist)
            err = 0.0 if abs(self.err) < 0.05 else self.err    # deadband: no oscillation
            turn = clamp(-0.7 * err, 0.40)
            ahead = self.ahead()
            # Divert if pinned, UNLESS target is centered AND at SEAT_AT distance.
            target_centered = (self.dist <= SEAT_AT and abs(self.err) < 0.09)
            if self.pinned() and not target_centered and not self.inside_bay():
                self.drive(0.0, 0.0)
                self.detour("APPROACH")
                self.get_logger().warn(
                    f"APPROACH -> DETOUR ahead={ahead:.2f} dist={self.dist:.2f} "
                    f"err={self.err:.2f} turn={self.turn:+.0f}",
                    throttle_duration_sec=1.0)
                return
            if self.dist <= SEAT_AT:
                if abs(self.err) < 0.09:
                    self.seat_length = max(0.20, self.dist - cfg["reach"] + cfg["extra"])
                    self.search_t0 = None
                    self.closing = False
                    self.go("SEAT")
                else:
                    self.drive(-0.10, turn)
            else:
                speed = min(0.60, 0.22 + 0.35 * (self.dist - SEAT_AT))
                self.drive(speed * max(0.2, 1 - 2 * abs(err)), turn)

        elif self.state == "SEAT":
            if self.seat_length - self.travelled() > 0.0 and t < 10.0:
                self.drive(0.28, 0.0)
            else:
                self.drive(0.0, 0.0)
                self.go("CLOSE")

        elif self.state == "CLOSE":
            self.drive(0.0, 0.0)
            if t > 0.8:
                self.turn = self.open_side()
                self.go("CLEAR_SPACE")

        elif self.state == "CLEAR_SPACE":
            if self.ahead() < clear and t < 8.0:
                self.drive(0.0, 0.40 * self.turn)
            else:
                self.go("SCAN_AFTER_GRAB")

        elif self.state == "SCAN_AFTER_GRAB":
            # STRICTLY ONE spin (<= 2*pi). Bay already locked (this or an earlier object)
            # -> no spin at all, go straight to the bay.
            if self.bay_mid is not None and self.bay_span >= GOOD_SPAN:
                self.drive(0.0, 0.0)
                self.get_logger().info("Bay known: going straight to the bay")
                self.start_push()
            else:
                self.count_spin()
                if self.spun >= ONE_SPIN or t > 25.0:
                    # One spin finished without a good view: drive to the pad, spin once more there
                    self.drive(0.0, 0.0)
                    self.get_logger().warn("Bay not found in one spin: GO_START")
                    self.go_start_t0 = self.now()
                    self.go("GO_START")
                else:
                    self.drive(0.0, SCAN_SPEED)

        elif self.state == "GO_START":
            # Only reached when the bay was NOT found after grabbing
            gap = math.dist(self.pose[:2], self.home)
            if self.bay_mid is not None and self.bay_span >= GOOD_SPAN:
                self.drive(0.0, 0.0)
                self.start_push()
            elif gap <= self.start_radius or self.now() - self.go_start_t0 >= 35.0:
                self.drive(0.0, 0.0)
                self.get_logger().info(f"Leaving GO_START, {gap:.2f} m from start pad")
                if self.bay_mid is not None:
                    self.start_push()
                else:
                    self.go("FIND_BAY")
            elif self.ahead() < PINNED:
                self.detour("GO_START")
            else:
                self.steer_to(*self.home, 0.50)

        elif self.state == "FIND_BAY":
            # STRICTLY ONE spin at the start pad; stop the moment a good view is locked
            self.count_spin()
            full_turn = self.spun >= ONE_SPIN
            if self.bay_span >= GOOD_SPAN or (full_turn and self.bay_mid is not None):
                self.drive(0.0, 0.0)
                self.start_push()
            elif not full_turn and t < 40.0:
                self.drive(0.0, SCAN_SPEED)
            else:
                self.get_logger().warn(
                    "No yellow strip after one spin: moving to a new viewpoint")
                self.leg = None
                self.go("RELOCATE")

        elif self.state == "RELOCATE":
            # Fallback only: without a bay the robot would otherwise have nowhere to go
            if self.bay_mid is not None:
                self.start_push()
            elif self.travelled() >= 1.0 or t > 20.0:
                self.drive(0.0, 0.0)
                self.go("FIND_BAY")
            elif self.ahead() > clear:
                self.drive(0.40, 0.0)
            else:
                self.drive(0.0, 0.60 * self.open_side())

        elif self.state == "PUSH":
            mx, my, nx, ny, progress, side = self.bay_frame()
            goal = (mx - STAGE * nx, my - STAGE * ny)
            gap = math.dist(self.pose[:2], goal)
            lined_up = abs(side) < 0.25 and -STAGE - 0.2 < progress < final
            # Do NOT skip DETOUR near the bay if we are to the side/behind the walls
            bay_mouth = abs(side) < 0.35 and progress < 0.0
            if lined_up or (bay_mouth and gap < 0.20):
                self.go("ENTER")
            elif self.now() - self.push_t0 > PUSH_LIMIT:
                self.get_logger().warn(
                    f"PUSH timeout: gap={gap:.2f} side={side:.2f} -> ENTER")
                self.go("ENTER")
            # Trigger detour if pinned, UNLESS we are cleanly in front of the bay mouth
            elif gap > 0.50 and self.ahead() < PINNED and not bay_mouth:
                self.detour("PUSH")   # not near the bay, whose walls are expected
            else:
                self.steer_to(*goal, 0.50)

        elif self.state == "DETOUR":
            empty = self.detour_back in EMPTY_STATES
            if empty and self.inside_bay():
                self.go_start_t0 = self.now()
                self.go("REVERSE")
                return
            if self.now() - self.detour_t0 > 40.0:
                self.leave_detour(obj)
                return
            ahead = self.ahead()
            if self.phase == "back":
                # Step 1: straight back so the flaps clear the obstacle
                wanted = self.forced or ahead < 0.70 or (empty and self.snag())
                enough = (math.dist(self.pose[:2], self.mark_back) >= 0.50
                          or (not self.forced and ahead >= 0.75 and not (empty and self.snag()))
                          or self.behind() < 0.45 or self.now() - self.phase_t0 > 4.0)
                if wanted and not enough:
                    self.drive(-0.30, 0.0)
                else:
                    self.drive(0.0, 0.0)
                    self.phase = "turn"
                    self.track.clear()
            elif self.phase == "turn":
                # Step 2: turn (LEFT-biased) until ahead >= 0.90 PLUS 0.45 rad extra margin
                yaw = self.pose[2]
                if self.turn_extra is None:
                    if ahead >= 0.90:
                        self.turn_extra, self.spin_last = 0.0, yaw
                else:
                    self.turn_extra += abs(wrap(yaw - self.spin_last))
                    self.spin_last = yaw
                    if ahead < PINNED:
                        self.turn_extra = None
                if self.turn_extra is not None and self.turn_extra >= 0.45:
                    self.drive(0.0, 0.0)
                    self.phase, self.mark_back = "drive", self.pose[:2]
                    self.track.clear()
                else:
                    self.drive(0.0, 0.60 * self.turn)
            else:
                # Step 3: drive well past (DETOUR_LEG) before looking at the goal again
                if ahead < PINNED or (empty and self.snag()):
                    self.drive(0.0, 0.0)
                    self.back_off(False)
                elif math.dist(self.pose[:2], self.mark_back) < DETOUR_LEG:
                    self.drive(0.40, 0.0)
                else:
                    self.drive(0.0, 0.0)
                    self.leave_detour(obj)

        elif self.state == "ENTER":
            mx, my, nx, ny, progress, side = self.bay_frame()
            blocked = self.ahead() < 0.40
            inside = progress >= final or (blocked and progress >= final - 0.10)
            # Enter dead-centre through the bay mouth (relaxed after 2 retries)
            centred = abs(side) < 0.28 or self.retries >= 2
            if inside and centred:
                self.get_logger().info(
                    f"ENTER complete: progress={progress:.2f} side={side:.2f}")
                self.drive(0.0, 0.0)
                self.go("RELEASE")
            elif inside or blocked or t > ENTER_LIMIT:
                self.drive(0.0, 0.0)
                self.retries += 1
                self.get_logger().warn(
                    f"ENTER retry {self.retries}: progress={progress:.2f} side={side:.2f} "
                    f"ahead={self.ahead():.2f}")
                if progress > 0.05 and abs(side) < 0.45:
                    self.go("RELEASE")        # object is already past the strip
                else:
                    self.push_t0 = self.now()
                    if blocked:
                        self.detour("PUSH")
                    else:
                        self.go("PUSH")
            else:
                aim = min(final + 0.3, progress + 0.6)  # follow the centre line in
                self.steer_to(mx + aim * nx, my + aim * ny, ENTER_SPEED)

        elif self.state == "RELEASE":
            self.drive(0.0, 0.0)       # flaps open (RELEASE is not a carrying state)
            if t > 1.2:
                self.go_start_t0 = self.now()
                self.go("REVERSE")

        elif self.state == "REVERSE":
            # Back out with flaps open. Straight while near the bay, then steer home.
            gap = math.dist(self.pose[:2], self.home)
            err_back = wrap(math.atan2(self.home[1] - self.pose[1],
                                       self.home[0] - self.pose[0]) - (self.pose[2] + math.pi))
            if self.bay_mid is not None:
                progress = self.bay_frame()[4]
                clear_of_bay = not self.inside_bay() and (
                    progress <= EXIT_PROGRESS or self.travelled() >= 2.0)
            else:
                progress = float("nan")
                clear_of_bay = self.travelled() >= 1.50
            late = self.now() - self.go_start_t0 > self.reverse_timeout
            v, w = -0.45, 0.0
            if clear_of_bay:
                w = clamp(1.2 * err_back, 0.45)
            if clear_of_bay and gap <= self.start_radius:
                self.drive(0.0, 0.0)
                self.go("RETURN_START")
            elif clear_of_bay and (late or abs(err_back) > 1.4 or self.behind() < 0.55):
                # Safe to turn here, so finish the trip driving forwards
                self.drive(0.0, 0.0)
                self.go("RETURN_START")
            elif self.behind() < 0.40:
                self.drive(0.0, 0.0)   # never back into something
                if not self.inside_bay():
                    self.go("RETURN_START")
            else:
                self.drive(v, w)
            self.get_logger().info(
                f"REVERSE progress={progress:.2f} gap={gap:.2f} err_back={err_back:.2f} "
                f"v={self.v:.2f} w={self.w:.2f} behind={self.behind():.2f}",
                throttle_duration_sec=1.0)
            if late and not clear_of_bay:
                self.get_logger().warn("Reverse timeout but still near the bay: not turning",
                                       throttle_duration_sec=3.0)

        elif self.state == "RETURN_START":
            gap = math.dist(self.pose[:2], self.home)
            if gap <= self.start_radius:
                self.drive(0.0, 0.0)
                self.get_logger().info(f"Finished {self.target} (gap={gap:.2f} m)")
                if self.idx + 1 < len(self.queue):
                    self.idx += 1
                    self.target = self.queue[self.idx]
                    self.cfg = self._make_cfg(self.target)
                    self.err, self.dist = 0.0, math.inf
                    self.search_dir, self.detour_from = 1.0, None
                    self.search_t0 = None
                    self.closing = False
                    self.go("SPIN_180")
                else:
                    self.go("DONE")
            elif self.ahead() < PINNED:
                if self.inside_bay():
                    self.go_start_t0 = self.now()
                    self.go("REVERSE")        # back away, never spin in here
                else:
                    self.detour("RETURN_START")
            else:
                self.steer_to(*self.home, 0.50)

        else:
            self.drive(0.0, 0.0)
            if t > 0.5:
                self.get_logger().info("All queued targets delivered!")
                self.done = True


def main():
    rclpy.init()
    args = rclpy.utilities.remove_ros_args(sys.argv)[1:]
    if not args or args == ["all"]:
        targets = DEFAULT_ORDER
    else:
        for name in args:
            if name not in TARGETS:
                print(f"Unknown target '{name}'. Choose 'all' or from: {', '.join(TARGETS)}")
                rclpy.shutdown()
                sys.exit(1)
        targets = args
    node = VisualPusher(targets)
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
