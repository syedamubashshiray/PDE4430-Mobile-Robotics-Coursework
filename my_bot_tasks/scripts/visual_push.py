#!/usr/bin/env python3
"""Multi-object autonomous delivery loop:
SPIN_180 > SEARCH > APPROACH > SEAT > CLOSE > CLEAR_SPACE > SCAN_AFTER_GRAB >
(GO_START > FIND_BAY only if the bay was not seen) > PUSH > ENTER > RELEASE >
REVERSE > RETURN_START > (next object or DONE)

The bay (yellow strip) is only detected AFTER grabbing, locked ONCE from a good
view, and reused for every subsequent object.
PUSH / GO_START / RETURN_START use steer_avoid() (360-deg LiDAR corridor selection
with world-frame hysteresis) so obstacles are wrapped smoothly without DETOUR loops.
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
        "radius": 0.30, "reach": 0.54, "extra": 0.12, "blind": 0.45, "blind_deg": 40,
        "close_lead": 0.0, "clear": 0.95, "carry_w": 0.28,
        "open": [0.80, -0.80], "closed": [0.48, -0.48],
    },
}
DEFAULT_ORDER = ["small_sphere", "cylinder", "large_sphere"]
SEAT_AT = 1.00
STAGE = 1.05            # line-up point before the strip (room to square up)
BEYOND = 0.35           # place ball cleanly past the yellow strip
EXIT_PROGRESS = -1.20   # fully clear of the bay
NEAR_BAY = -1.00        # no spinning beyond this line
EMPTY_STATES = ("SPIN_180", "APPROACH", "SEARCH", "RETURN_START")
DETOUR_LEG = 0.50       # short escape leg when truly boxed in
PINNED = 0.45           # used by SEARCH/APPROACH open-flap safety
HARD_STOP = 0.32        # nose-up emergency detour threshold for steer_avoid states
STUCK_STATES = ("SPIN_180", "APPROACH", "SEARCH", "GO_START", "PUSH", "RETURN_START", "DETOUR")
GOOD_SPAN = 0.75        # unobstructed strip width (m) for permanent lock
SURVEY_TIME = 5.0
SEARCH_LIMIT = 90.0
SCAN_SPEED = 0.65
ONE_SPIN = 2.0 * math.pi
PUSH_LIMIT = 60.0
ENTER_LIMIT = 25.0
ENTER_SPEED = 0.48
CARRY = ("CLOSE", "CLEAR_SPACE", "SCAN_AFTER_GRAB", "GO_START", "FIND_BAY", "PUSH", "DETOUR", "ENTER",
         "RELOCATE")

# ---- cylinder-only tuning (spheres never read these) ----
CYL_SEAT_DIST = 1.35        # start the final straight-in grab from this distance
CYL_SEAT_ERR = 0.14         # max bearing error (rad) allowed to start the grab
CYL_LOST_LIMIT = 150        # ticks (0.1 s each) to keep driving to a remembered cylinder
CYL_TARGET_BLEND = 0.35     # low-pass on the world-frame target estimate (less jitter)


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
        self.bay_lock_dist = None     # robot -> bay distance when the lock was taken
        self.spin_last = None
        self.spun = 0.0
        self.err = 0.0
        self.heading_err = 0.0
        self.turning = False
        self.straight = False
        self.avoid_world_yaw = None   # world-frame memory to prevent oscillation around pillars
        self.lost = 0
        self.dist = math.inf
        self.target_world = None
        self.seat_length = 0.0
        self.closing = False
        self.mark = (0.0, 0.0)
        self.turn = 1.0
        self.leg = None
        self.detour_back = "PUSH"
        self.detour_t0 = 0.0
        self.detour_from = None
        self.phase = "back"
        self.forced = False
        self.mark_back = (0.0, 0.0)
        self.phase_t0 = 0.0
        self.turn_extra = None
        self.ranges = []
        self.track = deque()
        self.search_dir = 1.0
        self.search_t0 = None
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
        min_span = 0.03 if self.target == "cylinder" else 0.08
        if self.live_span < min_span or not self.history:
            return
        # CYLINDER FIX: a permanent lock taken from far away can have a depth error of 0.5 m or
        # more (camera range is optimistic at distance), so the cylinder was released ON the strip.
        # While pushing/entering, correct ONLY the depth of the lock (along the bay normal) using
        # any closer, still-reliable view. Lateral position and normal are left untouched.
        if (self.target == "cylinder" and self.bay_mid is not None and self.bay_normal is not None
                and self.bay_span >= GOOD_SPAN and self.live_span >= 0.15
                and self.bay_lock_dist is not None and self.state in ("PUSH", "ENTER")):
            rx, ry, ryaw = min(self.history, key=lambda s: abs(s[0] - data["stamp"]))[1]
            cr, sr = math.cos(ryaw), math.sin(ryaw)
            fx, fy = bay["mid"]
            new_mid = (rx + cr * fx - sr * fy, ry + sr * fx + cr * fy)
            d_new = math.dist((rx, ry), new_mid)
            if d_new < self.bay_lock_dist - 0.10:
                nx, ny = self.bay_normal
                shift = (new_mid[0] - self.bay_mid[0]) * nx + (new_mid[1] - self.bay_mid[1]) * ny
                shift = clamp(shift, 1.0)
                self.bay_mid = (self.bay_mid[0] + shift * nx, self.bay_mid[1] + shift * ny)
                self.bay_lock_dist = d_new
                self.get_logger().info(
                    f"Bay depth refined by {shift:+.2f} m from {d_new:.2f} m away -> mid={fmt(self.bay_mid)}",
                    throttle_duration_sec=1.0)
            return
        # Only detect/lock the bay strip AFTER grabbing the object
        if not self.carrying() or self.state in ("ENTER", "RELEASE", "REVERSE", "DONE"):
            return
        # PERMANENT lock once a wide reliable view is stored
        if self.bay_mid is not None and self.bay_span >= GOOD_SPAN:
            return
        good = self.live_span >= GOOD_SPAN
        keep_span = self.bay_span if self.target == "cylinder" else self.bay_span - 0.05
        if self.bay_mid is not None and not good and self.live_span < keep_span:
            return
        x, y, yaw = min(self.history, key=lambda s: abs(s[0] - data["stamp"]))[1]
        c, s = math.cos(yaw), math.sin(yaw)
        fx, fy = bay["mid"]
        mid = (x + c * fx - s * fy, y + s * fx + c * fy)
        use_fit = good or (self.target == "cylinder" and self.live_span >= 0.45)
        if use_fit:
            nx, ny = bay["normal"]
            normal = (c * nx - s * ny, s * nx + c * ny)
        else:
            d = math.dist((x, y), mid) or 1.0
            normal = ((mid[0] - x) / d, (mid[1] - y) / d)
        if self.target == "cylinder":
            hx, hy = mid[0] - self.home[0], mid[1] - self.home[1]
            hd = math.hypot(hx, hy) or 1.0
            if (normal[0] * hx + normal[1] * hy) / hd < -0.5:
                normal = (-normal[0], -normal[1])
                self.get_logger().warn(
                    f"Flipped inverted bay normal -> {fmt(normal)} (robot={fmt((x, y))})")
        self.bay_mid, self.bay_normal, self.bay_span = mid, normal, self.live_span
        self.bay_lock_dist = math.dist((x, y), mid)
        self.get_logger().info(
            f"Bay lock span={self.live_span:.2f} mid={fmt(mid)} normal={fmt(normal)} robot={fmt((x, y))}"
            f"{' (PERMANENT)' if good else ' (sliver, may be upgraded)'}",
            throttle_duration_sec=2.0)

    # ---------------------------------------------------------------- helpers
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # STARTPAD_BAY_SCAN_PATCH
    def _cyl_startpad_scan_step(self):
        now_t = self.now() if hasattr(self, 'now') else 0.0
        if not hasattr(self, '_cyl_scan_t0'):
            self._cyl_scan_t0 = now_t
        elapsed = now_t - self._cyl_scan_t0
        has_bay = bool(
            getattr(self, 'bay_seen', False)
            or getattr(self, 'bay_mid', None) is not None
            or getattr(self, 'bay_rect', None) is not None
        )
        if has_bay and elapsed > 2.5:
            delattr(self, '_cyl_scan_t0')
            self.retries = 0
            self.start_push()   # FIX: was self.go('PUSH') which left push_t0 = None and crashed PUSH
            return True
        pad = (
            getattr(self, 'start_pad', None)
            or getattr(self, 'start_pose', None)
            or getattr(self, 'home_pose', None)
        )
        pose = getattr(self, 'pose', None)
        if pad is not None and pose is not None and len(pad) >= 2 and len(pose) >= 2:
            dx, dy = pad[0] - pose[0], pad[1] - pose[1]
            if (dx * dx + dy * dy) ** 0.5 > 0.65 and elapsed < 12.0:
                yaw = pose[2] if len(pose) > 2 else 0.0
                err = (math.atan2(dy, dx) - yaw + math.pi) % (2 * math.pi) - math.pi
                if abs(err) > 0.35:
                    self.drive(0.0, max(-0.55, min(0.55, 1.2 * err)))
                else:
                    self.drive(0.22, max(-0.35, min(0.35, 0.8 * err)))
                return True
        if elapsed < 18.0:
            self.drive(0.0, 0.45)
            return True
        delattr(self, '_cyl_scan_t0')
        return False

    def go(self, state):
        self.get_logger().info(
            f"[{self.target}] {self.state} -> {state} (bay_mid={fmt(self.bay_mid)})")
        self.state = state
        self.since = self.now()
        self.lost = 0
        self.turning = False
        self.straight = False
        self.avoid_world_yaw = None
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
        cap = self.cfg.get("carry_w")
        if cap and self.carrying():
            limit = max(cap, 0.35) if abs(v) < 0.05 else cap
            w = clamp(w, limit)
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
        if self.state == "DETOUR" and self.detour_back in EMPTY_STATES:
            return False
        return self.state in CARRY

    def obstacles(self):
        if self.carrying() or self.state == "SEAT":
            if self.target == "cylinder":
                return [p for p in self.points
                        if not ((p[2] < self.cfg["blind"] and abs(p[3]) <= self.cfg["blind_deg"])
                                or (0.0 < p[0] < 0.52 and abs(p[1]) < 0.22))]
            return [p for p in self.points
                    if not (p[2] < self.cfg["blind"] and abs(p[3]) <= self.cfg["blind_deg"])]
        obj = self.objects.get(self.target)
        if not obj or "dist" not in obj:
            # CYLINDER FIX: when the cylinder is momentarily hidden, still ignore the LiDAR
            # points that belong to the cylinder itself (using the remembered world position).
            # Before, steer_avoid() treated the target as an obstacle and circled around it.
            if self.target == "cylinder" and self.state == "APPROACH" and self.target_world is not None:
                x, y, yaw = self.pose
                c, s = math.cos(yaw), math.sin(yaw)
                dx, dy = self.target_world[0] - x, self.target_world[1] - y
                tx, ty = c * dx + s * dy, -s * dx + c * dy
                limit = self.cfg["radius"] + 0.15
                return [p for p in self.points if math.hypot(p[0] - tx, p[1] - ty) > limit]
            return self.points
        bearing = -0.6 * obj["cx_norm"]
        reach = obj["dist"] + self.cfg["radius"]
        tx, ty = reach * math.cos(bearing) - 0.05, reach * math.sin(bearing)
        limit = self.cfg["radius"] + 0.15
        return [p for p in self.points if math.hypot(p[0] - tx, p[1] - ty) > limit]

    def ahead(self):
        if self.target == "cylinder" and (self.carrying() or self.state == "SEAT"):
            return min((x for x, y, _, d in self.obstacles()
                        if x > 0 and abs(y) < 0.26 and abs(d) <= 55),
                       default=math.inf)
        half = 0.33 if self.carrying() or self.state == "SEAT" else 0.45
        return min((x for x, y, _, _ in self.obstacles() if x > 0 and abs(y) < half),
                   default=math.inf)

    def center_ahead(self):
        """Narrow forward corridor so the bay's own side walls do not trip ENTER."""
        return min((x for x, y, _, d in self.obstacles()
                    if x > 0 and abs(y) < 0.16 and abs(d) < 30),
                   default=math.inf)

    def side_clearance(self, side):
        points = self.obstacles()
        if side > 0:
            return min((r for _, _, r, d in points if 25 < d <= 100), default=math.inf)
        return min((r for _, _, r, d in points if -100 <= d < -25), default=math.inf)

    def snag(self):
        return any(15 <= abs(d) <= 55 and r < 0.50 for _, _, r, d in self.obstacles())

    def pinned(self):
        return self.ahead() < PINNED or self.snag()

    def stuck(self):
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
        """Pick whichever side genuinely has more clearance."""
        return 1.0 if self.side_clearance(1.0) >= self.side_clearance(-1.0) else -1.0

    def bay_frame(self):
        mx, my = self.bay_mid
        nx, ny = self.bay_normal
        dx, dy = self.pose[0] - mx, self.pose[1] - my
        return mx, my, nx, ny, dx * nx + dy * ny, -dx * ny + dy * nx

    def detour(self, back, forced=False):
        # CYLINDER_GAP_COMMIT_PATCH
        if getattr(self, "target", None) == "cylinder":
            now_t = self.now() if hasattr(self, "now") else 0.0
            last_d = getattr(self, "_cyl_last_detour", -999.0)
            if now_t - last_d < 10.0 and getattr(self, "state", "") == "DETOUR":
                return
            self._cyl_last_detour = now_t
        side = self.open_side()
        near_last = (self.detour_from is not None and back == self.detour_back
                     and math.dist(self.pose[:2], self.detour_from) < 1.2)
        # Flip direction if forced to detour again near the same spot
        self.turn = -self.turn if near_last else side
        self.detour_from = self.pose[:2]
        self.detour_back = back
        self.detour_t0 = self.now()
        self.go("DETOUR")
        self.back_off(forced)

    def back_off(self, forced):
        self.phase = "turn" if (self.carrying() and self.target == "large_sphere") else "back"
        self.forced = forced
        self.mark_back, self.phase_t0 = self.pose[:2], self.now()
        self.turn_extra = None
        self.track.clear()

    def leave_detour(self, obj):
        back = self.detour_back
        if back == "APPROACH":
            if self.pinned():
                self.search_dir, back = self.turn, "SEARCH"
            elif not obj:
                self.search_dir, back = -self.turn, "SEARCH"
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
        if abs(err) < 0.14:
            self.straight = True
        elif abs(err) > 0.22:
            self.straight = False
        turn = 0.0 if self.straight else clamp(1.2 * err, 0.70)
        self.drive(speed * max(0.5, 1.0 - 0.5 * abs(err)), turn)

    def steer_avoid(self, x, y, speed):
        """Drive smoothly toward (x, y) while wrapping around obstacles via 360-deg LiDAR.
        Returns False only if every candidate direction is boxed in (< 0.55 m)."""
        yaw = self.pose[2]
        goal_dist = math.dist(self.pose[:2], (x, y))
        goal_rel = wrap(math.atan2(y - self.pose[1], x - self.pose[0]) - yaw)
        self.heading_err = goal_rel
        corridor_half = 0.50 if (self.carrying() and self.target == "large_sphere") else 0.42
        # CYLINDER: slightly narrower corridor when empty-handed so it can slip between pillars
        if self.target == "cylinder" and not self.carrying():
            corridor_half = 0.36
        max_look = min(2.2, max(0.85, goal_dist + 0.35))
        obs = [(px, py) for px, py, r, _ in self.obstacles() if r <= max_look + corridor_half]

        def ray_clear(ang):
            ca, sa = math.cos(ang), math.sin(ang)
            clr = max_look
            for px, py in obs:
                fwd = px * ca + py * sa
                if fwd <= 0.10 or fwd >= clr:
                    continue
                if abs(-px * sa + py * ca) < corridor_half:
                    clr = fwd
            return clr

        # Straight corridor is clear: drive directly with zero detour bias
        if ray_clear(goal_rel) >= max_look - 0.05:
            self.avoid_world_yaw = None
            self.steer_to(x, y, speed)
            return True

        prev_rel = wrap(self.avoid_world_yaw - yaw) if self.avoid_world_yaw is not None else None
        best = None
        best_cost = math.inf
        for ang_deg in range(-170, 181, 10):
            ang = math.radians(ang_deg)
            clr = ray_clear(ang)
            if clr < 0.55:
                continue
            if self.target == "cylinder":
                # CYLINDER FIX: stay pointed at the goal. The old cost (3.0 * (1.5 - clr)) made a
                # long open corridor AWAY from the goal beat a short one toward it -> wandering.
                goal_cost = 1.5 * abs(wrap(ang - goal_rel))
                clr_cost = 1.5 * (max_look - min(clr, max_look))
            else:
                goal_cost = abs(wrap(ang - goal_rel))
                clr_cost = 3.0 * (1.5 - min(clr, 1.5))
            mem_w = 2.2 if self.target == "cylinder" else 0.55
            mem_cost = mem_w * abs(wrap(ang - prev_rel)) if prev_rel is not None else 0.0
            cost = goal_cost + clr_cost + mem_cost
            if cost < best_cost:
                best_cost = cost
                best = (ang, clr)

        if best is None:
            return False

        best_ang, best_clr = best
        self.avoid_world_yaw = wrap(yaw + best_ang)
        if abs(best_ang) > 1.0:
            self.turning = True
        elif abs(best_ang) < 0.45:
            self.turning = False
        if self.turning:
            self.drive(0.0, math.copysign(0.70, best_ang))
            return True
        if abs(best_ang) < 0.12:
            self.straight = True
        elif abs(best_ang) > 0.20:
            self.straight = False
        turn = 0.0 if self.straight else clamp(1.1 * best_ang, 0.65)
        clr_scale = min(1.0, max(0.35, (best_clr - 0.35) / 1.0))
        ang_scale = max(0.45, 1.0 - 0.55 * abs(best_ang))
        self.drive(speed * clr_scale * ang_scale, turn)
        return True

    def diagnostics(self, final):
        if self.bay_mid is None:
            where = "gap=n/a side=n/a progress=n/a"
        else:
            mx, my, nx, ny, progress, side = self.bay_frame()
            gap = math.dist(self.pose[:2], (mx - STAGE * nx, my - STAGE * ny))
            where = f"gap={gap:.2f} side={side:.2f} progress={progress:.2f}"
        avoid = 1 if self.avoid_world_yaw is not None else 0
        self.get_logger().info(
            f"[{self.target}] {self.state} {where} final={final:.2f} "
            f"ahead={self.ahead():.2f} heading_err={self.heading_err:.2f} "
            f"span={self.bay_span:.2f} avoid={avoid} v={self.v:.2f} w={self.w:.2f}",
            throttle_duration_sec=1.0)

    # ---------------------------------------------------------------- cylinder approach
    def cylinder_approach(self, obj):
        """Cylinder-only APPROACH. Spheres never call this.
1. While the cylinder is visible, keep a smoothed world-frame position of it.
2. Far away: steer_avoid() toward that position (cylinder itself is not an obstacle).
3. Close and lined up: SEAT (straight-in grab). Close but not lined up: rotate in place.
4. If it drops out of view (too close / hidden), keep going to the remembered spot,
           then grab if lined up. Give up to SEARCH after CYL_LOST_LIMIT ticks."""
        if obj is not None:
            self.lost = 0
            self.err = float(obj["cx_norm"])
            self.dist = float(obj.get("dist") or self.dist)
            raw_err = -0.6 * self.err
            self.heading_err = raw_err
            if self.dist < 8.0 and (self.target_world is None or self.ahead() > 0.90
                                    or self.dist < 1.30):
                x, y, yaw = self.pose
                fresh = (x + self.dist * math.cos(yaw + raw_err),
                         y + self.dist * math.sin(yaw + raw_err))
                if self.target_world is None or self.dist < 1.30:
                    # close up the camera reading is accurate: trust it directly
                    self.target_world = fresh
                else:
                    a = CYL_TARGET_BLEND
                    self.target_world = (
                        self.target_world[0] + a * (fresh[0] - self.target_world[0]),
                        self.target_world[1] + a * (fresh[1] - self.target_world[1]),
                    )

            if self.dist <= CYL_SEAT_DIST:
                if abs(raw_err) < CYL_SEAT_ERR:
                    self.seat_length = max(0.20, self.dist - self.cfg["reach"] + self.cfg["extra"])
                    self.search_t0 = None
                    self.closing = False
                    self.target_world = None
                    self.go("SEAT")
                else:
                    # line up before the straight-in grab
                    self.avoid_world_yaw = None
                    self.drive(0.0, clamp(1.1 * raw_err, 0.45))
            elif self.target_world is not None:
                if not self.steer_avoid(*self.target_world, 0.45):
                    self.drive(0.0, 0.0)
                    if self.retries >= 2:
                        if not self._cyl_startpad_scan_step():
                            self.detour("APPROACH", forced=True)
                    else:
                        self.detour("APPROACH", forced=True)
            else:
                self.avoid_world_yaw = None
                self.drive(0.20, clamp(1.35 * raw_err, 0.50))
            return

        # ---- cylinder not visible this tick
        self.lost += 1
        if self.target_world is None or self.lost > CYL_LOST_LIMIT:
            self.target_world = None
            self.drive(0.0, 0.0)
            self.go("SEARCH")
            return
        gap = math.dist(self.pose[:2], self.target_world)
        if gap > 0.45:
            if not self.steer_avoid(*self.target_world, 0.42):
                self.drive(0.0, 0.0)
                if self.retries >= 2:
                    if not self._cyl_startpad_scan_step():
                        self.detour("APPROACH", forced=True)
                else:
                    self.detour("APPROACH", forced=True)
            return
        # right on top of the remembered spot (it is below the camera view): line up, then grab
        e = wrap(math.atan2(self.target_world[1] - self.pose[1],
                            self.target_world[0] - self.pose[0]) - self.pose[2])
        self.heading_err = e
        if abs(e) > CYL_SEAT_ERR + 0.10:
            self.drive(0.0, clamp(1.1 * e, 0.45))
        else:
            self.seat_length = max(0.20, gap - self.cfg["reach"] + self.cfg["extra"])
            self.search_t0 = None
            self.closing = False
            self.target_world = None
            self.go("SEAT")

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
        final = (BEYOND + 0.40 if self.target == "cylinder" else BEYOND) + cfg["radius"] - cfg["reach"]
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
                if self.carrying():
                    self.leave_detour(obj)
                elif self.phase == "back":
                    self.phase = "turn"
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
            self.count_spin()
            if obj:
                self.err, self.dist = obj["cx_norm"], obj.get("dist", math.inf)
                self.go("APPROACH")
            elif self.spun < math.radians(120):  # less than 180 deg initial spin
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
            # cylinder-only approach lives in its own method (spheres untouched below)
            if self.target == "cylinder":
                self.cylinder_approach(obj)
                return
            if obj:
                self.lost = 0
                self.err += 0.4 * (obj["cx_norm"] - self.err)
                self.dist = obj.get("dist", self.dist)
                # Save world-frame position so we keep driving around pillars even if occluded
                if self.dist < 8.0:
                    bearing = -0.6 * obj["cx_norm"]
                    x, y, yaw = self.pose
                    self.target_world = (
                        x + self.dist * math.cos(yaw + bearing),
                        y + self.dist * math.sin(yaw + bearing),
                    )
            else:
                self.lost += 1
                # If we have a locked world position and are wrapping a pillar, keep going
                if self.target_world is not None and self.lost <= 35:
                    if not self.steer_avoid(*self.target_world, 0.50):
                        self.drive(0.0, 0.0)
                        self.detour("APPROACH", forced=True)
                    return
                if self.lost > 5:
                    self.drive(0.0, 0.0)
                    self.target_world = None
                    self.go("SEARCH")
                else:
                    self.drive(self.v * 0.5, 0.0)
                return

            err = 0.0 if abs(self.err) < 0.05 else self.err
            turn = clamp(-0.7 * err, 0.40)
            seat_dist = 1.15 if self.target == "large_sphere" else SEAT_AT
            seat_err = 0.18 if self.target == "large_sphere" else 0.09
            if self.dist <= seat_dist:
                if abs(self.err) < seat_err:
                    self.seat_length = max(0.20, self.dist - cfg["reach"] + cfg["extra"])
                    self.search_t0 = None
                    self.closing = False
                    self.target_world = None
                    self.go("SEAT")
                else:
                    self.avoid_world_yaw = None
                    self.drive(0.0, turn)
            elif self.dist > 1.30 and self.target_world is not None:
                # Far from the sphere: use steer_avoid() to wrap smoothly around pillars
                if not self.steer_avoid(*self.target_world, 0.55):
                    self.drive(0.0, 0.0)
                    self.detour("APPROACH", forced=True)
            else:
                # Close to the sphere: steer straight in (no steer_avoid curving around it)
                self.avoid_world_yaw = None
                speed = min(0.50, 0.22 + 0.30 * max(0.0, self.dist - seat_dist))
                self.drive(speed * max(0.25, 1.0 - 2.0 * abs(err)), turn)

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
                self.bay_mid = None
                self.bay_span = 0.0
                self.go("SCAN_AFTER_GRAB")

        elif self.state == "SCAN_AFTER_GRAB":
            if self.bay_mid is not None and (
                (t > 1.5 and self.bay_span >= 0.45)
                or (self.target == "cylinder" and t > 0.3)
            ):
                self.drive(0.0, 0.0)
                self.get_logger().info(
                    f"Bay seen (span={self.bay_span:.2f}): going to PUSH (will upgrade)")
                self.start_push()
            else:
                self.count_spin()
                if self.spun >= ONE_SPIN or t > 25.0:
                    self.drive(0.0, 0.0)
                    if self.bay_mid is not None:
                        self.get_logger().info(
                            f"One spin done (span={self.bay_span:.2f}): PUSH (will upgrade)")
                        self.start_push()
                    else:
                        self.get_logger().warn("Bay not found in one spin: GO_START")
                        self.go_start_t0 = self.now()
                        self.go("GO_START")
                else:
                    if self.target == "large_sphere":
                        self.drive(0.38, 0.22)
                    else:
                        self.drive(0.0, SCAN_SPEED)

        elif self.state == "GO_START":
            gap = math.dist(self.pose[:2], self.home)
            if self.bay_mid is not None and (
                self.bay_span >= GOOD_SPAN
                or self.target == "cylinder"
            ):
                self.drive(0.0, 0.0)
                self.start_push()
            elif gap <= self.start_radius or self.now() - self.go_start_t0 >= 35.0:
                self.drive(0.0, 0.0)
                self.get_logger().info(f"Leaving GO_START, {gap:.2f} m from start pad")
                if self.bay_mid is not None:
                    self.start_push()
                else:
                    self.go("FIND_BAY")
            elif (self.center_ahead() < HARD_STOP if self.target == "cylinder"
                  else self.ahead() < HARD_STOP) or not self.steer_avoid(*self.home, 0.50):
                if self.target == "cylinder":
                    near = min((p for p in self.obstacles() if p[0] > 0 and abs(p[1]) < 0.33),
                               key=lambda p: p[0], default=None)
                    self.get_logger().warn(
                        f"GO_START detour near={near} center={self.center_ahead():.2f} ahead={self.ahead():.2f}",
                        throttle_duration_sec=1.0)
                self.detour("GO_START", forced=True)

        elif self.state == "FIND_BAY":
            self.count_spin()
            full_turn = self.spun >= ONE_SPIN
            if (self.bay_span >= 0.35 or (full_turn and self.bay_mid is not None)
                    or (self.target == "cylinder" and self.bay_mid is not None)):
                self.drive(0.0, 0.0)
                self.start_push()
            elif not full_turn and t < 40.0:
                if self.target == "large_sphere":
                    self.drive(0.38, 0.22)
                else:
                    self.drive(0.0, SCAN_SPEED)
            else:
                self.get_logger().warn(
                    "No yellow strip after one spin: moving to a new viewpoint")
                self.leg = None
                self.go("RELOCATE")

        elif self.state == "RELOCATE":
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
            if self.target == "cylinder" and self.bay_span < 0.45:
                strip = self.objects.get("bay_strip")
                gap_mid = math.dist(self.pose[:2], (mx, my))
                if self.now() - self.push_t0 > PUSH_LIMIT:
                    self.get_logger().warn(
                        f"PUSH sliver timeout (span={self.bay_span:.2f}) -> DETOUR")
                    self.push_t0 = self.now()
                    self.detour("PUSH", forced=True)
                elif self.center_ahead() < 0.50 and gap_mid > 1.35:
                    if not self.steer_avoid(mx, my, 0.40):
                        self.detour("PUSH", forced=True)
                elif self.center_ahead() < 0.50:
                    self.drive(0.14, clamp(-0.6 * float(strip["cx_norm"]) if strip is not None else 0.25 * self.open_side(), 0.35))
                elif strip is not None:
                    raw_err = -0.6 * float(strip["cx_norm"])
                    self.heading_err = raw_err
                    if abs(raw_err) > 0.22:
                        self.drive(0.0, clamp(1.1 * raw_err, 0.45))
                    else:
                        spd = 0.30 if gap_mid > 1.20 else 0.20
                        self.drive(spd, clamp(1.1 * raw_err, 0.40))
                elif gap_mid > 0.90:
                    if not self.steer_avoid(mx, my, 0.42):
                        self.detour("PUSH", forced=True)
                else:
                    self.drive(0.0, 0.45 * self.open_side())
                return
            goal = (mx - STAGE * nx, my - STAGE * ny)
            gap = math.dist(self.pose[:2], goal)
            bay_yaw = math.atan2(ny, nx)
            head_err = wrap(bay_yaw - self.pose[2])
            if self.target == "large_sphere":
                lined_up = (abs(side) < 0.22 and -STAGE - 0.25 < progress < final
                            and abs(head_err) < 0.32)
                bay_mouth = (abs(side) < 0.22 and -0.90 < progress < 0.0
                             and abs(head_err) < 0.32)
            else:
                lined_up = abs(side) < 0.30 and -STAGE - 0.25 < progress < final
                bay_mouth = abs(side) < 0.25 and progress < 0.0
            if lined_up or (bay_mouth and gap < 0.35):
                self.go("ENTER")
            elif (self.target == "large_sphere" and gap < 0.50 and abs(side) < 0.35
                  and progress < 0.0 and abs(head_err) >= 0.32):
                self.drive(0.0, clamp(1.0 * head_err, 0.35))
            elif self.now() - self.push_t0 > PUSH_LIMIT:
                if gap < 1.2 and abs(side) < 0.35 and abs(head_err) < 0.45:
                    self.get_logger().warn(
                        f"PUSH timeout near bay: gap={gap:.2f} side={side:.2f} -> ENTER")
                    self.go("ENTER")
                else:
                    self.get_logger().warn(
                        f"PUSH timeout far from bay: gap={gap:.2f} -> DETOUR")
                    self.push_t0 = self.now()
                    self.detour("PUSH", forced=True)
            elif self.target == "cylinder" and abs(side) < 0.45 and progress > -1.4:
                self.drive(0.18, clamp(0.8 * head_err - 0.5 * side, 0.35))
            elif gap > 0.50 and self.ahead() < HARD_STOP and not bay_mouth:
                self.detour("PUSH", forced=True)
            elif not self.steer_avoid(*goal, 0.50):
                self.detour("PUSH", forced=True)

        elif self.state == "DETOUR":
            empty = self.detour_back in EMPTY_STATES
            if empty and self.inside_bay():
                self.go_start_t0 = self.now()
                self.go("REVERSE")
                return
            if self.now() - self.detour_t0 > 6.0:
                self.leave_detour(obj)
                return
            ahead = self.ahead()
            if self.phase == "back":
                wanted = self.forced or ahead < 0.65 or (empty and self.snag())
                enough = (math.dist(self.pose[:2], self.mark_back) >= 0.45
                          or (not self.forced and ahead >= 0.70 and not (empty and self.snag()))
                          or self.behind() < 0.40 or self.now() - self.phase_t0 > 3.0)
                if wanted and not enough:
                    self.drive(-0.30, 0.0)
                else:
                    self.drive(0.0, 0.0)
                    self.phase = "turn"
                    self.track.clear()
            elif self.phase == "turn":
                yaw = self.pose[2]
                if self.turn_extra is None:
                    if ahead >= 0.55:
                        self.turn_extra, self.spin_last = 0.0, yaw
                else:
                    self.turn_extra += abs(wrap(yaw - self.spin_last))
                    self.spin_last = yaw
                    if ahead < PINNED:
                        self.turn_extra = None
                if self.turn_extra is not None and self.turn_extra >= 0.25:
                    self.drive(0.0, 0.0)
                    self.phase, self.mark_back = "drive", self.pose[:2]
                    self.track.clear()
                else:
                    v_turn = 0.15 if (self.carrying() and self.target == "large_sphere") else 0.0
                    self.drive(v_turn, 0.60 * self.turn)
            else:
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
            blocked = self.center_ahead() < 0.40
            inside = progress >= final or (blocked and progress >= final - 0.10)
            centred = abs(side) < 0.28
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
                    f"center_ahead={self.center_ahead():.2f}")
                if progress >= final - 0.05 and abs(side) < 0.40:
                    self.go("RELEASE")
                elif self.retries >= 4:
                    self.get_logger().warn("ENTER max retries reached -> REVERSE")
                    self.go_start_t0 = self.now()
                    self.go("REVERSE")
                else:
                    self.push_t0 = self.now()
                    if blocked:
                        self.detour("PUSH", forced=True)
                    else:
                        self.go("PUSH")
            else:
                aim = min(final + 0.3, progress + 0.6)
                if self.target == "large_sphere":
                    if abs(side) > 0.50:
                        self.get_logger().warn(
                            f"ENTER drifted off-center (side={side:.2f}) -> PUSH")
                        self.drive(0.0, 0.0)
                        self.push_t0 = self.now()
                        self.go("PUSH")
                        return
                    tx, ty = mx + aim * nx, my + aim * ny
                    rx, ry, ryaw = self.pose
                    e = wrap(math.atan2(ty - ry, tx - rx) - ryaw)
                    if abs(e) > 0.25:
                        self.drive(0.0, clamp(1.0 * e, 0.35))
                    else:
                        self.steer_to(tx, ty, 0.30)
                else:
                    self.steer_to(mx + aim * nx, my + aim * ny, ENTER_SPEED)

        elif self.state == "RELEASE":
            self.drive(0.0, 0.0)
            if t > 1.2:
                self.go_start_t0 = self.now()
                self.go("REVERSE")

        elif self.state == "REVERSE":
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
                self.drive(0.0, 0.0)
                self.go("RETURN_START")
            elif self.behind() < 0.40:
                self.drive(0.0, 0.0)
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
                    self.target_world = None
                    self.go("SPIN_180")
                else:
                    self.go("DONE")
            elif self.ahead() < HARD_STOP:
                if self.inside_bay():
                    self.go_start_t0 = self.now()
                    self.go("REVERSE")
                else:
                    self.detour("RETURN_START", forced=True)
            elif not self.steer_avoid(*self.home, 0.50):
                if self.inside_bay():
                    self.go_start_t0 = self.now()
                    self.go("REVERSE")
                else:
                    self.detour("RETURN_START", forced=True)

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
