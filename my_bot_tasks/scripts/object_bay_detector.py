#!/usr/bin/env python3
"""SEARCH > APPROACH > SEAT > CLOSE > CLEAR_SPACE > FIND_BAY > PUSH <> DETOUR
> ENTER > RELEASE > REVERSE > DONE

The bay strip position is remembered in the odom frame, so losing sight of it
(behind the carried object or below the camera) does not stop the delivery.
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

OPEN = [0.35, -0.35]
CLOSED = [-0.95, 0.95]
# reach: object centre ahead of base_footprint when seated
TARGETS = {
    "small_sphere": {"gripped": True, "radius": 0.10, "reach": 0.28, "blind": 0.35},
    "cylinder": {"gripped": True, "radius": 0.10, "reach": 0.28, "blind": 0.35},
    "large_sphere": {"gripped": False, "radius": 0.30, "reach": 0.72, "blind": 0.55},
}
SEAT_AT = 0.65      # floor distance to the target that starts the final drive
STAGE = 0.70        # line-up point this far before the strip
BEYOND = 0.45       # object centre ends this far (+ radius) past the strip
CARRY = ("CLOSE", "CLEAR_SPACE", "FIND_BAY", "PUSH", "DETOUR", "ENTER")


def clamp(value, limit):
    return max(-limit, min(limit, value))


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class VisualPusher(Node):
    def __init__(self, target):
        super().__init__("visual_pusher", parameter_overrides=[
            Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        self.use_wall = self.declare_parameter("use_bay_wall", False).value
        self.target = target
        self.cfg = TARGETS[target]
        self.state = "SEARCH"
        self.since = None
        self.pose = None                  # (x, y, yaw) from odom
        self.history = deque(maxlen=200)  # (stamp, pose)
        self.points = []                  # LiDAR (x, y, range, degrees)
        self.scanned = False
        self.objects = {}
        self.bay_mid = None               # odom frame
        self.bay_normal = None            # odom frame, points into the bay
        self.full_view = False
        self.err = 0.0
        self.dist = math.inf
        self.seat_length = 0.0
        self.mark = (0.0, 0.0)
        self.turn = 1.0
        self.leg = None
        self.v = 0.0
        self.w = 0.0

        self.create_subscription(String, "/perception/detections", self.on_det, 10)
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/diff_drive_controller/odom", self.on_odom,
                                 qos_profile_sensor_data)
        self.cmd_pub = self.create_publisher(TwistStamped, "/diff_drive_controller/cmd_vel", 10)
        self.flap_pub = self.create_publisher(Float64MultiArray, "/flap_controller/commands", 10)
        self.create_timer(0.1, self.loop)
        self.get_logger().info(f"Target {target}, use_bay_wall={self.use_wall}")

    # ---------- inputs ----------
    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = (p.x, p.y, yaw)
        self.history.append((msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, self.pose))

    def on_scan(self, msg):
        self.points = []
        for i, r in enumerate(msg.ranges):
            if max(msg.range_min, 0.18) < r < msg.range_max:
                a = wrap(msg.angle_min + i * msg.angle_increment)
                self.points.append((r * math.cos(a), r * math.sin(a), r, math.degrees(a)))
        self.scanned = True

    def on_det(self, msg):
        data = json.loads(msg.data)
        self.objects = data.get("objects", {})
        bay = data.get("bay")
        if not bay or not self.history:
            return
        full = bay["span"] >= 0.7
        if self.full_view and not full:
            return  # a partial sliver must not overwrite a whole-strip fix
        # Use the pose at the moment the picture was taken
        x, y, yaw = min(self.history, key=lambda s: abs(s[0] - data["stamp"]))[1]
        c, s = math.cos(yaw), math.sin(yaw)
        fx, fy = bay["mid"]
        self.bay_mid = (x + c * fx - s * fy, y + s * fx + c * fy)
        if full:
            nx, ny = bay["normal"]
            self.bay_normal = (c * nx - s * ny, s * nx + c * ny)
            self.full_view = True

    # ---------- helpers ----------
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def go(self, state):
        self.get_logger().info(f"{self.state} -> {state} (dist={self.dist:.2f})")
        self.state = state
        self.since = self.now()
        self.mark = self.pose[:2]

    def travelled(self):
        return math.dist(self.pose[:2], self.mark)

    def drive(self, v, w):
        """Publish with a slew limit so speed changes are smooth."""
        self.v += clamp(v - self.v, 0.05)
        self.w += clamp(w - self.w, 0.12)
        if v == 0.0:
            self.v = 0.0
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_footprint"
        msg.twist.linear.x = float(self.v)
        msg.twist.angular.z = float(self.w)
        self.cmd_pub.publish(msg)

    def ahead(self):
        """Nearest LiDAR return in a corridor the width of the robot."""
        carrying = self.state in CARRY or self.state == "SEAT"
        return min((x for x, y, r, deg in self.points
                    if x > 0 and abs(y) < 0.30 and
                    not (carrying and r < self.cfg["blind"] and abs(deg) <= 35)),
                   default=math.inf)

    def open_side(self):
        left = min((r for _, _, r, d in self.points if 25 < d <= 90), default=math.inf)
        right = min((r for _, _, r, d in self.points if -90 <= d < -25), default=math.inf)
        return 1.0 if left >= right else -1.0

    def bay_frame(self):
        """Strip centre, direction into bay, and our progress past the strip."""
        mx, my = self.bay_mid
        if self.bay_normal:
            nx, ny = self.bay_normal
        else:
            d = math.dist(self.pose[:2], self.bay_mid) or 1.0
            nx, ny = (mx - self.pose[0]) / d, (my - self.pose[1]) / d
        progress = (self.pose[0] - mx) * nx + (self.pose[1] - my) * ny
        return mx, my, nx, ny, progress

    def steer_to(self, x, y, speed):
        err = wrap(math.atan2(y - self.pose[1], x - self.pose[0]) - self.pose[2])
        turn = clamp(1.5 * err, 0.6)
        if abs(err) > 0.5:
            self.drive(0.0, math.copysign(max(abs(turn), 0.35), err))
        else:
            self.drive(speed, turn)

    # ---------- state machine ----------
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
        final = BEYOND + cfg["radius"] - cfg["reach"]  # robot position past the strip

        closed = cfg["gripped"] and self.state in CARRY
        self.flap_pub.publish(Float64MultiArray(data=CLOSED if closed else OPEN))

        if self.state == "SEARCH":
            if obj:
                self.err, self.dist = obj["cx_norm"], obj.get("dist", math.inf)
                self.go("APPROACH")
            elif t % 18 < 13:
                self.drive(0.0, 0.50)
            elif self.ahead() > 0.75:
                self.drive(0.30, 0.0)
            else:
                self.drive(0.0, 0.50 * self.open_side())

        elif self.state == "APPROACH":
            if not obj:
                self.drive(0.0, 0.0)
                self.go("SEARCH")
                return
            self.err += 0.4 * (obj["cx_norm"] - self.err)  # low-pass filter
            self.dist = obj.get("dist", self.dist)
            err = 0.0 if abs(self.err) < 0.04 else self.err
            turn = clamp(-0.8 * err, 0.45)
            if self.dist <= SEAT_AT:
                if abs(self.err) < 0.12:
                    self.seat_length = max(
                        0.20, self.dist + cfg["radius"] - cfg["reach"] + 0.10)
                    self.go("SEAT")
                else:
                    self.drive(-0.10, turn)  # back off and re-aim
            elif self.dist > 1.2 and self.ahead() < 0.70:
                self.drive(0.05, 0.45 * self.open_side())
            else:
                speed = min(0.35, 0.12 + 0.25 * (self.dist - SEAT_AT))
                self.drive(speed * max(0.2, 1 - 2 * abs(err)), turn)

        elif self.state == "SEAT":
            if self.travelled() < self.seat_length and t < 5.0:
                self.drive(0.28 if self.seat_length - self.travelled() > 0.15 else 0.12, 0.0)
            else:
                self.drive(0.0, 0.0)
                self.go("CLOSE")

        elif self.state == "CLOSE":
            self.drive(0.0, 0.0)
            if t > 1.5:
                self.bay_mid, self.bay_normal, self.full_view = None, None, False
                self.turn = self.open_side()
                self.go("CLEAR_SPACE")

        elif self.state == "CLEAR_SPACE":
            if self.ahead() < 0.60 and t < 8.0:
                self.drive(0.0, 0.40 * self.turn)
            else:
                self.go("FIND_BAY")

        elif self.state == "FIND_BAY":
            wall = self.objects.get("bay_wall") if self.use_wall else None
            if self.bay_mid:
                self.go("PUSH")
            elif t % 20 < 14:
                if wall and abs(wall["cx_norm"]) >= 0.20:
                    speed = max(0.25, min(0.45, abs(wall["cx_norm"]) * 0.6))
                    self.drive(0.0, -math.copysign(speed, wall["cx_norm"]))
                elif wall and self.ahead() > 0.90:
                    self.drive(0.20, 0.0)  # hint only: never enters or releases
                else:
                    self.drive(0.0, 0.45)
            elif self.ahead() > 0.75:
                self.drive(0.28, 0.0)
            else:
                self.drive(0.0, 0.45 * self.open_side())

        elif self.state == "PUSH":
            mx, my, nx, ny, progress = self.bay_frame()
            side = -(self.pose[0] - mx) * ny + (self.pose[1] - my) * nx
            # Line up before the strip, then go straight through
            if abs(side) < 0.25 and -STAGE - 0.2 < progress < final:
                self.go("ENTER")
                return
            goal = (mx - STAGE * nx, my - STAGE * ny)
            gap = math.dist(self.pose[:2], goal)
            if gap < 0.15:
                self.go("ENTER")
            elif self.ahead() < min(0.70, gap + 0.20):
                self.turn = self.open_side()
                self.leg = None
                self.go("DETOUR")
            else:
                self.steer_to(*goal, 0.32)

        elif self.state == "DETOUR":
            # Commit to one turn direction until clear, then drive past
            if self.ahead() < 0.70:
                self.leg = None
                self.drive(0.0, 0.45 * self.turn)
                return
            if self.leg is None:
                self.leg = self.pose[:2]
            if math.dist(self.pose[:2], self.leg) < 0.60:
                self.drive(0.28, 0.0)
            else:
                self.go("PUSH")

        elif self.state == "ENTER":
            mx, my, nx, ny, progress = self.bay_frame()
            if progress >= final:
                self.drive(0.0, 0.0)
                self.go("RELEASE")
            elif self.ahead() < 0.40:
                # Never release short of the strip
                self.drive(0.0, 0.0)
                if progress >= final - 0.20:
                    self.go("RELEASE")
                else:
                    self.turn, self.leg = self.open_side(), None
                    self.go("DETOUR")
            else:
                aim = max(final, progress + 0.5)
                self.steer_to(mx + aim * nx, my + aim * ny, 0.25)

        elif self.state == "RELEASE":
            self.drive(0.0, 0.0)
            if t > 1.5:
                self.go("REVERSE")

        elif self.state == "REVERSE":
            if self.travelled() < 0.60:
                self.drive(-0.22, 0.0)
            else:
                self.drive(0.0, 0.0)
                self.go("DONE")

        else:
            self.drive(0.0, 0.0)


def main():
    rclpy.init()
    args = rclpy.utilities.remove_ros_args(sys.argv)
    node = VisualPusher(args[1] if len(args) > 1 else "small_sphere")
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()