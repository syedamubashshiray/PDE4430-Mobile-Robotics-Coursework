#!/usr/bin/env python3
"""
autonomous_delivery.py

Hybrid Nav2 + visual-servoing mission controller for PDE4430 assessment_bay.
Uses ROS simulation clock (use_sim_time) so navigation timeouts and push durations
scale accurately with Gazebo physics speed.
"""

import json
import math
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from geometry_msgs.msg import PoseStamped, TwistStamped
from std_msgs.msg import String
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
import tf_transformations


def make_pose(navigator: BasicNavigator, x: float, y: float, yaw: float) -> PoseStamped:
    pose = PoseStamped()
    pose.header.frame_id = "map"
    pose.header.stamp = navigator.get_clock().now().to_msg()
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    pose.pose.position.z = 0.0
    q = tf_transformations.quaternion_from_euler(0.0, 0.0, float(yaw))
    pose.pose.orientation.x = q[0]
    pose.pose.orientation.y = q[1]
    pose.pose.orientation.z = q[2]
    pose.pose.orientation.w = q[3]
    return pose


class DeliveryHelper(Node):
    def __init__(self):
        super().__init__("autonomous_delivery_helper")
        self.set_parameters([rclpy.parameter.Parameter("use_sim_time", rclpy.Parameter.Type.BOOL, True)])
        self.latest_detections = {"front_lidar_m": None, "objects": {}}
        self.det_sub = self.create_subscription(
            String, "/perception/detections", self.det_callback, 10
        )
        self.cmd_pub = self.create_publisher(
            TwistStamped, "/diff_drive_controller/cmd_vel", 10
        )

    def sim_now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def det_callback(self, msg: String):
        try:
            self.latest_detections = json.loads(msg.data)
        except json.JSONDecodeError:
            pass

    def send_vel(self, linear_x: float, angular_z: float):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_footprint"
        msg.twist.linear.x = float(linear_x)
        msg.twist.angular.z = float(angular_z)
        self.cmd_pub.publish(msg)

    def stop(self):
        end_t = self.sim_now() + 0.4
        while rclpy.ok() and self.sim_now() < end_t:
            self.send_vel(0.0, 0.0)
            rclpy.spin_once(self, timeout_sec=0.05)

    def visual_align_and_push(self, target_label: str, push_sim_seconds: float, push_speed: float = 0.30):
        self.get_logger().info(f"[{target_label}] Visual alignment phase...")
        align_deadline = self.sim_now() + 12.0
        while rclpy.ok() and self.sim_now() < align_deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            obj = self.latest_detections.get("objects", {}).get(target_label)
            if obj and obj.get("detected"):
                err = obj["cx_norm"]
                if abs(err) < 0.08:
                    self.get_logger().info(f"[{target_label}] Centered (err={err:+.3f})")
                    break
                ang = max(-0.6, min(0.6, -1.2 * err))
                self.send_vel(0.0, ang)
            else:
                self.send_vel(0.0, 0.30)

        self.stop()
        self.get_logger().info(
            f"[{target_label}] Pushing for {push_sim_seconds:.1f} sim-s at {push_speed:.2f} m/s "
            f"(~{push_sim_seconds * push_speed:.2f} m)..."
        )
        push_deadline = self.sim_now() + push_sim_seconds
        while rclpy.ok() and self.sim_now() < push_deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            obj = self.latest_detections.get("objects", {}).get(target_label)
            ang = 0.0
            if obj and obj.get("detected"):
                ang = max(-0.35, min(0.35, -0.8 * obj["cx_norm"]))
            self.send_vel(push_speed, ang)

        self.stop()

    def reverse_straight(self, sim_seconds: float = 2.5, speed: float = -0.25):
        self.get_logger().info(f"Reversing clear ({sim_seconds:.1f} sim-s)...")
        end_t = self.sim_now() + sim_seconds
        while rclpy.ok() and self.sim_now() < end_t:
            rclpy.spin_once(self, timeout_sec=0.05)
            self.send_vel(speed, 0.0)
        self.stop()


def go_to(navigator: BasicNavigator, helper: DeliveryHelper, x: float, y: float, yaw: float, label: str, sim_timeout_s: float = 60.0) -> bool:
    navigator.get_logger().info(f"Nav2 -> {label}: ({x:.2f}, {y:.2f}, yaw={yaw:.2f})")
    navigator.goToPose(make_pose(navigator, x, y, yaw))
    start_t = helper.sim_now()
    while not navigator.isTaskComplete():
        rclpy.spin_once(helper, timeout_sec=0.1)
        if helper.sim_now() - start_t > sim_timeout_s:
            navigator.get_logger().warn(f"Sim timeout reaching {label}; canceling goal")
            navigator.cancelTask()
            return False
    res = navigator.getResult()
    if res == TaskResult.SUCCEEDED:
        navigator.get_logger().info(f"Reached {label}")
        return True
    navigator.get_logger().warn(f"Navigation to {label} ended with status: {res}")
    return False


def main():
    rclpy.init()
    navigator = BasicNavigator()
    helper = DeliveryHelper()

    navigator.waitUntilNav2Active()
    navigator.get_logger().info("Starting autonomous object delivery sequence (sim_time enabled)...")

    # --- MISSION 1: LARGE BLUE SPHERE (starts at 2.2, 0.0) ---
    # Leg 1: Stage in open space east-southeast at (3.10, -0.35) facing west-northwest (2.85 rad)
    #        and push large_sphere ~2.3 m across the arena to the center aisle (x ~ 0.0, y ~ 0.3)
    if go_to(navigator, helper, 3.10, -0.35, 2.85, "Stage behind large_sphere"):
        helper.visual_align_and_push("large_sphere", push_sim_seconds=8.5, push_speed=0.30)
        helper.reverse_straight(sim_seconds=2.5)

    # Leg 2: Stage in open center aisle at (0.0, -0.65) facing straight north (pi/2 = 1.5708 rad)
    #        and push large_sphere ~2.6 m straight through the yellow strip into the bay (0.0, 2.15)
    if go_to(navigator, helper, 0.0, -0.65, math.pi / 2.0, "Stage south of bay opening"):
        helper.visual_align_and_push("large_sphere", push_sim_seconds=9.5, push_speed=0.30)
        helper.reverse_straight(sim_seconds=3.5)

    # --- MISSION 2: SMALL RED SPHERE (starts at -2.2, -1.5) ---
    # Leg 1: Stage south of small_sphere at (-2.15, -2.35) facing north (pi/2) and push to (-2.15, 0.1)
    if go_to(navigator, helper, -2.15, -2.35, math.pi / 2.0, "Stage south of small_sphere"):
        helper.visual_align_and_push("small_sphere", push_sim_seconds=6.5, push_speed=0.30)
        helper.reverse_straight(sim_seconds=2.0)

    # Leg 2: Stage west of small_sphere at (-3.00, 0.10) facing east (0.0) and push to center aisle (0.0, 0.1)
    if go_to(navigator, helper, -3.00, 0.10, 0.0, "Stage west of small_sphere"):
        helper.visual_align_and_push("small_sphere", push_sim_seconds=8.5, push_speed=0.30)
        helper.reverse_straight(sim_seconds=2.0)

    # Leg 3: Stage south of bay opening at (0.0, -0.65) facing north (pi/2) and push into bay
    if go_to(navigator, helper, 0.0, -0.65, math.pi / 2.0, "Stage south of bay for small_sphere"):
        helper.visual_align_and_push("small_sphere", push_sim_seconds=9.5, push_speed=0.30)
        helper.reverse_straight(sim_seconds=3.5)

    # Return to start_pad
    go_to(navigator, helper, 0.0, -2.6, math.pi / 2.0, "Return to start_pad")
    navigator.get_logger().info("Autonomous delivery sequence finished!")

    helper.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
