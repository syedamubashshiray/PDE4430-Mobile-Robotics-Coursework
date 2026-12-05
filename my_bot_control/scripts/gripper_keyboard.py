#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
import sys
import termios
import tty


class GripperKeyboard(Node):

    def __init__(self):
        super().__init__('gripper_keyboard')

        self.publisher = self.create_publisher(
            Float64MultiArray,
            '/gripper_controller/commands',
            10
        )

        self.get_logger().info("Gripper keyboard controller started.")

    def send_command(self, position):
        msg = Float64MultiArray()
        msg.data = [position, position]
        self.publisher.publish(msg)

        if position == 0.06:
            self.get_logger().info("Gripper OPEN")
        else:
            self.get_logger().info("Gripper CLOSED")


def main():
    rclpy.init()
    node = GripperKeyboard()

    old_settings = termios.tcgetattr(sys.stdin)

    print("\n========== GRIPPER KEYBOARD CONTROL ==========")
    print("O - Open gripper")
    print("C - Close gripper")
    print("Q - Quit")
    print("==============================================")

    try:
        tty.setcbreak(sys.stdin.fileno())

        while rclpy.ok():
            key = sys.stdin.read(1).lower()

            if key == 'o':
                node.send_command(0.06)

            elif key == 'c':
                node.send_command(0.0)

            elif key == 'q':
                print("\nExiting gripper controller.")
                break

    except KeyboardInterrupt:
        pass

    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
