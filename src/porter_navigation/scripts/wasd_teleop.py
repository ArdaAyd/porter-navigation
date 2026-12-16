#!/usr/bin/env python3
"""Drive Porter with W, A, S, D: hold a key to move, release it to stop."""

import os
import select
import sys
import termios
import time
import tty

from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node

KEYS = {
    'w': (1.0, 0.0),
    's': (-0.5, 0.0),
    'a': (0.0, 1.0),
    'd': (0.0, -1.0),
    'q': (1.0, 1.0),
    'e': (1.0, -1.0),
}
FIRST_RELEASE = 0.6
REPEAT_RELEASE = 0.15
LINEAR_ACCEL = 0.6
ANGULAR_ACCEL = 1.5
PERIOD = 0.05
STOP_TAIL = 0.5

HELP = """W A S D teleop for Porter
  hold W / S : forward / slowly backward
  hold A / D : turn left / right in place
  hold Q / E : forward while turning left / right
  release    : stop
  Ctrl+C     : quit
"""


def step_towards(value, target, limit):
    """Move value towards target by at most limit."""
    return value + max(-limit, min(limit, target - value))


class WasdTeleop(Node):
    """Turn held keys into smoothed velocity commands on /cmd_vel."""

    def __init__(self):
        super().__init__('wasd_teleop')
        self.linear = self.declare_parameter('linear_speed', 0.3).value
        self.angular = self.declare_parameter('angular_speed', 0.5).value
        self.publisher = self.create_publisher(Twist, 'cmd_vel', 10)

    def publish(self, v, w):
        """Send one velocity command."""
        message = Twist()
        message.linear.x = v
        message.angular.z = w
        self.publisher.publish(message)

    def run(self):
        """Read keys until Ctrl+C."""
        key, pressed_at, repeating = None, 0.0, False
        v = w = 0.0
        stopped_since = time.monotonic()
        while rclpy.ok():
            ready, _, _ = select.select([sys.stdin], [], [], PERIOD)
            now = time.monotonic()
            if ready:
                chars = os.read(sys.stdin.fileno(), 64).decode(errors='ignore').lower()
                if not chars or '\x03' in chars:
                    break
                char = chars[-1]
                if char in KEYS:
                    repeating = char == key
                    key, pressed_at = char, now
                else:
                    key = None
            release = REPEAT_RELEASE if repeating else FIRST_RELEASE
            if key is not None and now - pressed_at > release:
                key = None
            target_v, target_w = KEYS[key] if key else (0.0, 0.0)
            v = step_towards(v, target_v * self.linear, LINEAR_ACCEL * PERIOD)
            w = step_towards(w, target_w * self.angular, ANGULAR_ACCEL * PERIOD)
            if v or w:
                stopped_since = now
            if now - stopped_since < STOP_TAIL:
                self.publish(v, w)
            print(f'\r  v = {v:+.2f} m/s   w = {w:+.2f} rad/s ', end='', flush=True)
        self.publish(0.0, 0.0)


def main():
    """Run the teleop with the terminal in raw key mode."""
    rclpy.init()
    node = WasdTeleop()
    print(HELP)
    saved = termios.tcgetattr(sys.stdin)
    try:
        tty.setraw(sys.stdin.fileno())
        node.run()
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, saved)
        print()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
