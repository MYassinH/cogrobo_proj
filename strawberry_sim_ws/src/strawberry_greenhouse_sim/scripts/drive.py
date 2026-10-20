#!/usr/bin/env python3
"""Slow keyboard driving for the TIAGo greenhouse simulation."""

import os
import select
import sys
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import Twist


LINEAR_SPEED = 0.08  # m/s
TURN_SPEED = 0.30  # rad/s
PULSE_SECONDS = 0.30


def read_key():
    if not select.select([sys.stdin], [], [], 0.05)[0]:
        return None
    key = os.read(sys.stdin.fileno(), 1).decode("ascii", errors="ignore")
    if key != "\x1b":
        return key
    # Terminal arrow keys arrive as ESC [ A/B/C/D.
    if not select.select([sys.stdin], [], [], 0.05)[0]:
        return None
    prefix = os.read(sys.stdin.fileno(), 1).decode("ascii", errors="ignore")
    if prefix not in ("[", "O"):
        return None
    if not select.select([sys.stdin], [], [], 0.05)[0]:
        return None
    direction = os.read(sys.stdin.fileno(), 1).decode("ascii", errors="ignore")
    return {"A": "up", "B": "down", "C": "right", "D": "left"}.get(direction)


def command_for(key):
    command = Twist()
    if key in ("up", "w"):
        command.linear.x = LINEAR_SPEED
    elif key in ("down", "s"):
        command.linear.x = -LINEAR_SPEED
    elif key in ("left", "a"):
        command.angular.z = TURN_SPEED
    elif key in ("right", "d"):
        command.angular.z = -TURN_SPEED
    else:
        return None
    return command


def main():
    if not sys.stdin.isatty():
        print("Run ./sim.sh drive in an interactive terminal.", file=sys.stderr)
        return 2
    rclpy.init()
    node = rclpy.create_node("strawberry_keyboard_drive")
    publisher = node.create_publisher(Twist, "/key_vel", 10)
    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)
    command = Twist()
    deadline = 0.0
    print("Arrow keys or W/A/S/D: drive slowly. Space: stop. Q: quit.", flush=True)
    try:
        tty.setcbreak(fd)
        while rclpy.ok():
            key = read_key()
            if key in ("q", "Q"):
                break
            if key == " ":
                command = Twist()
                deadline = 0.0
            else:
                next_command = command_for(key)
                if next_command is not None:
                    command = next_command
                    deadline = time.monotonic() + PULSE_SECONDS
            if time.monotonic() > deadline:
                command = Twist()
            publisher.publish(command)
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
        for _ in range(3):
            publisher.publish(Twist())
            time.sleep(0.05)
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
