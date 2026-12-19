#!/usr/bin/env python3
"""Fly the child with the keyboard: w take off to 1 m, s land, Enter KILL.

    ros2 run opossum_teleop child_keyboard      # in its own terminal: it reads the keys there

Keys (no Enter needed after w or s; the terminal must have focus)
    w       take off: arm, launch and hold 1 m (keyboard_takeoff_height) above where it sat, over
            the takeoff spot. Off the parent (which may be ~1 m up) that is 1 m above the platform.
            The firmware's own climb goes to 1.5 m for 5 s first, then it comes to 1 m.
    s       land where it is (COMMAND_ELAND, PX4 land mode)
    Enter   KILL: motors off at once. The child falls.
    Ctrl-C  E-LAND if this node is flying the child, then quit.

Heights are local Up as on /<drone>/position: the downward distance sensor, so over the
parent's platform it is the height above the platform. The flight logic and failsafes are
child_teleop's (the Xbox node), without the sticks: the child holds where it is. Its
parameters work here too (--ros-args -p name:=value). Its log names the Xbox buttons:
X is w, B is s, A is Enter.
"""

import os
import queue
import signal
import sys
import termios
import threading
import tty

import rclpy

from opossum_teleop.child_teleop import ChildTeleop


class ChildKeyboard(ChildTeleop):

    def __init__(self, keys):
        super().__init__()
        self.keys = keys
        self.joy_lost_land = 0.0   # no controller to lose
        self.takeoff_height = self.declare_parameter('keyboard_takeoff_height', 1.0).value

        if not self.min_height <= self.takeoff_height <= self.max_height:
            raise ValueError('keyboard_takeoff_height must be between min_height and max_height')

        self.create_timer(0.02, self.read_keys)
        self.get_logger().info(f'Keyboard: w take off to {self.takeoff_height:.1f} m above the parent, s land, '
                               'Enter KILL, Ctrl-C land and quit')

    def takeoff(self):
        super().takeoff()

        if self.phase == 'ARMING':
            # Hold takeoff_height above where it sat: on the parent (which may be ~1 m up) the
            # distance sensor reads ~0, so this is above the platform, not the ground.
            north, east, _ = self.setpoint
            self.setpoint = (north, east, self.docked_up + self.takeoff_height)
            self.get_logger().info(f'Taking off to {self.setpoint[2]:.2f} m Up '
                                   f'({self.takeoff_height:.1f} m above the reading at rest, {self.docked_up:.2f})')

    def read_keys(self):
        while True:
            try:
                key = self.keys.get_nowait()
            except queue.Empty:
                return

            if key in ('\r', '\n'):
                self.kill('KILL (Enter)')
            elif key in ('w', 'W'):
                self.takeoff()
            elif key in ('s', 'S'):
                self.land('s pressed')


def read_terminal(fd, keys):
    """Queue key presses from the terminal. Arrow keys and other escape sequences are dropped."""
    while True:
        data = os.read(fd, 32)

        if not data:
            return

        if data.startswith(b'\x1b'):
            continue

        for ch in data.decode(errors='ignore'):
            keys.put(ch)


def main():
    fd = sys.stdin.fileno()

    if not os.isatty(fd):
        sys.exit('child_keyboard reads the keys from its terminal: start it with ros2 run, not a launch file')

    saved = termios.tcgetattr(fd)
    tty.setcbreak(fd)   # keys arrive without Enter and are not echoed; Ctrl-C still works

    try:
        # As child_teleop: keep ROS up on Ctrl-C so on_interrupt can still send E-LAND.
        try:
            from rclpy.signals import SignalHandlerOptions
            rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        except (ImportError, TypeError):
            rclpy.init()
        signal.signal(signal.SIGINT, signal.default_int_handler)
        signal.signal(signal.SIGTERM, signal.default_int_handler)

        keys = queue.Queue()
        threading.Thread(target=read_terminal, args=(fd, keys), daemon=True).start()
        node = ChildKeyboard(keys)

        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            node.on_interrupt()
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, saved)


if __name__ == '__main__':
    main()
