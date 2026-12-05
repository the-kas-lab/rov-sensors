#!/usr/bin/env python3
"""Turn the mock ROV from the keyboard: stands in for the robot's IMU during mock runs.

Publishes the heading the way mavros does on the robot, so sonar_sweep_node runs
unchanged, and tells the Omniscan mock where the ROV points, so its echoes change
as it turns.

    ros2 run rov_omniscan mock_heading_teleop      # in its own terminal (it reads the keyboard)

Keys:  ← / →  turn 2° left / right (hold to keep turning); a / d do the same
       space  start / stop turning on its own (auto_rate_deg_s)
       r      face north again
       q      quit

Publishes:
    /mavros/imu/data  sensor_msgs/Imu  orientation only (ENU, as mavros: yaw 0 = east,
                                       counter-clockwise), 30 Hz
Parameters:
    imu_topic        topic to publish on (the sweep node's heading_topic)
    mock_url         Omniscan mock HTTP API that gets PUT /heading
    auto_rate_deg_s  turn rate while auto-turning (positive = clockwise)
"""

import ctypes
import json
import math
import os
import select
import signal
import sys
import termios
import tty
import urllib.error
import urllib.request

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

RATE_HZ = 30.0
STEP_DEG = 2.0
# Left / right arrows (ESC [ D / ESC [ C, or ESC O D / ESC O C in application cursor mode), and a / d.
KEYS = {'\x1b[D': -STEP_DEG, '\x1bOD': -STEP_DEG, 'a': -STEP_DEG,
        '\x1b[C': STEP_DEG, '\x1bOC': STEP_DEG, 'd': STEP_DEG}


def enu_quaternion(heading_deg):
    """Compass heading (0 = north, clockwise) -> ENU orientation (yaw 0 = east, counter-clockwise)."""
    yaw = math.radians(90.0 - heading_deg)
    return 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)


class HeadingTeleop(Node):
    def __init__(self):
        super().__init__('mock_heading_teleop')
        self.declare_parameter('imu_topic', '/mavros/imu/data')
        self.declare_parameter('mock_url', 'http://127.0.0.1:8000')
        self.declare_parameter('auto_rate_deg_s', 20.0)
        self.pub = self.create_publisher(Imu, self.get_parameter('imu_topic').value, qos_profile_sensor_data)
        self.heading = 0.0
        self.auto = False
        self._sent = None
        self._mock_ok = True
        self.create_timer(1.0 / RATE_HZ, self._tick)

    def key(self, k):
        if k in KEYS:
            self.heading = (self.heading + KEYS[k]) % 360.0
        elif k == ' ':
            self.auto = not self.auto
        elif k in ('r', 'R'):
            self.heading = 0.0

    def _tick(self):
        if self.auto:
            self.heading = (self.heading + self.get_parameter('auto_rate_deg_s').value / RATE_HZ) % 360.0
        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        q = msg.orientation
        q.x, q.y, q.z, q.w = enu_quaternion(self.heading)
        msg.angular_velocity_covariance[0] = -1.0     # not provided
        msg.linear_acceleration_covariance[0] = -1.0  # not provided
        self.pub.publish(msg)
        if self.heading != self._sent:
            self._send_to_mock()
        sys.stdout.write(f'\rheading {self.heading:5.1f}°  {"auto-turning" if self.auto else "            "}  '
                         '(← → or a d turn, space auto, r north, q quit) ')
        sys.stdout.flush()

    def _send_to_mock(self):
        req = urllib.request.Request(self.get_parameter('mock_url').value + '/heading',
                                     data=json.dumps({'heading_deg': self.heading}).encode(), method='PUT',
                                     headers={'Content-Type': 'application/json'})
        try:
            urllib.request.urlopen(req, timeout=0.2).close()
            self._sent = self.heading
            self._mock_ok = True
        except (urllib.error.URLError, OSError) as e:
            if self._mock_ok:  # say it once, not 30 times a second
                self.get_logger().warn(f'Omniscan mock not reachable at {self.get_parameter("mock_url").value}: '
                                       f'{getattr(e, "reason", e)}; still publishing the heading')
            self._mock_ok = False


def read_key(timeout):
    """One key press (arrow keys arrive as 3-character escape sequences), or None.

    Reads the file descriptor directly: sys.stdin's buffer would swallow the rest of an
    escape sequence, so select() would no longer see it and arrows would never match.
    """
    fd = sys.stdin.fileno()
    if not select.select([fd], [], [], timeout)[0]:
        return None
    k = os.read(fd, 1).decode(errors='ignore')
    if k == '\x1b' and select.select([fd], [], [], 0.05)[0]:
        k += os.read(fd, 2).decode(errors='ignore')
    return k


def exit_with_parent():
    """Get SIGTERM when the process that started us dies (a crashed ros2 launch, a closed
    terminal), so this process shuts down cleanly instead of lingering in the background."""
    try:
        ctypes.CDLL('libc.so.6', use_errno=True).prctl(1, signal.SIGTERM)  # 1 = PR_SET_PDEATHSIG
    except (OSError, AttributeError):
        pass  # not Linux: nothing to do


def main(args=None):
    exit_with_parent()
    if not sys.stdin.isatty():
        raise SystemExit('mock_heading_teleop reads the keyboard: run it in its own terminal '
                         '(ros2 run rov_omniscan mock_heading_teleop), not from a launch file.')
    rclpy.init(args=args)
    node = HeadingTeleop()
    saved = termios.tcgetattr(sys.stdin)
    try:
        tty.setcbreak(sys.stdin.fileno())
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0)
            k = read_key(1.0 / RATE_HZ)
            if k in ('q', 'Q', '\x03'):
                break
            if k:
                node.key(k)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, saved)
        print()
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
