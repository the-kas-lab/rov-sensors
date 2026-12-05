#!/usr/bin/env python3
"""Paints Omniscan pings into a top-down sweep map using the ROV's heading.

One ping only says how strong the echo is at each distance, in whatever direction the
sonar faces. This node places every ping at the ROV's compass heading (from its IMU),
so turning the ROV builds a map of the surroundings, like Ping Viewer's Ping360 view.
The map is north-up and world-fixed: objects stay put while the ROV turns, and a
line shows where it points now. Each ping fills the angle turned since the previous
one, so a turn leaves no gaps; newer pings overwrite older ones.

Subscribes:
    omniscan450/profile  rov_interfaces/OmniscanProfile
    heading_topic        sensor_msgs/Imu (mavros on the robot, mock_heading_teleop in mock runs)
Publishes:
    omniscan450/sweep    sensor_msgs/Image (rgb8), reliable QoS: subscribe with reliable QoS too

Parameters:
    heading_topic     IMU topic giving the ROV's orientation (ENU, as mavros publishes it)
    mount_yaw_deg     sonar direction relative to the ROV's bow (0 = straight ahead, clockwise)
    mount_tilt_deg    how far the sonar points down; > 0 converts slant range to horizontal
                      distance (r * cos(tilt)), 0 shows slant range as Ping Viewer does
    image_size        width and height of the map in pixels; it spans the whole range
    angle_bins        angular resolution of the map (720 = 0.5°)
    max_fill_deg      largest turn between two pings that is filled in (bigger jumps
                      paint only the beam width)
    beam_width_deg    angle each ping covers at least
    publish_rate      images per second (about 1 MB per image at 600 px)
    colormap          any matplotlib colormap name
    min_db, max_db    colour scale; NaN = use the scale the sonar reports
"""

import array
import ctypes
import math
import signal

import matplotlib
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image, Imu

from rov_interfaces.msg import OmniscanProfile

# array.array, not bytes: rclpy checks a bytes value element by element in Python
# (~160 ms for a 1 MB image), but takes an array.array('B') as is.

BACKGROUND_RGB = (24, 24, 28)    # not painted yet / outside the range
RING_RGB = (70, 78, 86)          # range rings
HEADING_RGB = (230, 240, 255)    # where the sonar points now
# Reliable, newest only, as for the other large images (waterfall, multibeam fan).
SWEEP_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)


def compass_heading_deg(q):
    """ENU orientation quaternion (yaw 0 = east, counter-clockwise) -> compass heading (0 = north, clockwise)."""
    yaw_enu = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
    return (90.0 - math.degrees(yaw_enu)) % 360.0


def ring_step_m(max_range_m):
    """A 1-2-5 spacing that gives about 4-6 range rings."""
    for step in (0.5, 1, 2, 5, 10, 20, 50, 100):
        if max_range_m / step <= 6:
            return step
    return 200


class SonarSweepNode(Node):
    def __init__(self):
        super().__init__('sonar_sweep')
        self.declare_parameter('heading_topic', '/mavros/imu/data')
        self.declare_parameter('mount_yaw_deg', 0.0)
        self.declare_parameter('mount_tilt_deg', 0.0)
        self.declare_parameter('image_size', 600)
        self.declare_parameter('angle_bins', 720)
        self.declare_parameter('max_fill_deg', 15.0)
        self.declare_parameter('beam_width_deg', 2.0)
        self.declare_parameter('publish_rate', 10.0)
        self.declare_parameter('colormap', 'inferno')
        self.declare_parameter('min_db', math.nan)
        self.declare_parameter('max_db', math.nan)

        cmap = matplotlib.colormaps[self.get_parameter('colormap').value]
        self._lut = (cmap(np.linspace(0.0, 1.0, 256))[:, :3] * 255).astype(np.uint8)

        self._heading = None       # current compass heading of the sonar, degrees
        self._last_painted = None  # heading of the previous ping
        self._polar = None         # (angle_bins, num_results) dB, NaN = not painted
        self._window = None        # (start_m, length_m, num_results) the polar map was built for
        self._latest = None
        self._dirty = False
        self._geometry = None      # key of the cached pixel -> polar mapping
        self._index = self._inside = self._bearing = self._rings = None

        heading_topic = self.get_parameter('heading_topic').value
        self.create_subscription(Imu, heading_topic, self._on_imu, qos_profile_sensor_data)
        self.create_subscription(OmniscanProfile, 'omniscan450/profile', self._on_profile,
                                 qos_profile_sensor_data)
        self.image_pub = self.create_publisher(Image, 'omniscan450/sweep', SWEEP_QOS)
        self.create_timer(1.0 / self.get_parameter('publish_rate').value, self._publish)
        self.get_logger().info(f'Taking the ROV heading from {heading_topic}')

    def _on_imu(self, msg):
        self._heading = (compass_heading_deg(msg.orientation)
                         + self.get_parameter('mount_yaw_deg').value) % 360.0

    def _on_profile(self, msg):
        if self._heading is None:
            self.get_logger().warn(f'No heading yet on {self.get_parameter("heading_topic").value}; '
                                   'not painting the sweep (mock runs: start mock_heading_teleop)',
                                   throttle_duration_sec=10.0)
            return
        power = np.frombuffer(msg.power_db, dtype=np.float32)
        bins = self.get_parameter('angle_bins').value
        window = (msg.start_m, msg.length_m, power.size)
        if self._polar is None or window != self._window or self._polar.shape[0] != bins:
            # First ping, or the range/sample settings changed: old rays no longer line up.
            self._polar = np.full((bins, power.size), np.nan, dtype=np.float32)
            self._window = window
            self._last_painted = None

        heading = self._heading
        half_beam = self.get_parameter('beam_width_deg').value / 2
        turned = 0.0 if self._last_painted is None else \
            (heading - self._last_painted + 180.0) % 360.0 - 180.0  # signed, shortest way
        if abs(turned) > self.get_parameter('max_fill_deg').value:
            turned = 0.0  # a jump, not a turn: paint just this ping's beam
        lo, hi = sorted((heading - turned, heading))
        lo, hi = lo - half_beam, hi + half_beam
        first = math.floor(lo / 360.0 * bins)
        last = math.ceil(hi / 360.0 * bins)
        self._polar[np.arange(first, last + 1) % bins] = power
        self._last_painted = heading
        self._latest = msg
        self._dirty = True

    def _update_geometry(self, msg):
        """Work out, once per range/size/tilt, which polar cell each map pixel shows."""
        size = self.get_parameter('image_size').value
        tilt = math.radians(self.get_parameter('mount_tilt_deg').value)
        bins = self._polar.shape[0]
        n = self._polar.shape[1]
        key = (size, bins, n, msg.start_m, msg.length_m, tilt)
        if key == self._geometry:
            return
        max_ground_m = (msg.start_m + msg.length_m) * math.cos(tilt)
        m_per_px = 2 * max_ground_m / size
        c = (np.arange(size) + 0.5 - size / 2) * m_per_px
        east, north = np.meshgrid(c, -c)                   # image up = north
        ground = np.hypot(east, north)
        slant = ground / math.cos(tilt)
        self._bearing = np.degrees(np.arctan2(east, north)) % 360.0
        row = np.floor((slant - msg.start_m) / msg.length_m * n).astype(np.int64)
        col = np.floor(self._bearing / 360.0 * bins).astype(np.int64) % bins
        self._inside = (row >= 0) & (row < n)
        self._index = np.where(self._inside, col * n + row, 0)
        step = ring_step_m(max_ground_m)
        self._rings = (np.abs(ground - np.round(ground / step) * step) < 0.6 * m_per_px) \
            & (ground > 0.5 * step) & (ground <= max_ground_m)
        self._geometry = key

    def _publish(self):
        if not self._dirty or not rclpy.ok():
            return
        self._dirty = False
        msg = self._latest
        self._update_geometry(msg)

        lo = self.get_parameter('min_db').value
        hi = self.get_parameter('max_db').value
        lo = msg.min_pwr_db if math.isnan(lo) else lo
        hi = msg.max_pwr_db if math.isnan(hi) else hi
        values = self._polar.reshape(-1)[self._index]
        painted = self._inside & ~np.isnan(values)
        level = np.clip((np.nan_to_num(values, nan=lo) - lo) / max(hi - lo, 1e-6) * 255.0, 0, 255)
        rgb = self._lut[level.astype(np.uint8)]
        rgb[~painted] = BACKGROUND_RGB
        rgb[self._rings & ~painted] = RING_RGB
        off = np.abs((self._bearing - self._heading + 180.0) % 360.0 - 180.0)
        rgb[(off < 0.6) & self._inside] = HEADING_RGB

        img = Image()
        img.header = msg.header
        img.height, img.width = level.shape
        img.encoding = 'rgb8'
        img.is_bigendian = 0
        img.step = img.width * 3
        img.data = array.array('B', rgb.tobytes())  # see the note at the imports
        self.image_pub.publish(img)


def exit_with_parent():
    """Get SIGTERM when the process that started us dies (a crashed ros2 launch, a closed
    terminal), so this process shuts down cleanly instead of lingering in the background."""
    try:
        ctypes.CDLL('libc.so.6', use_errno=True).prctl(1, signal.SIGTERM)  # 1 = PR_SET_PDEATHSIG
    except (OSError, AttributeError):
        pass  # not Linux: nothing to do


def main(args=None):
    exit_with_parent()
    rclpy.init(args=args)
    node = SonarSweepNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        # Ctrl-C can invalidate the context mid-publish; only that case is expected here.
        if rclpy.ok():
            raise
    finally:
        # Ctrl-C reaches the node twice under ros2 launch (terminal + launch forwarding).
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        rclpy.try_shutdown()
        signal.signal(signal.SIGINT, signal.SIG_IGN)  # try_shutdown restores rclpy's previous handler


if __name__ == '__main__':
    main()
