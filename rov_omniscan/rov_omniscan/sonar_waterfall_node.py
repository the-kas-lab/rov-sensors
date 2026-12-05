#!/usr/bin/env python3
"""Turns the stream of sonar profiles into a scrolling waterfall image.

Each incoming ping becomes one row of the image (newest at the top), with
colour = echo strength. Columns are distance from the transducer, left to right.

Subscribes:
    omniscan450/profile    rov_interfaces/OmniscanProfile
Publishes:
    omniscan450/waterfall  sensor_msgs/Image (rgb8), reliable QoS: subscribe with reliable QoS too

Parameters:
    history       pings (rows) kept in the image
    publish_rate  images per second; every ping still gets a row, this only
                  limits bandwidth (a 600x300 rgb8 image is ~540 kB)
    colormap      any matplotlib colormap name
    min_db, max_db  colour scale; NaN = use the scale the sonar reports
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
from sensor_msgs.msg import Image

from rov_interfaces.msg import OmniscanProfile

# array.array, not bytes: rclpy checks a bytes value element by element in Python
# (~160 ms for a 1 MB image), but takes an array.array('B') as is.

# Reliable, newest only, as for the multibeam fan: best-effort delivery loses many images
# this large (~540 kB at 600 x 300).
WATERFALL_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)


class SonarWaterfallNode(Node):
    def __init__(self):
        super().__init__('sonar_waterfall')
        self.declare_parameter('history', 300)
        self.declare_parameter('publish_rate', 10.0)
        self.declare_parameter('colormap', 'inferno')
        self.declare_parameter('min_db', math.nan)
        self.declare_parameter('max_db', math.nan)

        cmap = matplotlib.colormaps[self.get_parameter('colormap').value]
        self._lut = (cmap(np.linspace(0.0, 1.0, 256))[:, :3] * 255).astype(np.uint8)

        self._rows = None      # (history, num_results) dB, row 0 = newest ping
        self._latest = None    # newest profile, for the header and colour scale
        self._dirty = False

        self.create_subscription(OmniscanProfile, 'omniscan450/profile', self._on_profile,
                                 qos_profile_sensor_data)
        self.image_pub = self.create_publisher(Image, 'omniscan450/waterfall', WATERFALL_QOS)
        self.create_timer(1.0 / self.get_parameter('publish_rate').value, self._publish)

    def _on_profile(self, msg):
        power = np.frombuffer(msg.power_db, dtype=np.float32)
        history = self.get_parameter('history').value
        if self._rows is None or self._rows.shape != (history, power.size):
            # First ping, or the range/sample settings changed: start a fresh image.
            self._rows = np.full((history, power.size), msg.min_pwr_db, dtype=np.float32)
        self._rows[1:] = self._rows[:-1]
        self._rows[0] = power
        self._latest = msg
        self._dirty = True

    def _publish(self):
        if not self._dirty or not rclpy.ok():
            return
        self._dirty = False
        msg = self._latest
        lo = self.get_parameter('min_db').value
        hi = self.get_parameter('max_db').value
        lo = msg.min_pwr_db if math.isnan(lo) else lo
        hi = msg.max_pwr_db if math.isnan(hi) else hi

        index = np.clip((self._rows - lo) / (hi - lo) * 255.0, 0, 255).astype(np.uint8)
        rgb = self._lut[index]

        img = Image()
        img.header = msg.header
        img.height, img.width = index.shape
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
    node = SonarWaterfallNode()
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
