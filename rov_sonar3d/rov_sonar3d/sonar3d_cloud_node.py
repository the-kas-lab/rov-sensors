#!/usr/bin/env python3
"""Turns Sonar 3D-15 shots into a point cloud and images for Foxglove.

The driver (sonar3d_node) publishes only the raw shot, which is what gets recorded. This
node draws it, so a replayed bag looks the same as a live session.

Every pixel of the sonar's range image is a ray from the transducer, with its own yaw
(left-right) and pitch (up-down) inside the field of view; its value is how far along
the ray the strongest echo was. ray direction x distance = a 3D point.

Subscribes:
    sonar3d/frame           rov_interfaces/Sonar3dFrame
Publishes:
    sonar3d/points          sensor_msgs/PointCloud2   x, y, z, intensity of every pixel with an echo,
                                                      in ROS axes (x forward, y left, z up)
    sonar3d/range_image     sensor_msgs/Image (32FC1) distance in metres, 0 = no data
    sonar3d/strength_image  sensor_msgs/Image (mono8) signal strength
    Both images: top row = upward-looking pixels, left column = port.
All with the frame's header (stamp and frame_id), so they line up with the recorded shot.
"""

import array
import ctypes
import math
import signal

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, PointCloud2, PointField

from rov_interfaces.msg import Sonar3dFrame

# array.array, not bytes: rclpy checks a bytes value element by element in Python
# (~160 ms for a 1 MB image), but takes an array.array('B') as is.

POINT_FIELDS = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                for i, n in enumerate(('x', 'y', 'z', 'intensity'))]


def ray_directions(width, height, fov_h_deg, fov_v_deg):
    """Unit ray of every pixel (row-major) in ROS axes (x forward, y left, z up)."""
    fov_h, fov_v = math.radians(fov_h_deg), math.radians(fov_v_deg)
    yaw = np.arange(width) / (width - 1) * fov_h - fov_h / 2       # positive = starboard
    pitch = np.arange(height) / (height - 1) * fov_v - fov_v / 2   # positive = up
    yaw, pitch = np.meshgrid(yaw, pitch)
    # Sonar axes (x fwd, y right, z down) per Water Linked; ROS (REP 103) flips y and z.
    return np.stack([np.cos(pitch) * np.cos(yaw),
                     -np.cos(pitch) * np.sin(yaw),
                     np.sin(pitch)], axis=-1).reshape(-1, 3).astype(np.float32)


def image_msg(header, pixels, encoding, bytes_per_pixel):
    img = Image()
    img.header = header
    img.height, img.width = pixels.shape
    img.encoding = encoding
    img.is_bigendian = 0
    img.step = img.width * bytes_per_pixel
    img.data = array.array('B', np.ascontiguousarray(pixels).tobytes())  # see the note at the imports
    return img


class Sonar3dCloudNode(Node):
    def __init__(self):
        super().__init__('sonar3d_cloud')
        self._geometry = None   # key of the cached rays
        self._rays = None
        self.points_pub = self.create_publisher(PointCloud2, 'sonar3d/points', qos_profile_sensor_data)
        self.range_pub = self.create_publisher(Image, 'sonar3d/range_image', qos_profile_sensor_data)
        self.strength_pub = self.create_publisher(Image, 'sonar3d/strength_image', qos_profile_sensor_data)
        self.create_subscription(Sonar3dFrame, 'sonar3d/frame', self._on_frame, qos_profile_sensor_data)

    def _on_frame(self, msg):
        w, h = msg.width, msg.height
        distance = np.asarray(msg.distance_m, dtype=np.float32)
        if w < 2 or h < 2 or distance.size != w * h:
            self.get_logger().warn(f'Frame has {distance.size} distances for {w}x{h} pixels; skipped',
                                   throttle_duration_sec=10.0)
            return
        strength = np.asarray(msg.strength, dtype=np.uint8) if len(msg.strength) == w * h else None

        key = (w, h, msg.fov_horizontal_deg, msg.fov_vertical_deg)
        if key != self._geometry:
            self._rays = ray_directions(*key)
            self._geometry = key

        valid = distance > 0
        pts = np.empty((int(valid.sum()), 4), dtype=np.float32)
        pts[:, :3] = self._rays[valid] * distance[valid, None]
        pts[:, 3] = strength[valid] if strength is not None else 0.0
        cloud = PointCloud2()
        cloud.header = msg.header
        cloud.height, cloud.width = 1, pts.shape[0]
        cloud.fields = POINT_FIELDS
        cloud.is_bigendian = False
        cloud.point_step = 16
        cloud.row_step = 16 * pts.shape[0]
        cloud.is_dense = True
        cloud.data = array.array('B', pts.tobytes())  # see the note at the imports
        self.points_pub.publish(cloud)

        # Images: flip rows so the top row looks up (row 0 of the sonar's image looks down).
        self.range_pub.publish(image_msg(msg.header, distance.reshape(h, w)[::-1], '32FC1', 4))
        if strength is not None:
            self.strength_pub.publish(image_msg(msg.header, strength.reshape(h, w)[::-1], 'mono8', 1))


def exit_with_parent():
    """Get SIGTERM when the process that started us dies (a crashed ros2 launch, a closed
    terminal), so this process shuts down instead of lingering in the background."""
    try:
        ctypes.CDLL('libc.so.6', use_errno=True).prctl(1, signal.SIGTERM)  # 1 = PR_SET_PDEATHSIG
    except (OSError, AttributeError):
        pass  # not Linux: nothing to do


def main(args=None):
    exit_with_parent()
    rclpy.init(args=args)
    node = Sonar3dCloudNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)  # a second Ctrl-C from ros2 launch
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
