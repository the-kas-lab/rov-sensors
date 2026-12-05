#!/usr/bin/env python3
"""ROS 2 driver for the Water Linked Sonar 3D-15 imaging sonar.

Configures the sonar over its HTTP integration API (wlsonar's Sonar3D client), receives its
RIP2 packets over UDP (multicast 224.0.0.96:4747 by default, or unicast) and publishes
every shot: a RangeImage (distance per pixel) with its signal-strength image.

Publishes:
    sonar3d/frame           rov_interfaces/Sonar3dFrame   every shot: distances + strengths + metadata
The point cloud and images for Foxglove are drawn from it by sonar3d_cloud_node, so they
can be regenerated from a recorded bag.

Parameters (range, mode and speed of sound can be changed live, e.g. from Foxglove's Parameters panel):
    host              sonar IP address (default 192.168.2.96: Romulus's sonar, static IP set in BlueOS)
    api_port          HTTP API port (80 on the sonar)
    udp_mode          multicast (other clients, e.g. the web GUI recorder, still receive) or unicast
    udp_port          local port for unicast
    multicast_iface   local IP to join the multicast group on; empty = the interface that
                      routes to the sonar
    range_min_m, range_max_m   distances the sonar reports (it accepts up to 16 m)
    acoustics_mode    high-frequency (40° x 40°, 20 Hz) or low-frequency (90° x 40°, 5 Hz)
    speed_of_sound    m/s; 0 = the sonar calculates it from salinity and temperature
    listen_only       don't configure the sonar, just publish what it sends
    frame_id          TF frame of the transducer
    stall_timeout_s   reconnect (and resend the settings) if no shot arrives for this long

The connection is retried every 2 s, so the node can start before the sonar (or the mock)
is up and survives the link dropping. On shutdown the acoustics are switched off, unless
listen_only is set.
"""

import array
import ctypes
import signal
import socket
import threading
import time

import numpy as np
import rclpy

try:
    import wlsonar
    from wlsonar import range_image_protocol as rip
except ImportError:
    raise SystemExit('wlsonar not found: run `source ~/ros2_ws/src/rov-sensors/env.sh` first '
                     '(it puts the project .venv on PYTHONPATH)')
from rcl_interfaces.msg import SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from rov_interfaces.msg import Sonar3dFrame

# array.array, not bytes: rclpy checks a bytes value element by element in Python
# (~160 ms for a 1 MB image), but takes an array.array('B') as is.

ACOUSTICS_MODES = ('high-frequency', 'low-frequency')
UDP_MODES = ('multicast', 'unicast')
MAX_RANGE_M = 16.0                # largest range the Sonar 3D-15 accepts (firmware 1.8.0; rated 15 m)
SONAR_PARAM_NAMES = ('range_min_m', 'range_max_m', 'acoustics_mode', 'speed_of_sound')
RECONNECT_DELAY_S = 2.0
HTTP_TIMEOUT_S = 3.0
SHUTDOWN_HTTP_TIMEOUT_S = 1.0     # keep shutdown well inside ros2 launch's 5 s before it escalates
RECV_TIMEOUT_S = 0.2


def check_sonar_params(p):
    """Why the sonar would reject these settings, or None if they're fine."""
    if not 0 <= p['range_min_m'] < p['range_max_m'] <= MAX_RANGE_M:
        return f'need 0 <= range_min_m < range_max_m <= {MAX_RANGE_M:g}'
    if p['acoustics_mode'] not in ACOUSTICS_MODES:
        return f'acoustics_mode must be {" or ".join(ACOUSTICS_MODES)}'
    if p['speed_of_sound'] < 0:
        return 'speed_of_sound must be >= 0 (0 = automatic)'
    return None


def local_ip_towards(host):
    """The local IP the OS would use to reach host (no packet is sent)."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect((host, 80))
        return s.getsockname()[0]
    finally:
        s.close()


def float32_array(values):
    return array.array('f', np.asarray(values, dtype=np.float32).tobytes())


class Sonar3dNode(Node):
    def __init__(self):
        super().__init__('sonar3d')
        self.declare_parameter('host', '192.168.2.96')
        self.declare_parameter('api_port', 80)
        self.declare_parameter('udp_mode', 'multicast')
        self.declare_parameter('udp_port', 4747)
        self.declare_parameter('multicast_iface', '')
        self.declare_parameter('range_min_m', 0.0)
        self.declare_parameter('range_max_m', 16.0)
        self.declare_parameter('acoustics_mode', 'high-frequency')
        self.declare_parameter('speed_of_sound', 0.0)
        self.declare_parameter('listen_only', False)
        self.declare_parameter('frame_id', 'sonar3d_link')
        self.declare_parameter('stall_timeout_s', 5.0)
        self.add_on_set_parameters_callback(self._on_set_parameters)
        # The callback only checks later changes; refuse bad start values too.
        if not self.get_parameter('host').value:
            raise SystemExit('sonar3d: host is empty: set host:=<the sonar\'s IP>')
        if self.get_parameter('udp_mode').value not in UDP_MODES:
            raise SystemExit(f'sonar3d: udp_mode must be {" or ".join(UDP_MODES)}')
        problem = check_sonar_params(self._sonar_params())
        if problem:
            raise SystemExit(f'sonar3d: {problem}')

        self.frame_pub = self.create_publisher(Sonar3dFrame, 'sonar3d/frame', qos_profile_sensor_data)

        self._client = None              # wlsonar.Sonar3D while connected
        self._lock = threading.Lock()    # guards _client against reconnects
        self._sonar_enabled = False      # this node switched the acoustics on: switch them off on shutdown
        self._stop = threading.Event()
        self._reader = threading.Thread(target=self._run, daemon=True)
        self._reader.start()

    # -- sonar connection ----------------------------------------------------

    def _run(self):
        """Reader thread: configure the sonar, receive shots, reconnect on any failure."""
        while not self._stop.is_set() and rclpy.ok():
            host = self.get_parameter('host').value
            sock = None
            try:
                client = wlsonar.Sonar3D(host, port=self.get_parameter('api_port').value, timeout=HTTP_TIMEOUT_S)
                sock = self._open_socket(host)
                self._configure(client, host)
                with self._lock:
                    self._client = client
                self._receive(sock)
            except Exception as e:  # requests / wlsonar / socket errors
                if self._stop.is_set() or not rclpy.ok():
                    break
                self.get_logger().warn(f'Sonar 3D-15 {host}: {e}; retrying in {RECONNECT_DELAY_S:.0f} s',
                                       throttle_duration_sec=10.0)
            finally:
                if sock is not None:
                    sock.close()
                with self._lock:
                    self._client = None
            self._stop.wait(RECONNECT_DELAY_S)

    def _open_socket(self, host):
        if self.get_parameter('udp_mode').value == 'unicast':
            sock = wlsonar.open_sonar_udp_unicast_socket(udp_port=self.get_parameter('udp_port').value)
        else:
            iface = self.get_parameter('multicast_iface').value or local_ip_towards(host)
            if iface.startswith('127.'):
                iface = '0.0.0.0'  # loopback can't join multicast; same-machine mocks loop back on the default interface
            sock = wlsonar.open_sonar_udp_multicast_socket(iface_ip=iface)
        sock.settimeout(RECV_TIMEOUT_S)
        return sock

    def _configure(self, client, host):
        about = client.about()
        if not self.get_parameter('listen_only').value:
            self._apply_sonar_params(client, self._sonar_params())
            if self.get_parameter('udp_mode').value == 'unicast':
                client.set_udp_unicast(local_ip_towards(host), self.get_parameter('udp_port').value)
            else:
                client.set_udp_multicast()
            client.set_acoustics_enabled(True)
            self._sonar_enabled = True
        lo, hi = client.get_range()
        self.get_logger().info(f'Connected to {about.product_name} at {host}: firmware {about.version_short}, '
                               f'range {lo:g}-{hi:g} m, UDP {client.get_udp_config().mode}')

    def _apply_sonar_params(self, client, p):
        client.set_range(p['range_min_m'], p['range_max_m'])
        client.set_speed_of_sound(p['speed_of_sound'])
        try:
            client.set_mode(p['acoustics_mode'])
        except wlsonar.VersionException as e:  # mode needs firmware 1.7.0+
            self.get_logger().warn(f'Not setting acoustics_mode: {e}', throttle_duration_sec=60.0)

    def _receive(self, sock):
        """Pair each RangeImage with the strength image of the same shot, publish, watch for stalls."""
        stall_timeout = self.get_parameter('stall_timeout_s').value
        last_shot = time.monotonic()
        pending = None        # RangeImage waiting for its strength image
        bitmap = None         # newest strength image
        while not self._stop.is_set() and rclpy.ok():
            try:
                packet, _addr = sock.recvfrom(wlsonar.UDP_MAX_DATAGRAM_SIZE)
            except socket.timeout:
                if pending is not None:          # its strength image isn't coming
                    self._publish(pending, None)
                    pending = None
                if time.monotonic() - last_shot > stall_timeout:
                    raise TimeoutError(f'no range images for {stall_timeout:.0f} s '
                                       '(acoustics on, and UDP output reaching this computer?)')
                continue
            try:
                msg = rip.unpackb(packet)
            except rip.UnknownProtobufTypeError:
                continue  # newer firmware may add message types: ignore them, as Water Linked advises
            except ValueError as e:  # bad identifier, CRC mismatch, truncated packet
                self.get_logger().warn(f'Dropped a bad packet: {e}', throttle_duration_sec=10.0)
                continue
            if isinstance(msg, rip.RangeImage):
                last_shot = time.monotonic()
                if pending is not None:
                    self._publish(pending, None)
                pending = None
                if bitmap is not None and bitmap.header.sequence_id == msg.header.sequence_id:
                    self._publish(msg, bitmap)
                else:
                    pending = msg
            elif isinstance(msg, rip.BitmapImageGreyscale8) and msg.type == rip.BitmapImageType.SIGNAL_STRENGTH_IMAGE:
                bitmap = msg
                if pending is not None and pending.header.sequence_id == msg.header.sequence_id:
                    self._publish(pending, msg)
                    pending = None

    def _sonar_params(self, overrides=None):
        values = {name: self.get_parameter(name).value for name in SONAR_PARAM_NAMES}
        values.update(overrides or {})
        return values

    def _on_set_parameters(self, params):
        changed = {p.name: p.value for p in params if p.name in SONAR_PARAM_NAMES}
        if not changed:
            return SetParametersResult(successful=True)
        p = self._sonar_params(changed)
        problem = check_sonar_params(p)
        if problem:
            return SetParametersResult(successful=False, reason=problem)
        with self._lock:
            client = self._client
        if client is not None and not self.get_parameter('listen_only').value:
            try:
                self._apply_sonar_params(client, p)
            except Exception as e:
                return SetParametersResult(successful=False, reason=str(e))
            self.get_logger().info(f'Reconfigured sonar: {changed}')
        return SetParametersResult(successful=True)

    # -- publishing ----------------------------------------------------------

    def _publish(self, ri, bitmap):
        w, h = ri.width, ri.height
        distance = np.asarray(ri.image_pixel_data, dtype=np.float32) * ri.image_pixel_scale
        if distance.size != w * h:
            self.get_logger().warn(f'Range image has {distance.size} pixels, expected {w}x{h}; dropped',
                                   throttle_duration_sec=10.0)
            return
        strength = None
        if bitmap is not None and len(bitmap.image_pixel_data) == w * h:
            strength = np.frombuffer(bitmap.image_pixel_data, dtype=np.uint8)

        stamp = self.get_clock().now().to_msg()   # host receive time, as for the other sensors
        frame_id = self.get_parameter('frame_id').value

        msg = Sonar3dFrame()
        msg.header.stamp = stamp
        msg.header.frame_id = frame_id
        msg.sequence_id = ri.header.sequence_id
        msg.speed_of_sound = ri.speed_of_sound
        msg.range_max_m = ri.range
        msg.frequency_hz = ri.frequency
        msg.fov_horizontal_deg = ri.fov_horizontal
        msg.fov_vertical_deg = ri.fov_vertical
        msg.width, msg.height = w, h
        msg.distance_m = float32_array(distance)
        msg.strength = array.array('B', strength.tobytes() if strength is not None else b'')  # see the note at the imports
        self.frame_pub.publish(msg)

    def shutdown(self):
        # Stop the reader first, so it can't switch the acoustics on again after they're off.
        self._stop.set()
        self._reader.join(timeout=3.0)
        if not self._sonar_enabled or self.get_parameter('listen_only').value:
            return
        host = self.get_parameter('host').value
        try:
            # Don't rely on the reader's client: between retries it has none.
            client = wlsonar.Sonar3D(host, port=self.get_parameter('api_port').value,
                                     timeout=SHUTDOWN_HTTP_TIMEOUT_S)
            client.set_acoustics_enabled(False)   # stop pinging so the sonar isn't left transmitting
        except Exception as e:
            self.get_logger().warn(f'Could not switch off the Sonar 3D-15 at {host} on shutdown: {e}')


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
    node = Sonar3dNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Ctrl-C reaches the node twice under ros2 launch (terminal + launch forwarding);
        # don't let the second one interrupt a clean shutdown.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
        signal.signal(signal.SIGINT, signal.SIG_IGN)  # try_shutdown restores rclpy's previous handler


if __name__ == '__main__':
    main()
