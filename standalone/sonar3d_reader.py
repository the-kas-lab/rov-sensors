#!/usr/bin/env python3
"""Read range images from a Water Linked Sonar 3D-15 (no ROS).

The sonar is configured over its HTTP integration API (port 80, /api/v1/integration) and
sends RIP2 packets over UDP: by default multicast to 224.0.0.96:4747. Each shot is a
RangeImage (256 x 64 distances) plus a signal-strength image. This script uses Water
Linked's wlsonar package for both.

Examples:
    python sonar3d_reader.py --count 10                           # Romulus's sonar at 192.168.2.96
    python sonar3d_reader.py --mode low-frequency --range 10
    python sonar3d_reader.py --listen-only                        # don't change the sonar's settings
    python sonar3d_reader.py --host 127.0.0.1 --api-port 8002     # the mock (ros2 run rov_sonar3d sonar3d_mock)

On exit the acoustics, range, mode and UDP output are restored to what they were,
unless --listen-only is set.
"""

import argparse
import signal
import socket
import time

import numpy as np
import wlsonar
from wlsonar import range_image_protocol as rip


def nearest(ri):
    """(distance, yaw, pitch) of the closest echo in a RangeImage, or None."""
    d = np.asarray(ri.image_pixel_data, dtype=np.float64) * ri.image_pixel_scale
    if not (d > 0).any():
        return None
    i = int(np.argmin(np.where(d > 0, d, np.inf)))
    row, col = divmod(i, ri.width)
    yaw = col / (ri.width - 1) * ri.fov_horizontal - ri.fov_horizontal / 2
    pitch = row / (ri.height - 1) * ri.fov_vertical - ri.fov_vertical / 2
    return d[i], yaw, pitch


def local_ip_towards(host):
    """The local IP the OS would use to reach host (no packet is sent)."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect((host, 80))
        return s.getsockname()[0]
    finally:
        s.close()


def main():
    parser = argparse.ArgumentParser(description="Water Linked Sonar 3D-15 reader")
    parser.add_argument("--host", default="192.168.2.96", help="sonar IP address (Romulus's static address)")
    parser.add_argument("--api-port", type=int, default=80, help="HTTP API port (the mock uses 8002)")
    parser.add_argument("--range", type=float, default=16.0, help="farthest distance reported (m, max 16)")
    parser.add_argument("--mode", choices=("high-frequency", "low-frequency"), default="high-frequency")
    parser.add_argument("--count", type=int, default=0, help="stop after N shots (0 = forever)")
    parser.add_argument("--listen-only", action="store_true", help="don't change the sonar's settings")
    args = parser.parse_args()

    # Restore the sonar's settings on SIGTERM (e.g. `timeout`, `kill`) as well as on Ctrl-C.
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    sonar = wlsonar.Sonar3D(args.host, port=args.api_port)
    about = sonar.about()
    print(f"Connected: {about.product_name} firmware {about.version_short} at {args.host}")

    saved = None
    if not args.listen_only:
        saved = (sonar.get_acoustics_enabled(), sonar.get_range(), sonar.get_udp_config())
        try:
            saved += (sonar.get_mode(),)
            sonar.set_mode(args.mode)
        except wlsonar.VersionException as e:  # mode needs firmware 1.7.0+
            print(f"Not setting the mode: {e}")
        sonar.set_range(0.0, args.range)
        sonar.set_udp_multicast()
        sonar.set_acoustics_enabled(True)

    # Join the multicast group on the interface that reaches the sonar: with several networks
    # (e.g. Wi-Fi + tether), the default interface would never see the sonar's packets.
    iface = local_ip_towards(args.host)
    sock = wlsonar.open_sonar_udp_multicast_socket(iface_ip="0.0.0.0" if iface.startswith("127.") else iface)
    sock.settimeout(1.0)
    received = 0
    last_rx = time.monotonic()
    try:
        while args.count == 0 or received < args.count:
            try:
                packet, _ = sock.recvfrom(wlsonar.UDP_MAX_DATAGRAM_SIZE)
            except socket.timeout:
                if time.monotonic() - last_rx > 3:
                    print("Waiting for range images... (acoustics on, UDP output reaching this computer?)")
                    last_rx = time.monotonic()
                continue
            try:
                msg = rip.unpackb(packet)
            except rip.UnknownProtobufTypeError:
                continue
            if not isinstance(msg, rip.RangeImage):
                continue
            last_rx = time.monotonic()
            received += 1
            valid = np.count_nonzero(msg.image_pixel_data) / max(len(msg.image_pixel_data), 1)
            near = nearest(msg)
            near_text = (f"nearest {near[0]:.2f} m at yaw {near[1]:+.1f}° pitch {near[2]:+.1f}°"
                         if near else "no echoes")
            print(f"#{msg.header.sequence_id:6d}  {msg.width}x{msg.height}  fov {msg.fov_horizontal:g}x"
                  f"{msg.fov_vertical:g}°  range {msg.range:g} m  {valid * 100:3.0f}% pixels  {near_text}")
    except KeyboardInterrupt:
        pass
    finally:
        sock.close()
        if saved is not None:
            enabled, (lo, hi), udp = saved[:3]
            sonar.set_range(lo, hi)
            sonar.set_udp_config(udp)
            if len(saved) > 3:
                sonar.set_mode(saved[3])
            sonar.set_acoustics_enabled(enabled)
        print(f"\nReceived {received} range images.")


if __name__ == "__main__":
    main()
