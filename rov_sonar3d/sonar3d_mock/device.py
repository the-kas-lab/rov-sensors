"""The emulated Sonar 3D-15: its settings, and the loop that sends RIP2 packets over UDP.

Like the real unit, it sends nothing until a client enables the acoustics and sets the
UDP output to multicast (224.0.0.96:4747) or unicast. Each shot is a RangeImage followed
by a BitmapImageGreyscale8 (signal strength) with the same sequence id, encoded with
wlsonar's RIP2 encoder (Snappy-compressed protobuf, CRC-32), i.e. byte-for-byte the
format the real sonar sends.
"""

import asyncio
import logging
import socket
import time

from google.protobuf.timestamp_pb2 import Timestamp
from wlsonar import range_image_protocol as rip

from .simulator import HEIGHT, MODES, PIXEL_SCALE_M, WIDTH, FOV_V_DEG, Simulator

log = logging.getLogger("sonar3d_mock")

MULTICAST_GROUP, MULTICAST_PORT = "224.0.0.96", 4747
FREQUENCY_HZ = 0   # not published by Water Linked; the mock reports 0


class MockSonar3D:
    def __init__(self, serial="0x00000000", version="1.7.0"):
        self.sim = Simulator()
        self.serial, self.version = serial, version
        # Factory state, as documented: acoustics and UDP output off.
        self.acoustics_enabled = False
        self.mode = "high-frequency"
        self.range = (0.0, 16.0)        # the real unit's default
        self.salinity = "salt"
        self.speed_of_sound = 0.0          # 0 = calculated from salinity and temperature
        self.imu_batch_enabled = False     # accepted, but the mock sends no ImuBatch
        self.udp = {"mode": "disabled", "unicast_destination_ip": "", "unicast_destination_port": 0}
        self.sequence_id = 0
        self.shots_sent = 0
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
        self._sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_TTL, 1)
        self._sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_LOOP, 1)  # same-machine receivers
        self._task = None

    @property
    def effective_speed_of_sound(self):
        if self.speed_of_sound > 0:
            return self.speed_of_sound
        return 1520.0 if self.salinity == "salt" else 1480.0

    def destination(self):
        if self.udp["mode"] == "multicast":
            return MULTICAST_GROUP, MULTICAST_PORT
        if self.udp["mode"] == "unicast":
            return self.udp["unicast_destination_ip"], self.udp["unicast_destination_port"]
        return None

    async def start(self):
        self._task = asyncio.create_task(self._shot_loop())

    async def stop(self):
        self._task.cancel()
        self._sock.close()

    async def _shot_loop(self):
        loop = asyncio.get_running_loop()
        next_t = loop.time()
        while True:
            next_t = max(next_t + 1.0 / MODES[self.mode]["rate_hz"], loop.time())
            dest = self.destination()
            if self.acoustics_enabled and dest is not None:
                try:
                    for packet in self.packets():
                        self._sock.sendto(packet, dest)
                    self.shots_sent += 1
                except OSError as e:
                    log.warning("Could not send to %s:%d: %s", dest[0], dest[1], e)
            await asyncio.sleep(max(0.0, next_t - loop.time()))

    def packets(self):
        """One shot as RIP2 packets: RangeImage, then BitmapImageGreyscale8."""
        distance, strength = self.sim.shoot(self.mode, *self.range)
        header = rip.Header(sequence_id=self.sequence_id)
        stamp = Timestamp()
        stamp.FromNanoseconds(time.time_ns())
        header.timestamp.CopyFrom(stamp)
        common = dict(header=header, speed_of_sound=self.effective_speed_of_sound, range=self.range[1],
                      frequency=FREQUENCY_HZ, width=WIDTH, height=HEIGHT,
                      fov_horizontal=MODES[self.mode]["fov_h_deg"], fov_vertical=FOV_V_DEG)
        range_image = rip.RangeImage(image_pixel_scale=PIXEL_SCALE_M,
                                     image_pixel_data=(distance.ravel() / PIXEL_SCALE_M).round().astype(int).tolist(),
                                     **common)
        bitmap = rip.BitmapImageGreyscale8(type=rip.BitmapImageType.SIGNAL_STRENGTH_IMAGE,
                                           image_pixel_data=strength.tobytes(), **common)
        self.sequence_id = (self.sequence_id + 1) & 0xFFFFFFFF
        return rip.packb(range_image), rip.packb(bitmap)
