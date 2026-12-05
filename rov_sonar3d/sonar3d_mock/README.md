# Sonar 3D-15 mock

Emulates a Water Linked Sonar 3D-15 so the 3D sonar driver can be developed without the
sonar.

| Port | What | Who uses it |
|---|---|---|
| 8002 (HTTP) | Integration API, `/api/v1/integration/...` (the real sonar uses port 80) | `sonar3d_node`, `standalone/sonar3d_reader.py`, `wlsonar.Sonar3D` |
| UDP 4747 | RIP2 shots, multicast to `224.0.0.96` (or unicast, as configured) | the same clients |

The integration API mirrors Water Linked's `swagger.json`: the same paths, JSON bodies
and status codes (204 on success, 400 on bad input). Shots are encoded with `wlsonar`'s
own RIP2 encoder, so they are byte-for-byte in the real format: a `RangeImage`, then a
signal-strength `BitmapImageGreyscale8` with the same sequence id, 256 × 64 pixels,
40° × 40° at 20 Hz (high-frequency) or 90° × 40° at 5 Hz (low-frequency). It reports
firmware 1.7.0, so every `wlsonar` client function works.

## Run

```bash
source ~/ros2_ws/src/rov-sensors/env.sh
ros2 run rov_sonar3d sonar3d_mock
# or, without building:  cd rov-sensors/rov_sonar3d && python -m sonar3d_mock
```

Options: `--host` (HTTP interface, default `0.0.0.0`), `--http-port` (8002), `--serial`,
`--version` (firmware version to report; `wlsonar` needs 1.5.1+, mode and status 1.7.0+).

`ros2 launch rov_sonar3d sonar3d.launch.py use_mock:=true` starts it for you, together with
the ROS driver, which is already pointed at port 8002. Then point the standalone script at it:

```bash
python standalone/sonar3d_reader.py --host 127.0.0.1 --api-port 8002 --count 10
```

## Behaviour

- **Starts silent, like the real unit:** acoustics off and UDP output disabled until a
  client turns them on (`POST /acoustics/enabled`, `POST /udp`).
- **Multicast:** sent with TTL 1 and loopback on, through the default network interface,
  so receivers on the same computer get it. With no network connection at all, multicast
  can't be sent: use unicast to `127.0.0.1` instead (`udp_mode:=unicast` on the driver).
- **Accepted but not simulated:** salinity, speed of sound (it only changes the reported
  value) and the IMU batch output (no `ImuBatch` messages are sent).
- **Frequency:** reported as 0, because Water Linked doesn't publish the value.

## Simulated scene

Every pixel is a ray, using the sonar's own pixel-to-angle convention, traced against:
- a seabed 2.5 m below the sonar, which is pitched down 10°
- a wall 11 m ahead
- two poles, 5 m ahead 1.2 m to port, and 7.5 m ahead 2 m to starboard
- two rocks on the seabed, 4 m ahead 1 m to starboard, and 8.5 m ahead 2.5 m to port

The nearest hit gives the distance (with ±2 cm noise). Echo strength falls with incidence
angle and distance. Weak echoes, misses, anything beyond the range, and 2% of pixels at
random become 0 = "no data", as on the real sonar. The view sways ±3° so the image moves.

## HTTP API

Integration API (subset of the real one, same behaviour):

| Method | Path under `/api/v1/integration` | Body |
|---|---|---|
| GET | `/about`, `/status`, `/temperature`, `/time/status` | |
| GET/POST | `/acoustics/enabled` | `true` / `false` |
| GET/POST | `/acoustics/mode` | `"high-frequency"` / `"low-frequency"` |
| GET/POST | `/acoustics/range` | `{"min": 0, "max": 16}` (max ≤ 16, as on the real unit) |
| GET/POST | `/acoustics/salinity` | `"fresh"` / `"salt"` |
| GET/POST | `/acoustics/speed_of_sound` | number, `0` = automatic |
| GET/POST | `/output/imu-batch/enabled` | `true` / `false` |
| GET/POST | `/udp` | `{"mode": "multicast"}` or `{"mode": "unicast", "unicast_destination_ip": "…", "unicast_destination_port": 4747}` |

Mock-only:

| Method | Path | Description |
|---|---|---|
| GET | `/mock/status` | acoustics, mode, range, UDP output, where shots are going, shots sent |
| GET/PUT | `/mock/scene` | the simulated surroundings: seabed depth and tilt, wall, `poles`, `rocks`, noise, dropout |

Example: move the wall closer and add a rock straight ahead.

```bash
curl -X PUT localhost:8002/mock/scene -H 'content-type: application/json' -d '{
  "wall_distance_m": 7,
  "rocks": [{"x": 5, "y": 0, "z": 2.0, "radius": 0.6}]}'
```

## Files

- `simulator.py`: the scene and the per-pixel ray tracing
- `device.py`: the sonar's settings and the shot loop that sends RIP2 packets
- `api.py`: the FastAPI app, which runs the shot loop in its lifespan
- `__main__.py`: command-line entry point
