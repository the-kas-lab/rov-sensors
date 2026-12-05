# rov-sensors

ROS 2 (Humble) code for the BlueROV2 Heavy's sensors, viewed in **Foxglove**:

- **Sonar (both ROVs):** Cerulean Omniscan 450 FS at `192.168.2.92`. It uses the Blue Robotics Ping protocol on TCP `51200`.
- **Multibeam sonar (Remus):** Sonoptix ECHO at `192.168.2.42`. REST API on port `8000` (`/api/v1`, browsable at `/docs`); data as an H.264 RTSP stream at `rtsp://192.168.2.42:8554/raw`. The ROS driver is tested against the mock, not yet on the ROV.
- **3D sonar (Romulus):** Water Linked Sonar 3D-15 at `192.168.2.96` (static IP, set in BlueOS). HTTP integration API on port `80` (`/api/v1/integration`); data as RIP2 packets (Snappy-compressed protobuf range images) over UDP multicast `224.0.0.96:4747`. The ROS driver is tested against the mock, not yet on the ROV.
- **Camera (both ROVs):** the BlueROV USB camera, streamed by BlueOS as H.264 over RTSP or RTP/UDP.

Each sensor can be mocked, so everything can be developed and tested without the robot.

### The two ROVs

| ROV | Sensors | Start with | Foxglove layout |
|---|---|---|---|
| **Remus** | camera + Omniscan + **Sonoptix ECHO multibeam** | `robot:=remus` (the default) | `rov_bringup/config/remus_foxglove_layout.json` |
| **Romulus** | camera + Omniscan + **Water Linked Sonar 3D-15** | `robot:=romulus` | `rov_bringup/config/romulus_foxglove_layout.json` |

The two layouts are the same except for one panel: the multibeam fan on Remus, the 3D point cloud on Romulus. Import both once in Foxglove (Layouts → Import from file); Foxglove names them after the file, so switch between them from the Layouts menu.

---

## How to run

**Run `source ~/ros2_ws/src/rov-sensors/env.sh` first, in every new terminal.** It sets up ROS, the project's Python environment and the workspace.

| I want to… | Command | Needs the robot? |
|---|---|---|
| **Remus in Foxglove, no robot** | `ros2 launch rov_bringup rov.launch.py robot:=remus use_omniscan_mock:=true use_multibeam_mock:=true use_camera_mock:=true use_foxglove_app:=true` (camera = laptop webcam; another one: `camera_mock_device:=/dev/videoN`) | No |
| **Romulus in Foxglove, no robot** | `ros2 launch rov_bringup rov.launch.py robot:=romulus use_omniscan_mock:=true use_sonar3d_mock:=true use_camera_mock:=true use_foxglove_app:=true` | No |
| Turn the mock ROV, to paint the Omniscan sweep map | `ros2 run rov_omniscan mock_heading_teleop` in a **second terminal** (← → turn, space auto-turn); stands in for the robot's IMU | No |
| Real sonars, laptop webcam as the camera | `ros2 launch rov_bringup rov.launch.py robot:=remus use_camera_mock:=true use_foxglove_app:=true` | Sonars only |
| **Remus, real robot** | `ros2 launch rov_bringup rov.launch.py robot:=remus use_foxglove_app:=true` (laptop must be `192.168.2.1`, see [Camera stream setup](#camera-stream-setup)) | Yes |
| **Romulus, real robot** | `ros2 launch rov_bringup rov.launch.py robot:=romulus use_foxglove_app:=true` | Yes |
| Real robot, camera over RTSP instead | `ros2 launch rov_bringup rov.launch.py camera_url:=rtsp://192.168.2.2:8554/<name> use_foxglove_app:=true` | Yes |
| **Replay a recorded session** | `ros2 launch rov_bringup replay.launch.py bag:=<session>/bag use_foxglove_app:=true` (add `rate:=0.5`, `loop:=true`, `start_offset:=120`); then load the robot's layout | No |
| Sonar only | `ros2 launch rov_omniscan omniscan450.launch.py` (add `use_mock:=true` for no robot) | Optional |
| Multibeam only | `ros2 launch rov_sonoptix sonoptix_echo.launch.py` (add `use_mock:=true` for no robot, or `range_m:=15` etc.) | Optional |
| 3D sonar only | `ros2 launch rov_sonar3d sonar3d.launch.py` (or `use_mock:=true`; `acoustics_mode:=low-frequency` for the wide 90° view) | Optional |
| Camera only | `ros2 launch rov_camera camera.launch.py url:=rtsp://…` (or `use_mock:=true`) | Optional |
| Check that the sonar is reachable | `ping 192.168.2.92` | Yes |
| Print 10 sonar pings (standalone, no ROS) | `python standalone/omniscan450_reader.py --count 10` | Yes |
| Record sonar pings to CSV (standalone, no ROS) | `python standalone/omniscan450_reader.py --count 100 --csv out.csv` | Yes |
| Check that the multibeam is reachable | `ping 192.168.2.42` | Yes |
| Print the multibeam's settings (standalone, no ROS) | `python standalone/sonoptix_echo_api.py` | Yes |
| Print 3D sonar shots (standalone, no ROS) | `python standalone/sonar3d_reader.py --count 10` | Yes |
| Print 10 multibeam frames (standalone, no ROS) | `python standalone/sonoptix_echo_reader.py --count 10` | Yes |
| Save the multibeam's API schema | `python standalone/sonoptix_echo_api.py --openapi echo_api.json` | Yes |
| Show the camera with OpenCV (standalone, no ROS) | `python standalone/bluerov_camera_reader.py --udp-port 5600` | Yes |
| Run only the mock sonar | `ros2 run rov_omniscan omniscan_mock` | No |
| Run the mock multibeam (REST + RTSP) | `ros2 run rov_sonoptix sonoptix_mock`, then use `--host 127.0.0.1 --port 8001` (reader: `--api-port 8001`) with the multibeam scripts | No |

**Stop anything with Ctrl-C.** The sonar drivers and readers send their sonar a stop command when they exit, so it isn't left transmitting. The multibeam driver also switches the ECHO back to its WebRTC video stream, for the web viewer. On shutdown the launch log shows `ffmpeg … exit code 255` when the camera mock was running. That's normal: ffmpeg always exits that way when interrupted.

### `rov_bringup rov.launch.py` arguments

| Argument | Default | Meaning |
|---|---|---|
| `robot` | `remus` | which ROV: `remus` (multibeam) or `romulus` (3D sonar). Sets which imaging sonar starts. |
| `use_omniscan_mock` | `false` | run the mock sonar on this machine instead of the real one |
| `use_multibeam_mock` | `false` | run the mock Sonoptix ECHO on this machine instead of the real one |
| `use_sonar3d_mock` | `false` | run the mock Water Linked Sonar 3D-15 on this machine instead of the real one |
| `use_camera_mock` | `false` | stream a local webcam instead of the robot camera |
| `camera_mock_device` | `/dev/video0` | webcam used when `use_camera_mock:=true` |
| `use_sonar`, `use_camera` | `true` | turn the Omniscan or the camera off |
| `use_multibeam`, `use_sonar3d` | `auto` | `auto` = if this `robot` has it; `true` / `false` force it on or off (e.g. `use_sonar3d:=true` on Remus) |
| `sonar_host` | `192.168.2.92` | sonar IP |
| `multibeam_host` | `192.168.2.42` | multibeam IP |
| `sonar3d_host` | `192.168.2.96` | Sonar 3D-15 IP (Romulus's static address) |
| `camera_url` | *(empty)* | RTSP URL from BlueOS → Video Streams. Empty means UDP on `camera_udp_port`. |
| `camera_udp_port` | `5600` | port receiving the BlueOS RTP/H.264 stream |
| `use_foxglove_app` | `false` | open the Foxglove desktop app, already connected |
| `bridge_port` | `8765` | Foxglove websocket port |
| `use_mavros` | `true` | start mavros (connection, clock, IMU, pose, depth, thruster plugins) for the sweep map's heading and the recorded vehicle state; runs alongside QGroundControl |
| `mavros_fcu_url` | `udp://0.0.0.0:14551@` | listen on port 14551 for BlueOS's "ROS mavros" endpoint ([setup](#mavlink-for-mavros-one-time-blueos-setup)), so QGroundControl keeps 14550 |

The per-sensor launch files take more options, such as `range_m:=20 gain_index:=5` for the sonar, `range_m:=15 operation_mode:=2` for the multibeam and `max_width:=1280 publish_raw:=true` for the camera. See [Reference](#reference).

---

## Recording a dataset

With the sensors running (`ros2 launch rov_bringup rov.launch.py robot:=…`), in another terminal:

```bash
./record_bag.sh                                # to the external drive, robot detected automatically
./record_bag.sh --note "tank, pole at 3 m"     # free-text note saved with the session
./record_bag.sh --viz                          # also record the display images (sweep, fan, point cloud)
./record_bag.sh --out ~/bags --split-min 5     # other folder; new bag file every 5 min
```

Stop with **Ctrl-C**: the bag is closed properly and the session summary completed.

Each session is a folder `<out>/<robot>_<date>_<time>/` (default out: `/media/gesem/Expansion/rov_bags`, or set `ROV_BAG_DIR`) with:
- `bag/`: the rosbag2 recording. MCAP with zstd compression if `ros-humble-rosbag2-storage-mcap` is installed (recommended: smaller, opens directly in Foxglove), otherwise SQLite. Split into a new file every 10 minutes.
- `session_info.yaml`: robot, note, start/end time, git commit, each sensor's settings at the start, and the topics recorded with their message counts.

What's recorded (raw data; the display images can be regenerated by replaying the bag):

| Group | Topics |
|---|---|
| Camera | `/camera/video` (H.264 as sent by BlueOS) |
| Omniscan | `/omniscan450/profile`, `/omniscan450/peak` |
| Multibeam (Remus) | `/sonoptix_echo/frame` |
| 3D sonar (Romulus) | `/sonar3d/frame` |
| Orientation | `/mavros/imu/data` (+ `data_raw`, `mag`), `/mavros/global_position/compass_hdg` |
| Depth | `/mavros/global_position/rel_alt`, `/mavros/imu/static_pressure`, `/mavros/vfr_hud`, water temperature |
| Pose / velocity | `/mavros/global_position/local` (EKF odometry), `/mavros/local_position/*` (once ArduSub has a position estimate, e.g. with a DVL) |
| Pilot and thrusters | `/mavros/rc/in`, `/mavros/rc/out` |
| Vehicle | `/mavros/state` (armed, mode), `/mavros/battery`, `/mavros/sys_status`, status text |
| Context | `/parameter_events` (setting changes during the run), `/rosout`, `/tf`, `/tf_static` |

Rates as recorded on Romulus: camera 31/s, Omniscan 57/s, 3D sonar 20/s, orientation and `vfr_hud` 10/s, pose/depth/battery 3/s, pilot/thrusters/pressure 2/s (ArduSub's default stream rates). Size about **3 MB/s (≈11 GB/hour)** uncompressed. Topics that aren't published, like the other ROV's sonar, are simply absent from the bag.

To use a recording:
- **Replay it like a live session:** `ros2 launch rov_bringup replay.launch.py bag:=<session>/bag use_foxglove_app:=true`, then load the robot's layout. It plays the bag and redraws the sweep map, the multibeam fan and the 3D sonar point cloud and images from the raw data (`sonar_sweep_node`, `sonoptix_fan_node`, `sonar3d_cloud_node`), with the Foxglove bridge. The sweep map needs `/mavros/imu/data` in the bag. For a bag recorded with `--viz`, add `regenerate:=false`.
- **Scrub through it:** in Foxglove, *Open local file* and pick the `.mcap` files in `bag/`. No ROS needed (the bag carries our message definitions), but only the raw topics are there: camera, mavros, Omniscan profile, sonar frames.

`ros2 bag play` by itself shows nothing in Foxglove: it needs `env.sh` sourced (otherwise it skips our message types), a running Foxglove bridge, and the drawing nodes. `replay.launch.py` does all three.

## First-time setup

```bash
# 1. Python environment with the packages ROS doesn't provide (brping, matplotlib, fastapi...)
cd ~/ros2_ws/src/rov-sensors
python3 -m venv --system-site-packages .venv && touch .venv/COLCON_IGNORE
.venv/bin/pip install -r requirements.txt

# 2. System packages: camera (GStreamer), Foxglove's video message, mavros (already installed on the dev laptop)
sudo apt install python3-gi gstreamer1.0-plugins-good gstreamer1.0-plugins-bad gstreamer1.0-libav ffmpeg \
    ros-humble-foxglove-msgs ros-humble-mavros

# 3. Build the ROS packages
cd ~/ros2_ws
source src/rov-sensors/env.sh
colcon build --symlink-install --packages-select rov_interfaces rov_omniscan rov_sonoptix rov_sonar3d rov_camera rov_bringup

# 4. In Foxglove: Layouts → Import from file → rov_bringup/config/remus_foxglove_layout.json,
#    and again for romulus_foxglove_layout.json
#    (sonar-only layout: rov_omniscan/config/omniscan450_foxglove_layout.json,
#     multibeam-only: rov_sonoptix/config/sonoptix_echo_foxglove_layout.json,
#     3D sonar only: rov_sonar3d/config/sonar3d_foxglove_layout.json)
```

**Multibeam mock's video stream:** the mock's RTSP stream needs GStreamer's RTSP server and x264 encoder, which the steps above don't install: `sudo apt install gir1.2-gst-rtsp-server-1.0 gstreamer1.0-plugins-ugly`. Without them the mock serves only its REST API.

**When to rebuild:** only after changing a `.msg` file, `setup.py`, `package.xml` or adding files. Python changes take effect without a rebuild, because of `--symlink-install`.

**Why `env.sh` is needed:** ROS node scripts run with the system `/usr/bin/python3`, which can't see packages inside a venv. `env.sh` adds the venv to `PYTHONPATH`. If you forget it, the sonar driver stops with `brping not found`.

---

## Testing with the real robot

1. **Network:** your computer should be `192.168.2.1` (see [Camera stream setup](#camera-stream-setup)). `ping 192.168.2.2` (BlueOS) and `ping 192.168.2.92` (sonar) should both reply.
2. **Sonar, with the standalone script first:** `python standalone/omniscan450_reader.py --count 10`. It's known to work on this robot, so if it fails, the problem is hardware or network. Expect `Connected … device_type=104 rev=2 fw=1.5.6`.
3. **Multibeam, with the standalone script first:** `ping 192.168.2.42`, then `python standalone/sonoptix_echo_reader.py --count 10`. Expect `Frames: 256 beams x 404 samples for 6.0 m`.
4. **Everything:** `ros2 launch rov_bringup rov.launch.py robot:=remus use_foxglove_app:=true` (or `robot:=romulus`). The multibeam node should log `Receiving frames: 256 beams x 404 samples, 6 m, HF, 120 deg`. The camera node should log `Receiving camera from udp port 5600: 1920x1080` within a few seconds.

### Camera stream setup

BlueOS (Mavlink Camera Manager) creates a 1080p30 H.264 **UDP** stream for each USB camera and **pushes** it to **`192.168.2.1:5600`**, the standard Blue Robotics topside address. Unlike the sonar, which answers whoever connects to it, this stream only reaches a computer with that exact address.

**Recommended (one-time):** give the tether adapter the standard address. It's stored in the adapter's network profile, so it applies every time you plug it in:

```bash
sudo nmcli con mod "Wired connection 2" ipv4.method manual ipv4.addresses 192.168.2.1/24
sudo nmcli con up "Wired connection 2"     # "Wired connection 2" = the USB tether adapter's profile
```

Then use the launch defaults (`camera_udp_port` 5600). QGC, BlueOS in the browser and the sonar keep working.

| Alternative | How | When |
|---|---|---|
| RTSP | BlueOS → Video Streams → switch the stream to RTSP and copy its URL (typically `rtsp://192.168.2.2:8554/<name>`). Pass `camera_url:=…`. | Any computer IP works, but QGC must then be pointed at the RTSP URL too |
| Extra UDP endpoint | BlueOS → Video Streams → edit `UDP Stream 0` → add `udp://<your IP>:5602`. Pass `camera_udp_port:=5602`. | A second topside computer, or QGC video at the same time (see below) |

**QGC and the camera node can't share port 5600.** Whichever socket the stream lands on takes it from the other, so the camera comes in bursts or not at all (log: `no frames for 5 s … restarting`). Disabling video in QGC doesn't reliably prevent this: QGC was seen holding and reading 5600 with its source set to *Video Stream Disabled*. Check with `ss -ulpn | grep 5600`. The reliable setup is the `udp://192.168.2.1:5602` endpoint above, launching with `camera_udp_port:=5602`.

### MAVLink for mavros (one-time BlueOS setup)

The autopilot (ArduSub) is wired to the Raspberry Pi, not to the network. BlueOS's **mavlink-router** forwards its MAVLink to each program that needs it, one UDP port per program (the BlueOS equivalent of MAVProxy's `output add`):

```
ArduSub ── BlueOS mavlink-router ──┬── udp → 192.168.2.1:14550 ── QGroundControl (piloting, Xbox controller)   built in
                                   └── udp → 192.168.2.1:14551 ── mavros (sweep heading, recorded vehicle state)  add once
```

In BlueOS (`http://192.168.2.2`): the endpoints page is hidden until **Pirate Mode** is on. Click the **gear** at the bottom of the left menu → turn on **Pirate Mode**; **MAVLink Endpoints** then appears in the left menu. Open it → **+**:

| Field | Value |
|---|---|
| Name | `ROS mavros` |
| Type | **UDP Client** |
| IP | `192.168.2.1` |
| Port | `14551` |
| Persistent | on |

It's stored on the ROV, so do it once per robot (Remus and Romulus). The launch's mavros listens on 14551 by default (`mavros_fcu_url:=udp://0.0.0.0:14551@`). Check: `ros2 topic hz /mavros/imu/data` shows ~10 Hz with QGroundControl open.

Without the endpoint (e.g. a robot not set up yet), connect to BlueOS's built-in server port instead: `mavros_fcu_url:=udp://:14551@192.168.2.2:14550`.

**On a dive day, open:** the launch (sensors + mavros + Foxglove bridge), QGroundControl (with the camera on its own 5602 endpoint, see [Camera stream setup](#camera-stream-setup), so the two don't fight over port 5600), Foxglove, and `record_bag.sh` when recording. Not needed: MAVProxy (BlueOS already routes MAVLink), and BlueOS's sonar extension pages (Water Linked, SonarView), which talk to the sonars directly and can change their settings, so close those tabs after configuring.

---

## What's in Foxglove

Use the layout of the ROV you launched: `remus_foxglove_layout.json` or `romulus_foxglove_layout.json` in `rov_bringup/config/`. They differ only in the imaging-sonar panel.

| Panel | Shows | How to read it |
|---|---|---|
| Camera | `/camera/video` (H.264, decoded by Foxglove) | the live camera at full resolution and 30 fps |
| Sonar sweep map | `/omniscan450/sweep`: every ping drawn at the ROV's heading, top-down, north up, ROV in the centre | Turn the ROV to paint the surroundings. Rings = surfaces all around (the seabed, as the sonar points down); blocks and lines = objects and walls at that bearing. The white line is where the sonar points now. Mock runs: turn with `mock_heading_teleop`. |
| Multibeam fan | `/sonoptix_echo/fan`, a top-down view of the latest frame | The transducer is at the bottom centre, straight ahead is up and starboard is right. The radius is `range_m` and the angle covers the sector (120° at 700 kHz, 90° at 400 kHz). Bright = strong echo. |
| 3D sonar | `/sonar3d/points` in a 3D panel, coloured by echo strength | Every pixel with an echo as a point: x forward, y left, z up from the sonar. Drag to orbit. The seabed is a sloping sheet when the sonar is tilted down; objects stand out of it. Sonar-only layout also shows `/sonar3d/strength_image` (top = looking up, left = port). |
| Current ping | `power_db` against `range_m` for the latest ping | Spike = object, and its x position is the distance. The bump near 0 m is ring-down, so ignore it. The low jagged line is the noise floor. |
| Strongest echo | `/omniscan450/peak.range` over time | Distance to the strongest echo beyond `peak_blank_m` |
| Parameters | node parameters | Edit the sonar's `range_m`, `gain_index`, `peak_blank_m`… and the multibeam's `range_m`, `operation_mode` live. The sonars are reconfigured immediately. |

If a panel is empty:
- **Current ping:** set the X axis to **Path (current)** using `/omniscan450/profile.range_m[:]`.
- **Image panels:** check the topic in the panel settings.

---

## Troubleshooting

| Symptom | Cause / fix |
|---|---|
| `brping not found` | Run `source ~/ros2_ws/src/rov-sensors/env.sh` in that terminal. |
| Sonar: `No route to host` / `ping 192.168.2.92` gets no reply | The sonar is off, unplugged from the ROV's switch, or still booting. If BlueOS at `192.168.2.2` replies but the sonar doesn't, check the sonar's power and cable. |
| Camera: `no frames for 5 s (is the stream running and sent to this computer?)` | The stream goes to `192.168.2.1` and this computer has a different address (`ip -4 -br addr`), or QGC already holds port 5600. See [Camera stream setup](#camera-stream-setup). |
| Camera: `Could not open resource for reading and writing` | The RTSP URL is wrong or BlueOS isn't reachable. Copy the URL again from BlueOS → Video Streams. |
| `Connection refused … retrying in 2 s` once at startup with the mock | Normal: the driver started before the mock was ready. |
| `address already in use` (51200 / 8000 / 8765 / 5600) | A previous mock, bridge, launch or QGC is still running. `ss -lntup` shows which process owns the port. |
| Old readings flicker in with new ones (two of something publishing) | Processes from an earlier run are still alive. This project's processes now exit with their launch even if it crashes; to check, `ps aux | grep -E 'omniscan|sonoptix|sonar3d|bluerov_camera'`. Leftovers from before this fix: stop them with `kill -INT <pid>`. |
| Build fails: `error: can't copy '…/build/rov_bringup/config/rov_foxglove_layout.json': doesn't exist` | That layout was replaced by the Remus and Romulus layouts, and `--symlink-install` keeps a dead link to it. Delete it once: `rm ~/ros2_ws/build/rov_bringup/config/rov_foxglove_layout.json`, then build again. |
| Foxglove app doesn't open: `bad option: --no-sandbox` | VS Code terminals set `ELECTRON_RUN_AS_NODE=1`. The launch files clear it. To open Foxglove manually from a VS Code terminal, use `env -u ELECTRON_RUN_AS_NODE foxglove-studio`. |
| Multibeam: `no frames for 5 s (is the sonar enabled and its stream type RTSP?)` | Another client (the ECHO web viewer, `sonoptix_echo_api.py`) switched the stream type or disabled the sonar. The node re-enables it on its next retry, unless `listen_only` is set. Check with `python standalone/sonoptix_echo_api.py`. |
| Multibeam: `no reply from http://192.168.2.42:8000/api/v1` | The ECHO is off, unplugged or still booting: check `ping 192.168.2.42`. With the mock: it isn't running, or it uses another port. |
| Multibeam: `range_m must be one of 3, 6, 9, …` | The ECHO only keeps those ranges. Any other value would silently become 3 m, so the node refuses it. |
| 3D sonar: `no reply` / `Could not connect to Sonar 3D-15 at 192.168.2.96` | The sonar is off or still booting (`ping 192.168.2.96`), or its static IP was changed in BlueOS: pass `sonar3d_host:=<IP>` (combined launch) or `host:=<IP>` (its own launch). |
| 3D sonar: `no range images for 5 s (acoustics on, and UDP output reaching this computer?)` | Multicast isn't arriving. With several network interfaces, pass `multicast_iface:=<this computer's IP on the sonar's network>`, or use `udp_mode:=unicast`. A firewall blocking UDP 4747 has the same effect. |
| 3D sonar: `Not setting acoustics_mode: ... requires ... 1.7.0` | The sonar's firmware is older than 1.7.0, which added the mode API. Everything else works; update the firmware to change modes. |
| Multibeam fan view updates only about once a second | The subscriber uses best-effort QoS. The fan images (about 830 kB) are published reliable, because most best-effort messages that size are lost in transport. Subscribe with reliable QoS; Foxglove does this automatically. |
| Sonar or multibeam shows only ring-down near 0 m plus noise | Nothing within range, or the ROV is **out of the water**: sound barely passes from the transducer into air. |
| Sweep map stays empty; log says `No heading yet on /mavros/imu/data` | Nothing publishes the ROV's orientation. Mock runs: start `ros2 run rov_omniscan mock_heading_teleop` in a second terminal. Robot: mavros starts with the launch (`use_mavros`); check `ros2 topic hz /mavros/imu/data` and that BlueOS answers (`ping 192.168.2.2`). Check the "ROS mavros" endpoint exists and is enabled in BlueOS → MAVLink Endpoints (shown in Pirate Mode) ([setup](#mavlink-for-mavros-one-time-blueos-setup)). QGroundControl can stay open. |
| `/omniscan450/peak` stays at about 0.2–0.25 m | That's the edge of the ring-down. On the real sonar it extends past the default `peak_blank_m` of 0.2, so raise it to about 0.4 in the Parameters panel. |
| The reader prints `peak … @ 0.02 m` but Foxglove shows a different distance | Expected. The original reader doesn't skip the ring-down, but the ROS node does. |
| `standalone/bluerov_camera_reader.py`: `numpy.core.multiarray failed to import` | Ubuntu's OpenCV 4.5.4 needs numpy 1.x, but numpy 2 is installed. The ROS camera node doesn't use OpenCV, so it isn't affected. |

---

## Repository layout

```
rov-sensors/
├── README.md, env.sh, requirements.txt
├── standalone/                scripts that work without ROS (see standalone/README.md)
│   ├── omniscan450_reader.py        sonar: print / CSV, proven on the robot
│   ├── bluerov_camera_reader.py     camera: OpenCV viewer
│   ├── sonoptix_echo_api.py         multibeam: REST API status / control
│   ├── sonoptix_echo_reader.py      multibeam: RTSP frames → print / .npz
│   └── omniscan_10pings.csv         10 real pings recorded from this sonar
│
├── rov_interfaces/    shared ROS messages for all ROV sensors
│   ├── msg/OmniscanProfile.msg      one sonar ping: metadata + range_m[] + power_db[]
│   └── msg/SonoptixFrame.msg        one multibeam frame: metadata + range_m[] + beam_angle_deg[] + intensity[]
├── rov_omniscan/               sonar package
│   ├── rov_omniscan/omniscan450_node.py      driver: sonar → ROS topics
│   ├── rov_omniscan/sonar_sweep_node.py      profiles + IMU heading → top-down sweep map
│   ├── rov_omniscan/sonar_waterfall_node.py  profiles → waterfall image (optional)
│   ├── omniscan_mock/                       fake sonar: Ping protocol + FastAPI (own README),
│   │                                        plus mock_heading_teleop (keyboard as the IMU)
│   ├── launch/omniscan450.launch.py
│   └── config/omniscan450_foxglove_layout.json
├── rov_sonar3d/               3D sonar package
│   ├── rov_sonar3d/sonar3d_node.py           driver: HTTP setup + RIP2 over UDP → frame
│   ├── rov_sonar3d/sonar3d_cloud_node.py     frame → point cloud + range/strength images (also from a bag)
│   ├── sonar3d_mock/                        fake Sonar 3D-15: integration API + RIP2 shots (own README)
│   ├── launch/sonar3d.launch.py
│   └── config/sonar3d_foxglove_layout.json
├── rov_sonoptix/              multibeam package
│   ├── rov_sonoptix/sonoptix_echo_node.py    driver: REST setup + RTSP frames → ROS topics
│   ├── rov_sonoptix/sonoptix_fan_node.py     frames → fan-shaped (top-down) image
│   ├── sonoptix_mock/                       fake ECHO: REST API mirror + RTSP frames (own README)
│   ├── launch/sonoptix_echo.launch.py
│   └── config/sonoptix_echo_foxglove_layout.json
├── rov_camera/                camera package
│   ├── rov_camera/bluerov_camera_node.py    BlueOS stream → JPEG frames (GStreamer)
│   └── launch/camera.launch.py              (use_mock:=true = laptop webcam via ffmpeg)
└── rov_bringup/               starts everything
    ├── launch/rov.launch.py                 one ROV's sensors + one foxglove_bridge (robot:=remus|romulus)
    ├── launch/replay.launch.py              play a recorded bag + redraw the display topics + foxglove_bridge
    └── config/remus_foxglove_layout.json, romulus_foxglove_layout.json
```

```
sonar (or mock) ──TCP 51200──▶ omniscan450_node ──▶ /omniscan450/profile ──▶ sonar_sweep_node ──▶ /omniscan450/sweep
                         /mavros/imu/data (or mock_heading_teleop) ──────────────▲
                                               └──▶ /omniscan450/peak
ECHO (or mock) ──REST :8000 + RTSP H.264 :8554──▶ sonoptix_echo_node ──▶ /sonoptix_echo/frame ──▶ sonoptix_fan_node ──▶ /sonoptix_echo/fan
Sonar 3D-15 (or mock) ──HTTP :80 + RIP2 UDP 224.0.0.96:4747──▶ sonar3d_node ──▶ /sonar3d/frame ──▶ sonar3d_cloud_node ──▶ /sonar3d/points, /sonar3d/range_image, /sonar3d/strength_image
                                                          └──▶ /sonoptix_echo/image
BlueOS camera (or mock) ──RTSP / RTP-UDP H.264──▶ bluerov_camera_node ──▶ /camera/video (H.264 as received)
ArduSub ── BlueOS mavlink-router ──MAVLink UDP :14551──▶ mavros ──▶ /mavros/imu/data, pose, depth, thrusters
                                         all topics ──▶ foxglove_bridge :8765 ──▶ Foxglove
```

The camera only uses standard ROS messages. Any custom messages a sensor needs go in `rov_interfaces`.

**Why the multibeam uses its own message:** the community standard for imaging sonars is `marine_acoustic_msgs/ProjectedSonarImage`, which is installed with Jazzy. `SonoptixFrame` follows this repo's own pattern instead, like `OmniscanProfile`:
- It carries the range and beam axes as plain arrays (`range_m[]`, `beam_angle_deg[]`), so Foxglove can plot them directly.
- It keeps sonar-specific fields (`operation_mode`, `sector_deg`).

If outside tools need the multibeam data (e.g. `sonar_image_proc`), publishing a `ProjectedSonarImage` alongside it is a small addition to `sonoptix_echo_node`: one beam direction vector per `beam_angle_deg`, `ranges` = `range_m`, and `intensity` as `DTYPE_UINT8` image data.

The scripts in `standalone/` are intentionally **kept separate** from the ROS packages, as known-good references until the ROS nodes are validated on the robot.

---

## Reference

### Topics

| Topic | Type | Rate | Contents |
|---|---|---|---|
| `/omniscan450/profile` | `rov_interfaces/OmniscanProfile` | every ping (~58 Hz at 10 m) | ping metadata + `range_m[]`, `power_db[]` |
| `/omniscan450/peak` | `sensor_msgs/Range` | every ping | distance of the strongest echo beyond `peak_blank_m` |
| `/omniscan450/sweep` | `sensor_msgs/Image` (rgb8), **reliable** QoS | `publish_rate` (10 Hz; about 5 in practice) | top-down, north-up map: each ping at the ROV's heading |
| `/omniscan450/waterfall` | `sensor_msgs/Image` (rgb8), **reliable** QoS | `publish_rate` (10 Hz; about 8 in practice) | only with `use_waterfall:=true`: last `history` (300) pings, newest row on top |
| `/sonoptix_echo/frame` | `rov_interfaces/SonoptixFrame` | every frame (~15.6 Hz at 700 kHz, 12.6 Hz at 400 kHz) | frame metadata + `range_m[]`, `beam_angle_deg[]`, `intensity[]` (samples × 256 beams, uint8), about 260 kB |
| `/sonoptix_echo/image` | `sensor_msgs/Image` (mono8) | every frame | the same frame as an image: rows = range (nearest at the top), columns = beams (port on the left) |
| `/sonoptix_echo/fan` | `sensor_msgs/Image` (rgb8), **reliable** QoS | `publish_rate` (10 Hz) | top-down fan view of the latest frame, about 830 kB at the default 400 px |
| `/sonar3d/frame` | `rov_interfaces/Sonar3dFrame` | every shot (20 Hz high-frequency, 5 Hz low-frequency) | shot metadata + `distance_m[]` and `strength[]`, 64 × 256 row-major |
| `/sonar3d/points` | `sensor_msgs/PointCloud2` | every shot | `x, y, z, intensity` of each pixel with an echo, ROS axes (x forward, y left, z up) |
| `/sonar3d/range_image` | `sensor_msgs/Image` (32FC1) | every shot | distance in metres, 0 = no data; top row looks up, left column = port |
| `/sonar3d/strength_image` | `sensor_msgs/Image` (mono8) | every shot | signal strength, same orientation |
| `/camera/video` | `foxglove_msgs/CompressedVideo` (h264), **reliable** QoS | camera rate (30 Hz) | the BlueOS H.264 stream, passed through without decoding (~40 kB per frame at 1080p; a keyframe about every second) |
| `/camera/image_raw/compressed` | `sensor_msgs/CompressedImage` (jpeg) | camera rate | only with `publish_jpeg:=true`: decoded and re-encoded frames (~70% of a CPU core at 1080p30) |
| `/camera/image_raw` | `sensor_msgs/Image` (rgb8) | camera rate | only with `publish_raw:=true`. About 6 MB/frame at 1080p, so use it for local vision nodes only. |

### `omniscan450_node` parameters

| Parameter | Default | Live? | Meaning |
|---|---|---|---|
| `host`, `port` | `192.168.2.92`, `51200` | on reconnect | sonar address |
| `start_m`, `range_m` | `0.0`, `10.0` | ✅ | scan window (m) |
| `num_results` | `600` | ✅ | samples per ping |
| `gain_index` | `-1` | ✅ | 0–7, `-1` = auto |
| `ping_rate_hz` | `0` | ✅ | `0` = as fast as the range allows |
| `listen_only` | `false` | no | don't configure the sonar, just publish what it sends |
| `frame_id` | `omniscan450_link` | ✅ | TF frame of the transducer |
| `peak_blank_m` | `0.2` | ✅ | ignore this much ring-down when finding the peak |
| `stall_timeout_s` | `5.0` | on reconnect | reconnect, and resend the settings, if no ping arrives for this long |

The driver retries its connection every 2 s, and reconnects if no ping arrives for `stall_timeout_s`; reconnecting resends the settings, which restarts a sonar that another client stopped. Invalid start values are refused at startup. On shutdown it always sends the sonar a stop command, even mid-retry, unless `listen_only` is set.

It reads the socket through a small subclass of brping's `Omniscan450`: brping 0.2.5's `read_io()` spins at 100% CPU and never times out while the sonar sends nothing. `standalone/omniscan450_reader.py` still uses plain brping.

### `sonar_sweep_node` parameters

| Parameter | Default | Meaning |
|---|---|---|
| `heading_topic` | `/mavros/imu/data` | `sensor_msgs/Imu` with the ROV's orientation (ENU, as mavros publishes it). Launch argument of the same name. |
| `mount_yaw_deg` | `0.0` | sonar direction relative to the ROV's bow (clockwise) |
| `mount_tilt_deg` | `0.0` | how far the sonar points down. `0` shows slant range, as Ping Viewer does; set the real tilt to convert to horizontal distance. |
| `image_size` | `600` | map width and height in pixels; it spans the whole range |
| `angle_bins` | `720` | angular resolution (0.5°) |
| `max_fill_deg` | `15.0` | largest turn between two pings that is filled in; bigger jumps paint only the beam width |
| `beam_width_deg` | `2.0` | angle each ping covers at least |
| `publish_rate` | `10.0` | images per second (about 1 MB each at 600 px) |
| `colormap`, `min_db`, `max_db` | `inferno`, NaN | as for the waterfall |

Each ping fills the angle turned since the previous one, so a turn leaves no gaps; newer pings overwrite older ones. The map is cleared when the range or sample count changes. With no heading yet, the node publishes nothing and warns which topic it is waiting for.

### `sonar_waterfall_node` parameters

Optional since the sweep map replaced it in the layouts: `use_waterfall:=true` on `omniscan450.launch.py`.

| Parameter | Default | Meaning |
|---|---|---|
| `history` | `300` | pings (rows) kept in the image |
| `publish_rate` | `10.0` | images per second. Every ping still gets a row; this only limits bandwidth (about 540 kB per image). |
| `colormap` | `inferno` | any matplotlib colormap |
| `min_db`, `max_db` | NaN | colour scale. NaN = use the scale the sonar reports. |

### `sonoptix_echo_node` parameters

| Parameter | Default | Live? | Meaning |
|---|---|---|---|
| `host`, `api_port`, `rtsp_port` | `192.168.2.42`, `8000`, `8554` | on reconnect | sonar address: REST API and RTSP stream |
| `range_m` | `6.0` | ✅ | 3, 6, 9, 12, 15, 20, 25, 30, 40, 50, 60, 70, 80, 90, 100, 125, 150, 175 or 200 m. The sonar silently changes any other value to 3 m, so the node refuses it. |
| `operation_mode` | `1` | ✅ | `0` AUTO (700 kHz up to 30 m, 400 kHz beyond), `1` HF (700 kHz), `2` LF (400 kHz), `3` LFLR |
| `listen_only` | `false` | no | don't configure the sonar, just publish what it streams |
| `frame_id` | `sonoptix_echo_link` | ✅ | TF frame of the transducer |
| `rtsp_latency_ms` | `50` | on reconnect | RTSP jitter buffer |
| `stall_timeout_s` | `5.0` | on reconnect | reconnect if no frame arrives for this long |

**How it works:**
- **Startup:** the driver enables the sonar, sets the range and mode, and switches the stream type to RTSP. It then decodes the H.264 stream in GStreamer, keeping the luma plane as the intensity matrix. The connection is retried every 2 s.
- **Settings:** it re-reads range and mode every 2 s, so the axes stay right if another client changes them.
- **Shutdown:** it disables the sonar and switches it back to the WebRTC video stream, unless `listen_only` is set.
- **Assumptions:** beam angles assume evenly spaced beams across the sector (120° at 700 kHz, 90° at 400 kHz, from Blue Robotics' spec). `frequency_hz` is inferred from the mode and range, because the API doesn't report it.
- **Requirements:** it runs on the system Python with the same GStreamer packages as the camera node.

### `sonoptix_fan_node` parameters

| Parameter | Default | Meaning |
|---|---|---|
| `image_height` | `400` | pixels from the transducer to the end of the range. The width follows the sector: about 1.7 × the height at 120°, 1.4 × at 90°. |
| `publish_rate` | `10.0` | images per second. This only limits bandwidth. |
| `colormap` | `inferno` | any matplotlib colormap |
| `min_intensity`, `max_intensity` | `0`, `255` | colour scale. Lower `max_intensity` to brighten weak echoes. |

### `sonar3d_node` parameters

| Parameter | Default | Live? | Meaning |
|---|---|---|---|
| `host` | `192.168.2.96` | on reconnect | sonar IP (Romulus's static address) |
| `api_port` | `80` | on reconnect | HTTP integration API port (the mock uses 8002) |
| `udp_mode` | `multicast` | on reconnect | `multicast` (224.0.0.96:4747; other listeners such as the web GUI still receive) or `unicast` (sent to this computer only) |
| `udp_port` | `4747` | on reconnect | local port for unicast |
| `multicast_iface` | *(auto)* | on reconnect | local IP to join the multicast group on; empty = the interface that routes to the sonar |
| `range_min_m`, `range_max_m` | `0.0`, `16.0` | ✅ | distances the sonar reports; the sonar accepts up to 16 m (rated 15 m) |
| `acoustics_mode` | `high-frequency` | ✅ | `high-frequency` (40° × 40°, 20 Hz) or `low-frequency` (90° × 40°, 5 Hz); needs firmware 1.7.0+ |
| `speed_of_sound` | `0.0` | ✅ | m/s; `0` = the sonar calculates it from salinity and temperature |
| `listen_only` | `false` | no | don't configure the sonar, just publish what it sends |
| `frame_id` | `sonar3d_link` | ✅ | TF frame of the transducer |
| `stall_timeout_s` | `5.0` | on reconnect | reconnect, and resend the settings, if no range image arrives for this long |

**How it works:**
- **Startup:** it sets range, speed of sound and mode, switches the UDP output to multicast (or unicast to this computer) and turns the acoustics on, using Water Linked's `wlsonar` client. It receives RIP2 packets, pairs each range image with the strength image of the same shot, and publishes them.
- **Axes:** the sonar reports x forward, y right, z down; the point cloud is converted to ROS axes (x forward, y left, z up).
- **Shutdown:** it always switches the acoustics off, even mid-reconnect, unless `listen_only` is set.
- **Requirements:** `wlsonar` (Water Linked's Python package) from `requirements.txt`; it needs firmware 1.5.1+, and mode changes need 1.7.0+. Point conversion uses numpy, because `wlsonar`'s own helper loops in Python and is too slow at 20 Hz.

### `bluerov_camera_node` parameters

| Parameter | Default | Meaning |
|---|---|---|
| `url` | *(empty)* | RTSP URL. Empty means UDP on `udp_port`. |
| `udp_port` | `5600` | port receiving RTP/H.264 (payload 96) |
| `frame_id` | `camera_link` | TF frame of the camera |
| `publish_video` | `true` | H.264 passthrough on `/camera/video` |
| `publish_jpeg` | `false` | also decode and publish JPEG on `/camera/image_raw/compressed` (launch argument of the same name) |
| `publish_raw` | `false` | also decode and publish uncompressed `/camera/image_raw` |
| `jpeg_quality` | `80` | 1–100 |
| `max_width` | `0` | downscale decoded frames to this width, keeping the aspect ratio. `0` = full resolution. |
| `rtsp_latency_ms` | `50` | RTSP jitter buffer |
| `stall_timeout_s` | `5.0` | restart the stream if no frame arrives for this long |

**Why passthrough:** BlueOS already sends compressed H.264, so the node republishes it untouched and Foxglove decodes it, the same idea as usb_cam passing a camera's MJPEG through. Measured on Romulus at 1080p30: passthrough 5% of a CPU core; decoding plus JPEG re-encoding 68%. The decoder only runs when `publish_jpeg` or `publish_raw` is on. After an error or stall the node restarts the stream every 2 s, so it can start before the robot is reachable. Timestamps are the time each frame arrived on this computer, not the camera's exposure time. Without `foxglove_msgs` installed, it falls back to JPEG with a warning.

### CPU use

Measured on Romulus (all three sensors and mavros), CPU per process as a share of one core:

| Process | Before | Now | What changed |
|---|---|---|---|
| camera | 170% | 5% | H.264 passthrough instead of decoding and re-encoding JPEG |
| sweep map | 99% (only ~5 maps/s) | 43% (10 maps/s) | images built as `array.array` |
| 3D sonar | 79% | 9% | point cloud and images built as `array.array` |
| mavros | 45% | 3% | 3 plugins instead of 56 |
| total | ~470% | ~75% | |

**Rule for new nodes:** fill `uint8[]` message fields (image data, point clouds) with `array.array('B', …)`, never `bytes`. rclpy checks a `bytes` value element by element in Python: 19 ms per camera frame, 164 ms per 1 MB image.

### Shutdown and leftover processes

Every process this project starts stops cleanly, and none is left behind:
- **Ctrl-C** on a launch stops all its processes within about a second. Sonar drivers first tell their sonar to stop transmitting (Omniscan: stop pinging; Sonoptix: transponder off; Sonar 3D-15: acoustics off), unless `listen_only` is set. A second Ctrl-C from the terminal is ignored while that happens.
- **Omniscan detail:** the stop command goes out on the driver's open connection, before it closes. After a connection closes, the real Omniscan takes 1–3 s to accept a new one (measured), so reconnecting just to stop it is only a fallback. The mock accepts instantly, so only the real sonar shows this.
- **If whatever started a process dies** (a crashed launch, a closed terminal, a killed `ros2 run`), the process gets SIGTERM from Linux and goes through the same clean shutdown, including the sonar stop command. Our Python nodes and mocks ask for this themselves (`PR_SET_PDEATHSIG`); `foxglove_bridge` and the camera mock's ffmpeg are started through `setpriv --pdeathsig TERM`.
- **The combined launch checks first** that every package the chosen robot needs is installed, and starts nothing if one is missing.

Tested: launch killed with `kill -9` (all children exited within 3 s); each sonar driver's parent killed (each sonar switched off); on the real Omniscan, Ctrl-C, parent killed and launch SIGTERM each left it silent, driver done in 0.4 s; a 5-minute soak test of all nodes and mocks, including the camera's restart loop with no stream (no growth in memory, threads or open files).

### Mocks

- **Sonar:** synthetic pings with the same binary protocol as the real sonar on port 51200. An HTTP API on port 8000 changes the simulated scene (seabed distance, targets, noise). See [rov_omniscan/omniscan_mock/README.md](rov_omniscan/omniscan_mock/README.md).
  - It also knows the ROV's heading (`PUT /heading`, sent by `mock_heading_teleop`). Its default scene has a seabed all around plus a wall, a rock and a pillar at fixed compass bearings, so turning paints a recognisable sweep map.
  - It reports `device_type=0`, `fw=1.0.0`; the real unit reports `104`, `1.5.6`.
  - Its dB scale is fixed (−45 to 75); the real unit's changes from ping to ping.
- **Multibeam:** mirrors the Sonoptix ECHO's REST API (firmware 1.5.0) on port 8001 and streams synthetic H.264 frames on `rtsp://…:8554/raw` in the same format, sizes and rates as the real unit. `/mock/scene` changes the simulated targets and seabed. See [rov_sonoptix/sonoptix_mock/README.md](rov_sonoptix/sonoptix_mock/README.md).
- **3D sonar:** mirrors the Sonar 3D-15's integration API (firmware 1.7.0) on port 8002 and sends RIP2 shots in the real format (encoded with `wlsonar`), at the real rates and sizes. Its scene (seabed, a wall, two poles, two rocks; `/mock/scene`) is ray-traced per pixel. See [rov_sonar3d/sonar3d_mock/README.md](rov_sonar3d/sonar3d_mock/README.md).
  - Like the real unit, it sends nothing until a client turns the acoustics on and sets the UDP output.
  - With all four mocks running on one laptop, it manages about 13 shots/s instead of 20 (CPU); alone it keeps 20.
  - Its REST port is 8001, not the real sonar's 8000, because the Omniscan mock uses 8000. `sonoptix_echo.launch.py use_mock:=true` points the driver there.
  - Under `ros2 launch` it needs fastapi/uvicorn (from the `.venv`) and GStreamer's RTSP server and x264 encoder (`sudo apt install gir1.2-gst-rtsp-server-1.0 gstreamer1.0-plugins-ugly`). Without them it serves only the REST API, and the driver keeps waiting for frames.
- **Camera:** `ffmpeg` encodes a local source to H.264 and sends it over RTP/UDP to `127.0.0.1:<udp_port>`, the same format BlueOS sends. The node therefore runs exactly the same receive and decode path it uses on the robot.
  - Source: the webcam given by `mock_device` (default `/dev/video0`; list them with `ls /dev/video*`), at 1280×720, 30 fps, so vision code sees real images.
  - If the webcam is already in use by another app (a video call, Cheese…), ffmpeg exits and the camera node reports `no frames`.
