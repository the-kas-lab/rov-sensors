"""
All ROV sensors -> ROS 2 -> one Foxglove bridge.

Includes the sonar launch (rov_omniscan), the multibeam launch (rov_sonoptix), the 3D
sonar launch (rov_sonar3d) and the camera launch (rov_camera) with their own bridges
turned off, then starts a single foxglove_bridge.

`robot` picks the sensor set of each ROV (both have the camera and the Omniscan):
    robot:=remus     + Sonoptix ECHO multibeam   layout: config/remus_foxglove_layout.json
    robot:=romulus   + Water Linked Sonar 3D-15  layout: config/romulus_foxglove_layout.json
use_multibeam / use_sonar3d (auto, true, false) override it; the *_mock switches only
replace a running sensor with its mock. Import each layout once in Foxglove.

mavros (use_mavros, on by default) gives the Omniscan sweep map the ROV's heading and the
dataset recorder the vehicle state. It listens on this computer's port 14551, where BlueOS's
"ROS mavros" endpoint (UDP Client -> 192.168.2.1:14551, added once in BlueOS -> MAVLink
Endpoints) sends its own MAVLink stream, so it runs alongside QGroundControl on 14550.

Run after `source ~/ros2_ws/src/rov-sensors/env.sh`:

    ros2 launch rov_bringup rov.launch.py robot:=remus use_foxglove_app:=true
    ros2 launch rov_bringup rov.launch.py robot:=romulus use_foxglove_app:=true
    ros2 launch rov_bringup rov.launch.py robot:=romulus use_omniscan_mock:=true use_sonar3d_mock:=true use_camera_mock:=true  # no robot
    ros2 launch rov_bringup rov.launch.py use_camera_mock:=true                   # real sonar, laptop webcam as camera
    ros2 launch rov_bringup rov.launch.py camera_url:=rtsp://192.168.2.2:8554/<name> use_foxglove_app:=true
    ros2 launch rov_bringup rov.launch.py use_camera:=false                       # sonar only
"""
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def check_packages(context):
    """Stop before starting anything if a package this robot needs isn't installed.

    Otherwise the launch would start the first sensors, then crash on the missing one and
    leave the started ones running. Typical cause: a terminal set up before a package was
    first built.
    """
    cfg = context.launch_configurations
    robot = cfg['robot']

    def wanted(switch, robot_with_it):
        return cfg[switch] == 'true' or (cfg[switch] == 'auto' and robot == robot_with_it)

    needed = ['foxglove_bridge']
    needed += ['mavros'] if cfg['use_mavros'] == 'true' else []
    needed += ['rov_omniscan'] if cfg['use_sonar'] == 'true' else []
    needed += ['rov_sonoptix'] if wanted('use_multibeam', 'remus') else []
    needed += ['rov_sonar3d'] if wanted('use_sonar3d', 'romulus') else []
    needed += ['rov_camera'] if cfg['use_camera'] == 'true' else []
    missing = []
    for pkg in needed:
        try:
            get_package_share_directory(pkg)
        except PackageNotFoundError:
            missing.append(pkg)
    if missing:
        raise RuntimeError(f'package(s) {", ".join(missing)} not found, so nothing was started. Run '
                           '`source ~/ros2_ws/src/rov-sensors/env.sh` again in this terminal (it may predate '
                           'the last build), or build them: colcon build --symlink-install')
    return []


def generate_launch_description():
    robot            = LaunchConfiguration('robot')
    use_omniscan_mock = LaunchConfiguration('use_omniscan_mock')
    use_multibeam_mock = LaunchConfiguration('use_multibeam_mock')
    use_sonar3d_mock = LaunchConfiguration('use_sonar3d_mock')
    use_camera_mock  = LaunchConfiguration('use_camera_mock')
    camera_mock_device = LaunchConfiguration('camera_mock_device')
    use_sonar        = LaunchConfiguration('use_sonar')
    use_camera       = LaunchConfiguration('use_camera')
    use_multibeam    = LaunchConfiguration('use_multibeam')
    use_sonar3d      = LaunchConfiguration('use_sonar3d')
    sonar_host       = LaunchConfiguration('sonar_host')
    multibeam_host   = LaunchConfiguration('multibeam_host')
    sonar3d_host     = LaunchConfiguration('sonar3d_host')
    camera_url       = LaunchConfiguration('camera_url')
    camera_udp_port  = LaunchConfiguration('camera_udp_port')
    use_foxglove_app = LaunchConfiguration('use_foxglove_app')
    bridge_port      = LaunchConfiguration('bridge_port')
    use_mavros       = LaunchConfiguration('use_mavros')
    mavros_fcu_url   = LaunchConfiguration('mavros_fcu_url')

    return LaunchDescription([
        DeclareLaunchArgument('robot', default_value='remus', choices=['remus', 'romulus'],
                              description='Which ROV: remus (Sonoptix ECHO multibeam) or romulus (Water Linked '
                                          'Sonar 3D-15); both have the camera and the Omniscan'),
        DeclareLaunchArgument('use_omniscan_mock', default_value='false',
                              description='Run the mock Omniscan sonar on this machine instead of the real one'),
        DeclareLaunchArgument('use_multibeam_mock', default_value='false',
                              description='Run the mock Sonoptix ECHO multibeam on this machine instead of the real one'),
        DeclareLaunchArgument('use_sonar3d_mock', default_value='false',
                              description='Run the mock Water Linked Sonar 3D-15 on this machine instead of the real one'),
        DeclareLaunchArgument('use_camera_mock', default_value='false',
                              description='Stream a local webcam (camera_mock_device) instead of the robot camera'),
        DeclareLaunchArgument('camera_mock_device', default_value='/dev/video0',
                              description='Webcam used as the camera mock (when use_camera_mock:=true)'),
        DeclareLaunchArgument('use_sonar', default_value='true', description='Start the sonar'),
        DeclareLaunchArgument('use_camera', default_value='true', description='Start the camera'),
        DeclareLaunchArgument('use_multibeam', default_value='auto', choices=['auto', 'true', 'false'],
                              description='Start the Sonoptix ECHO multibeam; auto = if robot has it (robot:=remus)'),
        DeclareLaunchArgument('use_sonar3d', default_value='auto', choices=['auto', 'true', 'false'],
                              description='Start the Water Linked Sonar 3D-15; '
                                          'auto = if robot has it (robot:=romulus)'),
        DeclareLaunchArgument('sonar_host', default_value='192.168.2.92', description='Sonar IP'),
        DeclareLaunchArgument('multibeam_host', default_value='192.168.2.42', description='Multibeam IP'),
        DeclareLaunchArgument('sonar3d_host', default_value='192.168.2.96',
                              description="Sonar 3D-15 IP (Romulus's static address)"),
        DeclareLaunchArgument('camera_url', default_value='',
                              description='RTSP URL from BlueOS > Video Streams; empty = UDP on camera_udp_port'),
        DeclareLaunchArgument('camera_udp_port', default_value='5600',
                              description='Port receiving the BlueOS RTP/H.264 stream (when camera_url is empty)'),
        DeclareLaunchArgument('use_foxglove_app', default_value='false',
                              description='Best-effort auto-launch the Foxglove desktop app, pre-connected'),
        DeclareLaunchArgument('bridge_port', default_value='8765', description='foxglove_bridge websocket port'),
        DeclareLaunchArgument('use_mavros', default_value='true',
                              description='Start mavros for the ROV heading (sweep map) and vehicle state (recording)'),
        # Own port, fed by a dedicated BlueOS endpoint ("ROS mavros": UDP Client -> 192.168.2.1:14551).
        # Not this computer's 14550: that port is QGroundControl's, and sharing it starved mavros
        # (pool test 2026-10-30: no vehicle data recorded while QGC was flying the ROV).
        # Without the endpoint: mavros_fcu_url:=udp://:14551@192.168.2.2:14550 (BlueOS's server port).
        DeclareLaunchArgument('mavros_fcu_url', default_value='udp://0.0.0.0:14551@',
                              description="ArduSub's MAVLink: listen on 14551 for BlueOS's \"ROS mavros\" endpoint"),

        # Each sensor's launch is included in its own scope: launch arguments are otherwise
        # shared, so e.g. the sonar's range_m default (10) would also reach the multibeam,
        # which doesn't accept 10 m.
        OpaqueFunction(function=check_packages),  # before any sensor starts

        # mavros, as its node.launch starts it, but with only the plugins we use (heading),
        # and set to exit with this launch like everything else here.
        Node(
            package='mavros',
            executable='mavros_node',
            namespace='mavros',
            output='screen',
            prefix='setpriv --pdeathsig TERM',
            parameters=[
                {'fcu_url': ParameterValue(mavros_fcu_url, value_type=str), 'gcs_url': '',
                 'tgt_system': 1, 'tgt_component': 1, 'fcu_protocol': 'v2.0'},
                PathJoinSubstitution([FindPackageShare('rov_bringup'), 'config', 'mavros_pluginlists.yaml']),
                PathJoinSubstitution([FindPackageShare('mavros'), 'launch', 'apm_config.yaml']),
            ],
            condition=IfCondition(use_mavros),
        ),

        GroupAction(scoped=True, condition=IfCondition(use_sonar), actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([FindPackageShare('rov_omniscan'), 'launch', 'omniscan450.launch.py'])),
                launch_arguments={'use_mock': use_omniscan_mock, 'host': sonar_host,
                                  'use_bridge': 'false', 'use_foxglove_app': 'false'}.items(),
            ),
        ]),

        GroupAction(scoped=True, condition=IfCondition(PythonExpression(
                ["'", use_multibeam, "' == 'true' or ('", use_multibeam, "' == 'auto' and '", robot, "' == 'remus')"])), actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([FindPackageShare('rov_sonoptix'), 'launch', 'sonoptix_echo.launch.py'])),
                launch_arguments={'use_mock': use_multibeam_mock, 'host': multibeam_host,
                                  'use_bridge': 'false', 'use_foxglove_app': 'false'}.items(),
            ),
        ]),

        GroupAction(scoped=True, condition=IfCondition(PythonExpression(
                ["'", use_sonar3d, "' == 'true' or ('", use_sonar3d, "' == 'auto' and '", robot, "' == 'romulus')"])), actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([FindPackageShare('rov_sonar3d'), 'launch', 'sonar3d.launch.py'])),
                launch_arguments={'use_mock': use_sonar3d_mock, 'host': sonar3d_host,
                                  'use_bridge': 'false', 'use_foxglove_app': 'false'}.items(),
            ),
        ]),

        GroupAction(scoped=True, condition=IfCondition(use_camera), actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([FindPackageShare('rov_camera'), 'launch', 'camera.launch.py'])),
                launch_arguments={'use_mock': use_camera_mock, 'mock_device': camera_mock_device,
                                  'url': camera_url, 'udp_port': camera_udp_port,
                                  'use_bridge': 'false'}.items(),
            ),
        ]),

        Node(
            package='foxglove_bridge',
            executable='foxglove_bridge',
            # Exit if this launch dies abruptly (e.g. crashes), instead of lingering and
            # holding the port; our Python nodes do the same themselves.
            prefix='setpriv --pdeathsig TERM',
            name='foxglove_bridge',
            output='screen',
            parameters=[{'port': ParameterValue(bridge_port, value_type=int)}],
        ),

        ExecuteProcess(
            # env -u: terminals inside VS Code export ELECTRON_RUN_AS_NODE=1, which makes the
            # Foxglove (Electron) binary start as plain Node and reject its own flags.
            cmd=['env', '-u', 'ELECTRON_RUN_AS_NODE', 'foxglove-studio', '--no-sandbox', [
                'foxglove://open?ds=foxglove-websocket&ds.url=ws://localhost:', bridge_port, '/'
            ]],
            output='screen',
            condition=IfCondition(use_foxglove_app),
        ),
    ])
