"""
Water Linked Sonar 3D-15 -> ROS 2 -> Foxglove.

Starts the sonar driver, the point cloud/image node and foxglove_bridge; optionally the mock sonar (no hardware
needed) and the Foxglove desktop app. Import config/sonar3d_foxglove_layout.json once in
Foxglove; it remembers it.

Run after `source ~/ros2_ws/src/rov-sensors/env.sh`:

    ros2 launch rov_sonar3d sonar3d.launch.py use_mock:=true                 # no sonar needed
    ros2 launch rov_sonar3d sonar3d.launch.py                                # real sonar (192.168.2.96)
    ros2 launch rov_sonar3d sonar3d.launch.py use_mock:=true acoustics_mode:=low-frequency use_foxglove_app:=true
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

MOCK_API_PORT = '8002'  # the mock's default: the Omniscan and Sonoptix mocks use 8000 and 8001


def generate_launch_description():
    use_mock         = LaunchConfiguration('use_mock')
    host             = LaunchConfiguration('host')
    range_max_m      = LaunchConfiguration('range_max_m')
    acoustics_mode   = LaunchConfiguration('acoustics_mode')
    udp_mode         = LaunchConfiguration('udp_mode')
    use_bridge       = LaunchConfiguration('use_bridge')
    use_foxglove_app = LaunchConfiguration('use_foxglove_app')
    bridge_port      = LaunchConfiguration('bridge_port')

    return LaunchDescription([
        DeclareLaunchArgument('use_mock', default_value='false',
                              description='Start the mock sonar on this machine and connect to it'),
        DeclareLaunchArgument('host', default_value='192.168.2.96',
                              description="Sonar IP: Romulus's static address (ignored when use_mock:=true)"),
        DeclareLaunchArgument('range_max_m', default_value='16.0', description='Farthest distance reported (m, max 16)'),
        DeclareLaunchArgument('acoustics_mode', default_value='high-frequency',
                              description='high-frequency (40° x 40°, 20 Hz) or low-frequency (90° x 40°, 5 Hz)'),
        DeclareLaunchArgument('udp_mode', default_value='multicast', description='multicast or unicast'),
        DeclareLaunchArgument('use_bridge', default_value='true',
                              description='Launch foxglove_bridge (websocket server for Foxglove)'),
        DeclareLaunchArgument('use_foxglove_app', default_value='false',
                              description='Best-effort auto-launch the Foxglove desktop app, pre-connected'),
        DeclareLaunchArgument('bridge_port', default_value='8765', description='foxglove_bridge websocket port'),

        # Mock sonar: HTTP integration API on MOCK_API_PORT; RIP2 over UDP once the driver enables it.
        # The driver retries its connection, so start order doesn't matter.
        # Started directly (not via `ros2 run`, which can leave it running after Ctrl-C).
        Node(
            package='rov_sonar3d',
            executable='sonar3d_mock',
            name='sonar3d_mock',
            arguments=['--host', '127.0.0.1'],
            output='screen',
            condition=IfCondition(use_mock),
        ),

        Node(
            package='rov_sonar3d',
            executable='sonar3d_node',
            name='sonar3d',
            output='screen',
            parameters=[{
                'host': ParameterValue(
                    PythonExpression(["'127.0.0.1' if '", use_mock, "' == 'true' else '", host, "'"]), value_type=str),
                'api_port': ParameterValue(
                    PythonExpression([MOCK_API_PORT, " if '", use_mock, "' == 'true' else 80"]), value_type=int),
                'range_max_m': ParameterValue(range_max_m, value_type=float),
                'acoustics_mode': ParameterValue(acoustics_mode, value_type=str),
                'udp_mode': ParameterValue(udp_mode, value_type=str),
            }],
        ),

        Node(
            package='rov_sonar3d',
            executable='sonar3d_cloud_node',
            name='sonar3d_cloud',
            output='screen',
        ),

        Node(
            package='foxglove_bridge',
            executable='foxglove_bridge',
            # Exit if this launch dies abruptly (e.g. crashes), instead of lingering and
            # holding the port; our Python nodes do the same themselves.
            prefix='setpriv --pdeathsig TERM',
            name='foxglove_bridge',
            output='screen',
            parameters=[{'port': ParameterValue(bridge_port, value_type=int)}],
            condition=IfCondition(use_bridge),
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
