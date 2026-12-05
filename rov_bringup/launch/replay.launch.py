"""
Replay a recorded session in Foxglove, looking like the live one.

Plays a bag recorded with record_bag.sh and starts the nodes that draw the display topics
from the raw data (the Omniscan sweep map, the multibeam fan, the 3D sonar point cloud and
images) plus foxglove_bridge. No sensor drivers run. Use the robot's usual layout
(remus_foxglove_layout.json or romulus_foxglove_layout.json).

Run after `source ~/ros2_ws/src/rov-sensors/env.sh`:

    ros2 launch rov_bringup replay.launch.py bag:=/path/to/<session>/bag
    ros2 launch rov_bringup replay.launch.py bag:=<session>/bag rate:=0.5 loop:=true use_foxglove_app:=true
    ros2 launch rov_bringup replay.launch.py bag:=<session>/bag start_offset:=120   # start 2 min in

To scrub back and forth instead, open the bag's .mcap files directly in Foxglove (no ROS
needed); that shows the raw topics only, not the drawn ones.

A bag recorded with --viz already holds the display topics: use regenerate:=false, or
both copies are published.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def bag_play(context):
    cfg = context.launch_configurations
    cmd = ['ros2', 'bag', 'play', cfg['bag'], '--rate', cfg['rate'], '--start-offset', cfg['start_offset']]
    if cfg['loop'] == 'true':
        cmd.append('--loop')
    return [ExecuteProcess(cmd=cmd, output='screen', name='bag_play')]


def generate_launch_description():
    regenerate       = LaunchConfiguration('regenerate')
    use_foxglove_app = LaunchConfiguration('use_foxglove_app')
    bridge_port      = LaunchConfiguration('bridge_port')

    return LaunchDescription([
        DeclareLaunchArgument('bag', description='The bag folder: <session>/bag'),
        DeclareLaunchArgument('rate', default_value='1.0', description='Playback speed (1.0 = real time)'),
        DeclareLaunchArgument('loop', default_value='false', description='Start over at the end'),
        DeclareLaunchArgument('start_offset', default_value='0.0', description='Seconds into the bag to start at'),
        DeclareLaunchArgument('regenerate', default_value='true',
                              description='Draw the sweep map, fan and point cloud from the raw data '
                                          '(false for bags recorded with --viz)'),
        DeclareLaunchArgument('use_foxglove_app', default_value='false',
                              description='Best-effort auto-launch the Foxglove desktop app, pre-connected'),
        DeclareLaunchArgument('bridge_port', default_value='8765', description='foxglove_bridge websocket port'),

        OpaqueFunction(function=bag_play),

        # The same display nodes as the live launches. Topics a bag doesn't have (e.g. the
        # other ROV's sonar) just leave their node idle.
        Node(package='rov_omniscan', executable='sonar_sweep_node', name='sonar_sweep',
             output='screen', condition=IfCondition(regenerate)),
        Node(package='rov_sonoptix', executable='sonoptix_fan_node', name='sonoptix_fan',
             output='screen', condition=IfCondition(regenerate)),
        Node(package='rov_sonar3d', executable='sonar3d_cloud_node', name='sonar3d_cloud',
             output='screen', condition=IfCondition(regenerate)),

        Node(
            package='foxglove_bridge',
            executable='foxglove_bridge',
            prefix='setpriv --pdeathsig TERM',   # exit with this launch even if it crashes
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
