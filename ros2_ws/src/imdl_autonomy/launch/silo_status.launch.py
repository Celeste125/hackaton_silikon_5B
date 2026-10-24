"""Per-silo dispensed weights, derived from the mixer's load cell.

Run it wherever the load cell driver is reachable -- the same machine is
simplest, since the only traffic is one Float32 at ~10 Hz:

    # on the Pi, whichever of the two drivers this robot uses
    ros2 run loadcell_wrapper loadcell_node
    ros2 run mixer_esp_driver esp_driver_node

    # then
    ros2 launch imdl_autonomy silo_status.launch.py
    ros2 topic echo /silo/status

Open dashboard/index.html against a rosbridge on the same ROS graph to see it
as a display rather than as JSON; dashboard/README.md has the commands.

Tare the mixer before a batch, or the first weight the node sees counts as
feed that is already in the bowl:

    ros2 service call /loadcell/tare std_srvs/srv/Trigger
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    silo_status = Node(
        package='imdl_autonomy',
        executable='silo_status',
        name='silo_status',
        output='screen',
        parameters=[{
            'use_sim_time': False,
            'silo_config': LaunchConfiguration('silo_config'),
            'weight_topic': LaunchConfiguration('weight_topic'),
            'gate_cmd_topic': LaunchConfiguration('gate_cmd_topic'),
            'command_topic': LaunchConfiguration('command_topic'),
            'status_topic': LaunchConfiguration('status_topic'),
            'status_hz': LaunchConfiguration('status_hz'),
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'silo_config', default_value='',
            description=(
                "Empty means the installed imdl_autonomy config/silos.yaml. "
                'Point it at a copy in your home directory to retune levels '
                'without rebuilding the workspace.'
            ),
        ),
        DeclareLaunchArgument(
            'weight_topic', default_value='/loadcell/weight',
            description='Total kg in the mixer, from either load cell driver.',
        ),
        DeclareLaunchArgument(
            'gate_cmd_topic', default_value='/silo/gate_cmd',
            description=(
                'JSON gate commands. This node only records them -- it drives '
                'no hardware -- but the commanded opening is what tells it '
                'which silo to credit the next kilogram to.'
            ),
        ),
        DeclareLaunchArgument('command_topic', default_value='/silo/command'),
        DeclareLaunchArgument('status_topic', default_value='/silo/status'),
        DeclareLaunchArgument(
            'status_hz', default_value='5.0',
            description=(
                'The load cell runs at about 10 Hz and the flow estimate is a '
                'slope over 1.5 s, so publishing faster than this only '
                'repeats numbers.'
            ),
        ),
        silo_status,
    ])
