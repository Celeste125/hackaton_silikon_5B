"""Bring up the fake robot, and optionally rosbridge in front of it.

    ros2 launch imdl_fake_robot fake_stack.launch.py

That alone gives a ROS graph. For the web pages you also need rosbridge,
which is a separate apt package and is off by default so this launch file
does not fail on a machine that has not installed it:

    sudo apt install ros-humble-rosbridge-suite
    ros2 launch imdl_fake_robot fake_stack.launch.py rosbridge:=true

Then open ``dashboard/rviz.html`` (or ``dashboard/index.html``) with no
arguments -- both default to ``ws://localhost:9090``.

The parameter files are the real ones out of this workspace, so the
parameters the fake serves are the parameters the real run is launched with.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    nav2_params = PathJoinSubstitution([
        FindPackageShare('imdl_autonomy'), 'config', 'nav2_params.yaml'])
    slam_params = PathJoinSubstitution([
        FindPackageShare('slam'), 'config', 'slam_toolbox_params.yaml'])
    silos = PathJoinSubstitution([
        FindPackageShare('imdl_autonomy'), 'config', 'silos.yaml'])

    return LaunchDescription([
        DeclareLaunchArgument(
            'robot_namespace', default_value='Team2',
            description='Namespace the Create 3 topics are published under.'),
        DeclareLaunchArgument(
            'nav2_params_file', default_value=nav2_params,
            description='Parameter file the fake Nav2 servers hold.'),
        DeclareLaunchArgument(
            'slam_params_file', default_value=slam_params,
            description='Parameter file the fake slam_toolbox holds.'),
        DeclareLaunchArgument(
            'silos_file', default_value=silos,
            description='Silo installation the fake batch works through.'),
        DeclareLaunchArgument(
            'seed', default_value='7',
            description='Load-cell noise seed: the same seed is the same run.'),
        DeclareLaunchArgument(
            'rosbridge', default_value='false', choices=['true', 'false'],
            description='Also start rosbridge_server on port 9090, for the '
                        'browser pages. Needs ros-humble-rosbridge-suite.'),
        DeclareLaunchArgument(
            'param_snapshot', default_value='true', choices=['true', 'false'],
            description='Publish every node\'s parameters on '
                        '/param_snapshot, which is how the RViz page reads '
                        'them. Works against the real robot too.'),

        Node(
            package='imdl_fake_robot',
            executable='fake_stack',
            name='imdl_fake_robot',
            output='screen',
            parameters=[{
                'robot_namespace': LaunchConfiguration('robot_namespace'),
                'nav2_params_file': LaunchConfiguration('nav2_params_file'),
                'slam_params_file': LaunchConfiguration('slam_params_file'),
                'silos_file': LaunchConfiguration('silos_file'),
                'seed': LaunchConfiguration('seed'),
            }],
        ),

        Node(
            package='imdl_fake_robot',
            executable='param_snapshot',
            name='param_snapshot',
            output='screen',
            condition=IfCondition(LaunchConfiguration('param_snapshot')),
            # Five seconds is slow enough to cost nothing and fast enough
            # that a node started after the page connects shows up while
            # somebody is still looking at it.
            parameters=[{'period_s': 5.0}],
        ),

        GroupAction(
            condition=IfCondition(LaunchConfiguration('rosbridge')),
            actions=[
                Node(
                    package='rosbridge_server',
                    executable='rosbridge_websocket',
                    name='rosbridge_websocket',
                    output='screen',
                    parameters=[{'port': 9090}],
                ),
                # rosapi is what roslibjs's getTopics()/getNodes() call. The
                # pages degrade without it, but the topic panel goes blank.
                Node(
                    package='rosapi',
                    executable='rosapi_node',
                    name='rosapi',
                    output='screen',
                ),
            ],
        ),
    ])
