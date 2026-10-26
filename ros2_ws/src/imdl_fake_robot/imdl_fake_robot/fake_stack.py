#!/usr/bin/env python3
"""A whole fake robot in one process.

Run this and the ROS graph looks like a real feed run: the Create 3's
``/Team2/*`` topics, the lidar, the Nav2 servers with their real parameters,
slam_toolbox with its real parameters, the Pi's three valves, the ESP32's
load cell and mixer motors, and the silo tracker on top of them. Nothing is
plugged in and nothing needs to be.

    ros2 launch imdl_fake_robot fake_stack.launch.py

Why a fake and not the Gazebo simulation: the simulation in
``imdl_simulation`` runs the real Nav2 and the real SLAM, which is the right
thing when you are testing autonomy and the wrong thing when you are
developing a web page. This process starts in under a second on a laptop with
no GPU, drives a believable batch end to end in about two minutes, and
publishes the valve and load-cell topics that no simulation of a Create 3
knows about.

**Every number this publishes is invented.** The one thing it must never do
is look like a real run to a consumer that did not ask for a fake, so
``/silo/status`` carries ``provenance.source`` naming this package, and the
RViz page renders that into the banner across the top.

Node names, topic names and message types are the real ones; the node
*behaviour* is not. Nav2's servers here hold their parameters and publish
their outputs, and do no planning -- the plan comes from an A* over the fake
arena in ``arena.py``. Ask this stack to do something Nav2 does and it will
not do it.
"""

from __future__ import annotations

import json
import math
import os
import random

import rclpy
from geometry_msgs.msg import (
    PoseStamped, PoseWithCovarianceStamped, Quaternion, TransformStamped,
    Twist, Vector3,
)
from lifecycle_msgs.msg import State, Transition, TransitionEvent
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy,
)
from sensor_msgs.msg import BatteryState, Imu, LaserScan
from std_msgs.msg import (
    Bool, Float32, Float32MultiArray, Int32MultiArray, String,
)
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import Marker, MarkerArray

from .arena import (
    LASER_BEAMS, LASER_MAX_RANGE, LASER_MIN_RANGE, cost_to_occupancy,
    feed_arena,
)
from .mission import DEFAULT_VALVES, FALLBACK_SILOS, build_mission
from .params import declarable, load_param_file, split_node_name

#: The Create 3 message package is an apt install (it is in
#: docker/Dockerfile). Without it the /Team2 half is skipped and everything
#: else still comes up, because the valve and load-cell work this fake exists
#: for does not need it.
try:
    from irobot_create_msgs.msg import (
        AudioNoteVector, DockStatus, HazardDetectionVector, InterfaceButtons,
        IrIntensity, IrIntensityVector, IrOpcode, KidnapStatus, LightringLeds,
        Mouse, SlipStatus, StopStatus, WheelStatus, WheelTicks, WheelVels,
    )
    HAVE_CREATE_MSGS = True
except ImportError:  # pragma: no cover - depends on what is installed
    HAVE_CREATE_MSGS = False


#: Latched, for things a subscriber joining late still needs: the map, the
#: costmaps, the static transforms.
LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     history=HistoryPolicy.KEEP_LAST)

#: What the real base and the real lidar use. Best effort means a late or
#: slow subscriber drops frames instead of building a queue, which is right
#: for a sensor and is also what real_create3.rviz asks for.
SENSOR = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
                    durability=DurabilityPolicy.VOLATILE,
                    history=HistoryPolicy.KEEP_LAST)

#: The rate the whole fake advances at, and the rates things publish at.
CONTROL_HZ = 20.0
SCAN_HZ = 10.0
STATUS_HZ = 5.0
BASE_HZ = 10.0
SLOW_HZ = 1.0


def fill(msg, **fields):
    """Set the fields a message actually has; ignore the rest.

    ``irobot_create_msgs`` field names move a little between distributions,
    and a fake that refuses to start because one field was renamed is worse
    than one that publishes that message with a default in it. The names that
    did not land are not silently lost -- the caller logs them once.
    """
    missing = []
    for name, value in fields.items():
        if not hasattr(msg, name):
            missing.append(name)
            continue
        try:
            setattr(msg, name, value)
        except (AssertionError, TypeError):
            missing.append(name)
    if missing:
        fill.unset.update(f'{type(msg).__name__}.{n}' for n in missing)
    return msg


fill.unset = set()


def yaw_to_quaternion(yaw: float) -> Quaternion:
    return Quaternion(x=0.0, y=0.0, z=math.sin(yaw / 2.0),
                      w=math.cos(yaw / 2.0))


# ---------------------------------------------------------------------------
# Parameter hosts: the nodes whose only job on a fake is to hold the real
# configuration, so `ros2 param get /planner_server GridBased.plugin` answers.
# ---------------------------------------------------------------------------

class ParamHost(Node):
    """A node carrying a real node's name and a real node's parameters."""

    #: Never taken from the file. ``nav2_params.yaml`` sets it true for the
    #: Gazebo simulation, and a node that believes it is on simulated time
    #: waits for a ``/clock`` nobody here publishes -- every timer on it
    #: would stop, which is a strange way for a fake to fail. rclpy declares
    #: it on every node anyway, so the page still sees it; it sees the false
    #: this process is actually running on.
    FORCED = ('use_sim_time',)

    def __init__(self, qualified_name: str, values: dict):
        namespace, name = split_node_name(qualified_name)
        super().__init__(name, namespace=namespace)
        self.skipped: list[str] = []
        self.forced: list[str] = []
        self.undeclarable: list[str] = []
        descriptor = ParameterDescriptor(
            description='imdl_fake_robot: value from the launched parameter '
                        'file')
        for key, value in sorted(values.items()):
            if key in self.FORCED:
                self.forced.append(key)
                continue
            if not declarable(value):
                # An empty list or a null has no type for rclpy to infer. It
                # is declared as the JSON ROS would have been given, so the
                # parameter still exists and the page can show that it was
                # set to nothing, rather than the parameter vanishing.
                self.skipped.append(key)
                value = json.dumps(value)
            try:
                self.declare_parameter(key, value, descriptor)
            except Exception as exc:  # noqa: BLE001 - one bad value, not a crash
                # A parameter file is data, and a fake that dies on one line
                # of it is a fake nobody can use to look at the other 600.
                self.undeclarable.append(f'{key} ({type(exc).__name__})')

    def report(self, logger) -> None:
        label = self.get_fully_qualified_name()
        if self.skipped:
            logger.info(f'{label}: {len(self.skipped)} parameter(s) have no '
                        'inferable type and are held as JSON strings: '
                        + ', '.join(self.skipped))
        if self.forced:
            logger.info(f'{label}: {", ".join(self.forced)} comes from this '
                        'process, not from the parameter file')
        if self.undeclarable:
            logger.warn(f'{label}: could not declare '
                        + ', '.join(self.undeclarable))


# ---------------------------------------------------------------------------
# The Create 3 base
# ---------------------------------------------------------------------------

class RobotStateNode(Node):
    """``/Team2/robot_state``: the base's own sensing and status topics."""

    def __init__(self, mission, namespace: str):
        super().__init__('robot_state', namespace=namespace)
        self.mission = mission
        self.transition = self.create_publisher(
            TransitionEvent, 'robot_state/transition_event', LATCHED)
        self.battery = self.create_publisher(
            BatteryState, 'battery_state', SENSOR)
        self.imu = self.create_publisher(Imu, 'imu', SENSOR)

        self.create_pubs = {}
        if HAVE_CREATE_MSGS:
            for topic, kind in (
                    ('dock_status', DockStatus),
                    ('kidnap_status', KidnapStatus),
                    ('slip_status', SlipStatus),
                    ('stop_status', StopStatus),
                    ('wheel_status', WheelStatus),
                    ('wheel_ticks', WheelTicks),
                    ('wheel_vels', WheelVels),
                    ('mouse', Mouse),
                    ('interface_buttons', InterfaceButtons),
                    ('hazard_detection', HazardDetectionVector),
                    ('ir_intensity', IrIntensityVector),
                    ('cliff_intensity', IrIntensityVector),
                    ('ir_opcode', IrOpcode),
            ):
                self.create_pubs[topic] = self.create_publisher(
                    kind, topic, SENSOR)

        self.create_timer(1.0 / BASE_HZ, self.publish_base)
        self.create_timer(1.0 / SLOW_HZ, self.publish_slow)
        announce_activation(self, self.transition, 'robot_state')

    # The base's 'is anything wrong' topics are published at 1 Hz rather than
    # with the sensors: they almost never change, and a page that polls them
    # at 62 Hz like the real base does only burns websocket bandwidth.
    def publish_slow(self):
        now = self.get_clock().now().to_msg()
        battery = BatteryState()
        battery.header.stamp = now
        battery.header.frame_id = 'base_link'
        battery.percentage = float(self.mission.battery_pct)
        battery.voltage = 12.0 + 2.6 * self.mission.battery_pct
        battery.current = -2.1 if abs(self.mission.v) > 0.01 else -0.6
        battery.charge = 3.4 * self.mission.battery_pct
        battery.capacity = 3.4
        battery.design_capacity = 3.4
        battery.temperature = 27.5
        battery.present = True
        battery.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
        self.battery.publish(battery)

        if not HAVE_CREATE_MSGS:
            return
        self._pub('dock_status', fill(DockStatus(), dock_visible=False,
                                      is_docked=False))
        self._pub('kidnap_status', fill(KidnapStatus(), is_kidnapped=False))
        self._pub('slip_status', fill(SlipStatus(), is_slipping=False))
        self._pub('stop_status', fill(
            StopStatus(), is_stopped=abs(self.mission.v) < 0.005))
        self._pub('interface_buttons', InterfaceButtons())
        self._pub('ir_opcode', fill(IrOpcode(), opcode=0, sensor=0))

    def _pub(self, topic: str, msg):
        publisher = self.create_pubs.get(topic)
        if publisher is None:
            return
        if hasattr(msg, 'header'):
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'base_link'
        publisher.publish(msg)

    def publish_base(self):
        mission = self.mission
        imu = Imu()
        imu.header.stamp = self.get_clock().now().to_msg()
        imu.header.frame_id = 'imu_link'
        imu.orientation = yaw_to_quaternion(mission.yaw)
        imu.angular_velocity = Vector3(x=0.0, y=0.0, z=float(mission.w))
        # A flat floor: the only real acceleration is gravity on z, plus
        # whatever the base is doing forwards.
        imu.linear_acceleration = Vector3(x=float(mission.v), y=0.0, z=9.81)
        self.imu.publish(imu)

        if not HAVE_CREATE_MSGS:
            return
        self._pub('wheel_ticks', fill(WheelTicks(),
                                      ticks_left=int(mission.left_ticks),
                                      ticks_right=int(mission.right_ticks)))
        left = mission.v - mission.w * 0.1175
        right = mission.v + mission.w * 0.1175
        self._pub('wheel_vels', fill(WheelVels(),
                                     velocity_left=float(left),
                                     velocity_right=float(right)))
        self._pub('wheel_status', fill(
            WheelStatus(),
            current_ma_left=int(320 + 900 * abs(left)),
            current_ma_right=int(320 + 900 * abs(right)),
            pwm_left=int(left * 200), pwm_right=int(right * 200),
            wheels_enabled=True))
        self._pub('mouse', fill(Mouse(),
                                integrated_x=float(mission.x),
                                integrated_y=float(mission.y)))
        self._pub('hazard_detection', self._hazards())
        self._pub('ir_intensity', self._ir_vector(7, 0.0))
        self._pub('cliff_intensity', self._ir_vector(4, 1.6))

    def _hazards(self):
        """Nothing is wrong, and the vector says so by being empty.

        A fake that invented a bump would be read by the state machine as a
        real one. If you want to rehearse a hazard, publish it yourself on
        the topic -- that is a test, not the default run.
        """
        return HazardDetectionVector()

    def _ir_vector(self, count: int, floor_distance_m: float):
        """Create 3 IR readings, strongest where the arena is closest.

        The seven side IR sensors read higher the nearer a wall is; the four
        cliff sensors read the floor, which never moves. Both are derived
        from the arena rather than from a random number, so driving at a wall
        on the page makes the numbers climb.
        """
        vector = IrIntensityVector()
        readings = []
        for index in range(count):
            if floor_distance_m > 0:
                value = 2100 + int(40 * math.sin(self.mission.elapsed + index))
            else:
                angle = self.mission.yaw - 0.9 + 0.3 * index
                distance = self.mission.arena.cast(
                    self.mission.x, self.mission.y, angle, max_range=0.6)
                value = 0 if not math.isfinite(distance) else int(
                    3000 * max(0.0, 1.0 - distance / 0.6) ** 2)
            reading = IrIntensity()
            reading.header.stamp = self.get_clock().now().to_msg()
            reading.header.frame_id = f'ir_intensity_{index}'
            fill(reading, value=value)
            readings.append(reading)
        fill(vector, readings=readings)
        return vector


class MotionControlNode(Node):
    """``/Team2/motion_control``: odometry out, velocity and effects in."""

    def __init__(self, mission, namespace: str):
        super().__init__('motion_control', namespace=namespace)
        self.mission = mission
        self.odom = self.create_publisher(Odometry, 'odom', SENSOR)
        self.tf = self.create_publisher(TFMessage, 'tf', SENSOR)
        self.create_subscription(Twist, 'cmd_vel', self.on_cmd_vel, 10)
        self.last_command = ''
        if HAVE_CREATE_MSGS:
            self.create_subscription(
                AudioNoteVector, 'cmd_audio', self.on_audio, 10)
            self.create_subscription(
                LightringLeds, 'cmd_lightring', self.on_lightring, 10)
        self.create_timer(1.0 / BASE_HZ, self.publish_odom)

    def on_cmd_vel(self, msg: Twist):
        self.mission.command_velocity(msg.linear.x, msg.angular.z)
        if msg.linear.x == 0.0 and msg.angular.z == 0.0:
            self.get_logger().warn(
                'zero Twist on cmd_vel: stopping, closing every outlet and '
                'dropping the batch, the way the real E-stop path does')

    def on_audio(self, msg):
        count = len(getattr(msg, 'notes', []) or [])
        self.last_command = f'{count} audio note(s)'
        self.get_logger().info(f'cmd_audio: {self.last_command}')

    def on_lightring(self, msg):
        override = bool(getattr(msg, 'override_system', False))
        self.last_command = f'lightring override={override}'
        self.get_logger().info(f'cmd_lightring: {self.last_command}')

    def publish_odom(self):
        mission = self.mission
        now = self.get_clock().now().to_msg()
        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = float(mission.x)
        odom.pose.pose.position.y = float(mission.y)
        odom.pose.pose.orientation = yaw_to_quaternion(mission.yaw)
        odom.twist.twist.linear.x = float(mission.v)
        odom.twist.twist.angular.z = float(mission.w)
        self.odom.publish(odom)

        # The fake does not drift, so odom and map agree and the map->odom
        # transform AMCL publishes is identity. Say that out loud rather than
        # leaving somebody to wonder why the two never disagree.
        transform = TransformStamped()
        transform.header.stamp = now
        transform.header.frame_id = 'odom'
        transform.child_frame_id = 'base_link'
        transform.transform.translation.x = float(mission.x)
        transform.transform.translation.y = float(mission.y)
        transform.transform.rotation = yaw_to_quaternion(mission.yaw)
        self.tf.publish(TFMessage(transforms=[transform]))


class StaticTransformNode(Node):
    """``/Team2/static_transform``: the base's fixed frames, published once."""

    def __init__(self, namespace: str):
        super().__init__('static_transform', namespace=namespace)
        self.tf_static = self.create_publisher(
            TFMessage, 'tf_static', LATCHED)
        # The same transforms on the global topic, which is what
        # imdl_simulation's static_tf_relay does on a real run: a consumer
        # outside the robot's namespace needs one complete tree on /tf_static.
        self.global_tf_static = self.create_publisher(
            TFMessage, '/tf_static', LATCHED)
        self.transition = self.create_publisher(
            TransitionEvent, 'static_transform/transition_event', LATCHED)
        # The camera pose is the one scripts/imdl_tmux.sh publishes, so a
        # consumer that has the real tree and a consumer that has this one
        # see the camera in the same place.
        static = TFMessage(transforms=[
            self._static('base_link', 'base_footprint', 0.0, 0.0, 0.0),
            self._static('base_link', 'imu_link', 0.05, 0.0, 0.06),
            self._static('base_link', 'mouse_link', -0.02, 0.0, 0.01),
            self._static('base_link', 'camera_link', 0.08, 0.0, 0.35),
        ])
        self.tf_static.publish(static)
        self.global_tf_static.publish(static)
        announce_activation(self, self.transition, 'static_transform')

    def _static(self, parent, child, x, y, z):
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = parent
        transform.child_frame_id = child
        transform.transform.translation.x = x
        transform.transform.translation.y = y
        transform.transform.translation.z = z
        transform.transform.rotation.w = 1.0
        return transform


class MobilityMonitorNode(Node):
    """``/Team2/mobility_monitor``: a lifecycle node with nothing to monitor."""

    def __init__(self, namespace: str):
        super().__init__('mobility_monitor', namespace=namespace)
        self.transition = self.create_publisher(
            TransitionEvent, 'mobility_monitor/transition_event', LATCHED)
        announce_activation(self, self.transition, 'mobility_monitor')


def announce_activation(node: Node, publisher, label: str) -> None:
    """Publish the unconfigured -> active transition, latched.

    The real base's lifecycle nodes come up and stay up, and the only thing
    on ``*/transition_event`` is that one event. Latching it is what lets a
    page that connects later still see that the node is active, which is the
    only reason the topic is interesting to a dashboard at all.
    """
    event = TransitionEvent()
    event.timestamp = node.get_clock().now().nanoseconds
    event.transition = Transition(id=Transition.TRANSITION_ACTIVATE,
                                  label='activate')
    event.start_state = State(id=State.PRIMARY_STATE_INACTIVE,
                              label='inactive')
    event.goal_state = State(id=State.PRIMARY_STATE_ACTIVE, label='active')
    publisher.publish(event)
    node.get_logger().info(f'{label} is active (fake)')


# ---------------------------------------------------------------------------
# The lidar
# ---------------------------------------------------------------------------

class LidarNode(Node):
    """``/sllidar_node``: ``/scan_raw``, cast against the fake arena."""

    def __init__(self, mission):
        super().__init__('sllidar_node')
        self.mission = mission
        self.declare_parameter('channel_type', 'serial')
        self.declare_parameter('serial_port', '/dev/ttyUSB0')
        self.declare_parameter('serial_baudrate', 460800)
        self.declare_parameter('frame_id', 'base_link')
        self.declare_parameter('angle_compensate', True)
        self.publisher = self.create_publisher(LaserScan, 'scan_raw', SENSOR)
        self.create_timer(1.0 / SCAN_HZ, self.publish_scan)

    def publish_scan(self):
        mission = self.mission
        ranges = mission.arena.scan_from(mission.x, mission.y, mission.yaw)
        scan = LaserScan()
        scan.header.stamp = self.get_clock().now().to_msg()
        scan.header.frame_id = str(
            self.get_parameter('frame_id').value)
        scan.angle_min = -math.pi
        scan.angle_max = math.pi
        scan.angle_increment = 2 * math.pi / LASER_BEAMS
        scan.time_increment = (1.0 / SCAN_HZ) / LASER_BEAMS
        scan.scan_time = 1.0 / SCAN_HZ
        scan.range_min = LASER_MIN_RANGE
        scan.range_max = LASER_MAX_RANGE
        # inf for a beam that hit nothing is what the driver does and what
        # slam_toolbox expects; a zero there reads as a hit at the origin.
        scan.ranges = [float(r) if math.isfinite(r) else float('inf')
                       for r in ranges]
        self.publisher.publish(scan)


class ScanFixerNode(Node):
    """``/scan_timestamp_fixer``: restamp ``/scan_raw`` onto ``/scan``.

    The real one exists because the lidar's clock and the laptop's disagree
    by enough to make slam_toolbox drop every scan. Here it does nothing but
    forward, and it is in the graph so the topic list matches a real run.
    """

    def __init__(self):
        super().__init__('scan_timestamp_fixer')
        self.publisher = self.create_publisher(LaserScan, 'scan', SENSOR)
        self.create_subscription(LaserScan, 'scan_raw', self.on_scan, SENSOR)

    def on_scan(self, msg: LaserScan):
        msg.header.stamp = self.get_clock().now().to_msg()
        self.publisher.publish(msg)


# ---------------------------------------------------------------------------
# Nav2's outputs
# ---------------------------------------------------------------------------

class MapServerNode(ParamHost):
    """``/map_server``: the arena, latched, once."""

    def __init__(self, qualified: str, values: dict, mission):
        super().__init__(qualified, values)
        self.mission = mission
        self.publisher = self.create_publisher(OccupancyGrid, '/map', LATCHED)
        self.create_timer(5.0, self.publish_map)
        self.publish_map()

    def publish_map(self):
        self.publisher.publish(occupancy_grid(
            self.mission.arena, self.mission.arena.cells,
            self.get_clock().now().to_msg(), 'map'))


class CostmapNode(ParamHost):
    """``/global_costmap/global_costmap`` or the local one, with a costmap."""

    def __init__(self, qualified: str, values: dict, mission, rolling: bool):
        super().__init__(qualified, values)
        self.mission = mission
        self.rolling = rolling
        self.inflated = mission.arena.inflated()
        self.publisher = self.create_publisher(
            OccupancyGrid, 'costmap', LATCHED)
        self.create_timer(1.0 if rolling else 5.0, self.publish_costmap)

    def publish_costmap(self):
        arena = self.mission.arena
        stamp = self.get_clock().now().to_msg()
        if not self.rolling:
            self.publisher.publish(occupancy_grid(
                arena, [cost_to_occupancy(c) for c in self.inflated],
                stamp, 'map'))
            return
        # The local costmap is a window that follows the robot, which is what
        # rolling_window: true means in nav2_params.yaml.
        half = int(round(1.0 / arena.resolution))
        col0, row0 = arena.cell_of(self.mission.x, self.mission.y)
        col0, row0 = col0 - half, row0 - half
        size = 2 * half
        cells = []
        for row in range(row0, row0 + size):
            for col in range(col0, col0 + size):
                if arena.inside(col, row):
                    cells.append(cost_to_occupancy(
                        self.inflated[row * arena.width + col]))
                else:
                    cells.append(-1)
        grid = OccupancyGrid()
        grid.header.stamp = stamp
        grid.header.frame_id = 'odom'
        grid.info.resolution = arena.resolution
        grid.info.width = size
        grid.info.height = size
        grid.info.origin.position.x = arena.origin_x + col0 * arena.resolution
        grid.info.origin.position.y = arena.origin_y + row0 * arena.resolution
        grid.info.origin.orientation.w = 1.0
        grid.data = cells
        self.publisher.publish(grid)


class AmclNode(ParamHost):
    """``/amcl``: the pose, and the map->odom transform that is identity."""

    def __init__(self, qualified: str, values: dict, mission):
        super().__init__(qualified, values)
        self.mission = mission
        self.pose = self.create_publisher(
            PoseWithCovarianceStamped, '/amcl_pose', LATCHED)
        self.tf = self.create_publisher(TFMessage, '/tf', SENSOR)
        self.create_timer(1.0 / BASE_HZ, self.publish_pose)

    def publish_pose(self):
        mission = self.mission
        now = self.get_clock().now().to_msg()
        pose = PoseWithCovarianceStamped()
        pose.header.stamp = now
        pose.header.frame_id = 'map'
        pose.pose.pose.position.x = float(mission.x)
        pose.pose.pose.position.y = float(mission.y)
        pose.pose.pose.orientation = yaw_to_quaternion(mission.yaw)
        # A plausible converged covariance: 4 cm in x and y, 3 deg in yaw.
        covariance = [0.0] * 36
        covariance[0] = covariance[7] = 0.0016
        covariance[35] = 0.0027
        pose.pose.covariance = covariance
        self.pose.publish(pose)

        identity = TransformStamped()
        identity.header.stamp = now
        identity.header.frame_id = 'map'
        identity.child_frame_id = 'odom'
        identity.transform.rotation.w = 1.0
        # odom->base_link is relayed out of /Team2/tf, the way the real
        # odom_tf_republisher does it, so /tf alone is a complete tree.
        base = TransformStamped()
        base.header.stamp = now
        base.header.frame_id = 'odom'
        base.child_frame_id = 'base_link'
        base.transform.translation.x = float(mission.x)
        base.transform.translation.y = float(mission.y)
        base.transform.rotation = yaw_to_quaternion(mission.yaw)
        self.tf.publish(TFMessage(transforms=[identity, base]))


class PlannerServerNode(ParamHost):
    """``/planner_server``: republish the mission's A* path as ``/plan``."""

    def __init__(self, qualified: str, values: dict, mission):
        super().__init__(qualified, values)
        self.mission = mission
        self.publisher = self.create_publisher(Path, '/plan', LATCHED)
        self.create_timer(1.0, self.publish_plan)

    def publish_plan(self):
        self.publisher.publish(path_msg(
            self.mission.plan, self.get_clock().now().to_msg(), 'map'))


class ControllerServerNode(ParamHost):
    """``/controller_server``: ``/local_plan`` and the velocity it would send."""

    def __init__(self, qualified: str, values: dict, mission):
        super().__init__(qualified, values)
        self.mission = mission
        self.local_plan = self.create_publisher(Path, '/local_plan', LATCHED)
        self.cmd_vel = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_timer(1.0 / BASE_HZ, self.publish_control)

    def publish_control(self):
        mission = self.mission
        self.local_plan.publish(path_msg(
            mission.local_plan, self.get_clock().now().to_msg(), 'odom'))
        command = Twist()
        command.linear.x = float(mission.v)
        command.angular.z = float(mission.w)
        self.cmd_vel.publish(command)


class VelocitySmootherNode(ParamHost):
    """``/velocity_smoother``: forward the controller's command, unsmoothed."""

    def __init__(self, qualified: str, values: dict):
        super().__init__(qualified, values)
        self.publisher = self.create_publisher(Twist, '/cmd_vel_smoothed', 10)
        self.create_subscription(Twist, '/cmd_vel', self.publisher.publish, 10)


# ---------------------------------------------------------------------------
# The dispenser hardware: the Pi's valves, the ESP32's scale and motors
# ---------------------------------------------------------------------------

class ValveControllerNode(Node):
    """``/valve_controller``: the Raspberry Pi's three PCA9685 servos.

    The real node's contract, kept whole: a Bool opens or closes, a Float32
    on ``percent`` sets an opening, ``calib`` jogs and saves, and the
    commanded angle comes back on ``angle``. ``close_on_start`` defaults
    false here for the same reason it does there -- a valve that moves
    because a process started is a valve nobody asked to move.
    """

    def __init__(self, mission):
        super().__init__('valve_controller')
        self.mission = mission
        self.valves = {outlet.valve.name: outlet
                       for outlet in mission.outlets.values()
                       if outlet.kind == 'valve' and outlet.valve}

        self.declare_parameter('channels', [
            outlet.valve.channel for outlet in self.valves.values()])
        self.declare_parameter('topics', list(self.valves))
        self.declare_parameter('open_angle', [
            outlet.valve.open_angle for outlet in self.valves.values()])
        self.declare_parameter('closed_angle', [
            outlet.valve.closed_angle for outlet in self.valves.values()])
        self.declare_parameter('close_on_start', False)
        self.declare_parameter('close_on_exit', True)
        self.declare_parameter('hold', False)
        self.declare_parameter('move_time_s', 0.6)
        self.declare_parameter('timeout_s', 0.0)
        self.declare_parameter('calib_file', '/data/valve_calibration.json')

        self.angle_pubs = {}
        for name, outlet in self.valves.items():
            self.angle_pubs[name] = self.create_publisher(
                Float32, f'{name}/angle', 10)
            self.create_subscription(
                Float32, f'{name}/percent',
                lambda msg, n=name: self.on_percent(n, msg), 10)
            self.create_subscription(
                Bool, name, lambda msg, n=name: self.on_bool(n, msg), 10)
            self.create_subscription(
                String, f'{name}/calib',
                lambda msg, n=name: self.on_calib(n, msg), 10)
        self.create_timer(1.0 / STATUS_HZ, self.publish_angles)

    def on_percent(self, name: str, msg: Float32):
        self.valves[name].set_open_pct(float(msg.data))
        self.get_logger().info(f'/{name} -> {msg.data:.0f}% (fake)')

    def on_bool(self, name: str, msg: Bool):
        self.valves[name].set_open_pct(100.0 if msg.data else 0.0)
        self.get_logger().info(
            f'/{name} {"open" if msg.data else "closed"} (fake)')

    def on_calib(self, name: str, msg: String):
        # Jog and goto move the servo without changing the opening, which is
        # exactly the state the real controller gets into during calibration
        # and the state a page is most likely to misread.
        self.get_logger().info(f'/{name}/calib: {msg.data!r} acknowledged, '
                               'nothing to calibrate on a fake servo')

    def publish_angles(self):
        for name, outlet in self.valves.items():
            if outlet.valve is None:
                continue
            self.angle_pubs[name].publish(Float32(data=float(outlet.valve.angle)))


class EspDriverNode(Node):
    """``/esp_driver_node``: the load cells, the mixer motors and the door.

    The real driver reads four HX711 channels over an ESP32 and publishes a
    filtered total. This one publishes the mission's weight with noise on it,
    and takes the motor and door commands the real one takes, so the mixer
    duty and the fourth silo's door on the page are driven by messages rather
    than by the page's own guesses.
    """

    def __init__(self, mission):
        super().__init__('esp_driver_node')
        self.mission = mission
        self.tare_offset = 0.0
        self.weight = self.create_publisher(Float32, 'loadcell/weight', 10)
        self.cells = self.create_publisher(
            Float32MultiArray, 'loadcell/cells', 10)
        self.raw = self.create_publisher(
            Int32MultiArray, 'loadcell/raw', 10)
        self.create_service(Trigger, 'loadcell/tare', self.on_tare)
        self.create_service(Trigger, 'loadcell/reload_calibration',
                            self.on_reload)

        for index in range(len(mission.motors)):
            self.create_subscription(
                Float32, f'mixer/motor_{index}',
                lambda msg, i=index: self.on_motor(i, msg), 10)
        self.create_subscription(
            Float32, 'door/position', self.on_door_position, 10)
        self.create_subscription(Float32, 'door/raw_us', self.on_door_raw, 10)
        self.create_service(Trigger, 'door/save_open', self.on_save)
        self.create_service(Trigger, 'door/save_closed', self.on_save)
        self.create_timer(0.1, self.publish_weight)

    def publish_weight(self):
        reading = self.mission.weight_reading() - self.tare_offset
        self.weight.publish(Float32(data=float(reading)))
        self.cells.publish(Float32MultiArray(
            data=[float(v) for v in self.mission.cell_readings()]))
        # Raw counts, so a page that shows them shows something HX711-shaped:
        # a ~ -70000 zero offset and about 21 counts per gram.
        self.raw.publish(Int32MultiArray(data=[
            int(-70000 + value * 21000) for value in
            self.mission.cell_readings()]))

    def on_motor(self, index: int, msg: Float32):
        self.mission.motors[index] = max(-1.0, min(1.0, float(msg.data)))

    def on_door_position(self, msg: Float32):
        for outlet in self.mission.outlets.values():
            if outlet.kind == 'door':
                outlet.door_position = max(0.0, min(1.0, float(msg.data)))

    def on_door_raw(self, msg: Float32):
        self.get_logger().info(
            f'door/raw_us {msg.data:.0f}: a fake servo has no pulse to send')

    def on_tare(self, _request, response):
        self.tare_offset = self.mission.mixer_kg
        response.success = True
        response.message = f'tared at {self.tare_offset:.3f} kg (fake)'
        self.get_logger().info(response.message)
        return response

    def on_reload(self, _request, response):
        response.success = True
        response.message = 'no calibration file on a fake load cell'
        return response

    def on_save(self, _request, response):
        response.success = False
        response.message = 'nothing to save: this is imdl_fake_robot'
        return response


# ---------------------------------------------------------------------------
# What sits on top of the hardware
# ---------------------------------------------------------------------------

class SiloStatusNode(Node):
    """``/silo_status``: the snapshot the dashboard's silo panel reads."""

    def __init__(self, mission):
        super().__init__('silo_status')
        self.mission = mission
        self.declare_parameter('status_hz', STATUS_HZ)
        self.publisher = self.create_publisher(String, '/silo/status', LATCHED)
        self.create_subscription(
            String, '/silo/gate_cmd', self.on_gate_cmd, 10)
        self.create_subscription(String, '/silo/command', self.on_command, 10)
        self.create_timer(
            1.0 / float(self.get_parameter('status_hz').value), self.publish)

    def publish(self):
        self.publisher.publish(
            String(data=json.dumps(self.mission.silo_status())))

    def on_gate_cmd(self, msg: String):
        try:
            command = json.loads(msg.data)
        except json.JSONDecodeError:
            self.get_logger().warn(f'gate_cmd is not JSON: {msg.data!r}')
            return
        silo_id = command.get('id')
        outlet = self.mission.outlets.get(silo_id)
        if outlet is None:
            self.get_logger().warn(f'gate_cmd for unknown silo {silo_id!r}')
            return
        # Opening a gate by hand takes the batch over, the same way it does
        # on the real tracker: the anchor moves to this silo and the run's
        # own sequencing stops fighting the operator.
        self.mission.operator_gate(silo_id, float(
            command.get('gate_open_pct', 0.0)))
        self.get_logger().info(
            f'{silo_id} gate -> {outlet.open_pct:.0f}% by operator command')

    def on_command(self, msg: String):
        try:
            command = json.loads(msg.data)
        except json.JSONDecodeError:
            self.get_logger().warn(f'command is not JSON: {msg.data!r}')
            return
        action = command.get('action')
        mission = self.mission
        if action == 'reset_batch':
            mission.batch_name = command.get('name', mission.batch_name)
            mission.start_batch()
        elif action == 'close_all':
            mission.close_all()
        elif action == 'refill':
            mission.refill(command['id'])
        elif action == 'fault':
            mission.set_fault(command['id'], bool(command.get('fault', True)))
        else:
            self.get_logger().warn(f'unknown /silo/command action {action!r}')
            return
        self.get_logger().info(f'/silo/command {action} applied')


class StateMachineNode(Node):
    """``/state_machine``: the run's state, as a string."""

    def __init__(self, mission):
        super().__init__('state_machine')
        self.mission = mission
        self.publisher = self.create_publisher(
            String, '/state_machine/state', LATCHED)
        self.create_timer(1.0 / STATUS_HZ, self.publish)

    def publish(self):
        self.publisher.publish(String(data=self.mission.state))


class LandmarkMapperNode(Node):
    """``/landmark_mapper``: the fused landmark estimates.

    The payload is the schema ``landmark_estimation.Estimate.as_dict``
    produces, nested under ``landmarks`` by name -- including ``position``,
    which is where the coordinates live. Anything reading ``e.x`` off this
    will find nothing, which is worth knowing before a demo rather than
    during one.
    """

    def __init__(self, mission):
        super().__init__('landmark_mapper')
        self.mission = mission
        self.state = self.create_publisher(
            String, '/landmarks/state', LATCHED)
        self.markers = self.create_publisher(
            MarkerArray, '/landmarks/markers', LATCHED)
        self.views = 0
        self.create_timer(1.0, self.publish)

    def publish(self):
        mission = self.mission
        self.views += 1
        # Two landmarks the trained model actually has classes for: the feed
        # dispenser (the model's 'pipe') and the cow enclosure.
        entries = {}
        for name, (x, y), sigma in (
                ('food_dispenser', (mission.silos[0].x,
                                    mission.silos[0].y + 0.25), 0.07),
                ('cow_enclosure', (2.30, 2.50), 0.21),
        ):
            entries[name] = {
                'landmark': name,
                'position': {'x': round(x, 4), 'y': round(y, 4)},
                'sigma_major_m': sigma,
                'sigma_minor_m': round(sigma * 0.7, 4),
                'major_axis_deg': 12.0,
                'views': self.views,
                'views_used': self.views,
                'views_rejected': 0,
                'angular_spread_deg': 64.0,
                'sources': ['bearing', 'depth'],
                'converged': self.views > 6,
                'reason': 'fake: imdl_fake_robot',
                'best_next_view_deg': 118.0,
                'wall_cast_bias': False,
                'prior': None,
            }
        self.state.publish(String(data=json.dumps({
            'frames': self.views,
            'views': self.views,
            'views_lost_to_tf': 0,
            'samples_recorded': self.views,
            'prior': 'none (imdl_fake_robot)',
            'landmarks': entries,
        })))

        array = MarkerArray()
        for index, (name, entry) in enumerate(sorted(entries.items())):
            marker = Marker()
            marker.header.frame_id = 'map'
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = 'landmarks'
            marker.id = index
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD
            marker.pose.position.x = entry['position']['x']
            marker.pose.position.y = entry['position']['y']
            marker.pose.orientation.w = 1.0
            scale = 2 * entry['sigma_major_m']
            marker.scale.x = marker.scale.y = marker.scale.z = scale
            marker.color.g = 0.9
            marker.color.r = 0.2
            marker.color.a = 0.65
            array.markers.append(marker)
        self.markers.publish(array)


class DispenserLocatorNode(Node):
    """``/dispenser_locator``: which range source found the dispenser."""

    def __init__(self):
        super().__init__('dispenser_locator')
        self.publisher = self.create_publisher(
            String, '/dispenser/status', LATCHED)
        self.create_timer(2.0, self.publish)

    def publish(self):
        self.publisher.publish(String(
            data='range from bearing-only fusion (imdl_fake_robot: no sensor)'))


# ---------------------------------------------------------------------------
# The thing that makes it move
# ---------------------------------------------------------------------------

class DirectorNode(Node):
    """Steps the mission, and is where ``/rosout`` traffic comes from."""

    def __init__(self, mission):
        super().__init__('fake_director')
        self.mission = mission
        self.declare_parameter('control_hz', CONTROL_HZ)
        self.declare_parameter('note', 'Every value on this graph is '
                                       'simulated by imdl_fake_robot.')
        rate = float(self.get_parameter('control_hz').value)
        self.dt = 1.0 / rate
        self.create_timer(self.dt, self.step)
        self.create_timer(5.0, self.heartbeat)
        self.last_state = ''

    def step(self):
        self.mission.step(self.dt)
        if self.mission.state != self.last_state:
            self.last_state = self.mission.state
            self.get_logger().info(
                f'{self.mission.state}'
                + (f' {self.mission.active}' if self.mission.active else ''))

    def heartbeat(self):
        mission = self.mission
        self.get_logger().info(
            f'fake run: {mission.state} at ({mission.x:+.2f}, {mission.y:+.2f}) '
            f'mixer {mission.mixer_kg:.2f} kg of {mission.target_kg:.2f} kg')
        if fill.unset:
            self.get_logger().warn(
                'message fields this distribution does not have, left at '
                'their defaults: ' + ', '.join(sorted(fill.unset)))
            fill.unset.clear()


# ---------------------------------------------------------------------------
# Message helpers
# ---------------------------------------------------------------------------

def occupancy_grid(arena, cells, stamp, frame: str) -> OccupancyGrid:
    grid = OccupancyGrid()
    grid.header.stamp = stamp
    grid.header.frame_id = frame
    grid.info.map_load_time = stamp
    grid.info.resolution = arena.resolution
    grid.info.width = arena.width
    grid.info.height = arena.height
    grid.info.origin.position.x = arena.origin_x
    grid.info.origin.position.y = arena.origin_y
    grid.info.origin.orientation.w = 1.0
    grid.data = [int(c) for c in cells]
    return grid


def path_msg(points, stamp, frame: str) -> Path:
    path = Path()
    path.header.stamp = stamp
    path.header.frame_id = frame
    for index, (x, y) in enumerate(points):
        pose = PoseStamped()
        pose.header = path.header
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        if index + 1 < len(points):
            nxt = points[index + 1]
            pose.pose.orientation = yaw_to_quaternion(
                math.atan2(nxt[1] - y, nxt[0] - x))
        else:
            pose.pose.orientation.w = 1.0
        path.poses.append(pose)
    return path


# ---------------------------------------------------------------------------
# Wiring
# ---------------------------------------------------------------------------

def load_silos(path: str, logger) -> tuple[list[dict], str]:
    if not path or not os.path.exists(path):
        logger.warn(f'no silos.yaml at {path!r}: using the four built in to '
                    'imdl_fake_robot')
        return (FALLBACK_SILOS, 'Morning ration · Pen A')
    import yaml
    with open(path, encoding='utf-8') as handle:
        doc = yaml.safe_load(handle) or {}
    silos = doc.get('silos') or FALLBACK_SILOS
    batch = (doc.get('batch') or {}).get('name', 'Morning ration · Pen A')
    return (silos, batch)


class Config(Node):
    """A node that exists only to hold this fake's own parameters.

    Launch-time choices -- where silos.yaml is, which parameter files to host
    -- are parameters so a launch file can set them, and they live on their
    own node so they do not pollute a node whose parameters are supposed to
    be the real ones.
    """

    def __init__(self):
        super().__init__('imdl_fake_robot')
        self.declare_parameter('robot_namespace', 'Team2')
        self.declare_parameter('silos_file', '')
        self.declare_parameter('nav2_params_file', '')
        self.declare_parameter('slam_params_file', '')
        self.declare_parameter('seed', 7)

    def get(self, name: str):
        return self.get_parameter(name).value


def build_nodes(config: Config) -> list[Node]:
    logger = config.get_logger()
    silo_config, batch_name = load_silos(str(config.get('silos_file')), logger)
    arena = feed_arena(silo_config)
    mission = build_mission(silo_config, DEFAULT_VALVES, batch_name, arena)
    mission.rng = random.Random(int(config.get('seed')))

    namespace = str(config.get('robot_namespace'))
    if not namespace.startswith('/'):
        namespace = f'/{namespace}'

    nodes: list[Node] = [
        config,
        DirectorNode(mission),
        RobotStateNode(mission, namespace),
        MotionControlNode(mission, namespace),
        StaticTransformNode(namespace),
        MobilityMonitorNode(namespace),
        LidarNode(mission),
        ScanFixerNode(),
        ValveControllerNode(mission),
        EspDriverNode(mission),
        SiloStatusNode(mission),
        StateMachineNode(mission),
        LandmarkMapperNode(mission),
        DispenserLocatorNode(),
    ]

    # Nav2 and SLAM: the nodes whose parameters the page shows. A handful of
    # them also publish, and get a subclass; the rest hold their parameters
    # and nothing else, which is honest -- this fake does not plan.
    publishing = {
        '/map_server': lambda q, v: MapServerNode(q, v, mission),
        '/amcl': lambda q, v: AmclNode(q, v, mission),
        '/planner_server': lambda q, v: PlannerServerNode(q, v, mission),
        '/controller_server': lambda q, v: ControllerServerNode(q, v, mission),
        '/velocity_smoother': VelocitySmootherNode,
        '/global_costmap/global_costmap':
            lambda q, v: CostmapNode(q, v, mission, rolling=False),
        '/local_costmap/local_costmap':
            lambda q, v: CostmapNode(q, v, mission, rolling=True),
    }

    files = [str(config.get('nav2_params_file')),
             str(config.get('slam_params_file'))]
    seen: set[str] = set()
    for path in files:
        if not path or not os.path.exists(path):
            logger.warn(f'no parameter file at {path!r}: the nodes it '
                        'configures are missing from the fake graph, and so '
                        'are their parameters on the page')
            continue
        for qualified, values in load_param_file(path).items():
            if qualified.startswith('/**') or qualified in seen:
                continue
            seen.add(qualified)
            factory = publishing.get(qualified)
            node = (factory(qualified, values) if factory
                    else ParamHost(qualified, values))
            node.report(logger)
            nodes.append(node)

    logger.info(f'imdl_fake_robot: {len(nodes)} nodes, '
                f'{len(seen)} of them from parameter files'
                + ('' if HAVE_CREATE_MSGS else
                   '; irobot_create_msgs is not installed, so the /Team2 '
                   'sensor topics are missing'))
    return nodes


def main(args=None):
    rclpy.init(args=args)
    executor = MultiThreadedExecutor()
    nodes: list[Node] = []
    try:
        config = Config()
        nodes = build_nodes(config)
        for node in nodes:
            executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        for node in nodes:
            node.destroy_node()
        if rclpy.ok():
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
