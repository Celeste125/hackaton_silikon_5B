#!/usr/bin/env python3
"""rosbridge, faked in the standard library, so the pages run with no ROS.

    python3 dashboard/fake_rosbridge.py
    # then open http://localhost:9090/rviz.html

This serves two things on one port: the ``dashboard/`` directory over HTTP,
and the rosbridge v2 websocket protocol on the same address, which is what
``ws://localhost:9090`` -- the default both pages already use -- connects to.

It is **not** a second fake robot. The run comes from exactly the same
``imdl_fake_robot.arena`` and ``imdl_fake_robot.mission`` modules that
``ros2 run imdl_fake_robot fake_stack`` drives, so a page developed against
this one is developed against the real topics. What this adds is independence
from ROS: a laptop with Python and nothing else can serve the pages, which is
the difference between demoing and not demoing when the arena network is
down.

What it does not have is a ROS graph. ``ros2 topic echo`` cannot see any of
this, there is no DDS, and the only consumer is a browser. When you want the
graph, run the real node:

    ros2 launch imdl_fake_robot fake_stack.launch.py rosbridge:=true

Implemented, because the pages use it: ``subscribe``, ``unsubscribe``,
``publish``, ``advertise``, ``unadvertise``, ``call_service`` for the handful
of ``/rosapi`` services roslibjs calls, and the PNG/CBOR-free plain JSON
transport. Not implemented: compression, fragmentation, action servers,
authentication. A rosbridge client that needs those will say so clearly
rather than misbehaving.
"""

from __future__ import annotations

import base64
import hashlib
import http.server
import json
import math
import os
import socketserver
import struct
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
WORKSPACE = os.path.join(os.path.dirname(HERE), 'ros2_ws', 'src')
sys.path.insert(0, os.path.join(WORKSPACE, 'imdl_fake_robot'))

# After the path fix above, and from the same modules the ROS node uses --
# never from fake_stack, which imports rclpy and would make this need ROS.
from imdl_fake_robot.arena import (  # noqa: E402
    LASER_BEAMS, LASER_MAX_RANGE, LASER_MIN_RANGE, cost_to_occupancy,
    feed_arena,
)
from imdl_fake_robot.mission import (  # noqa: E402
    DEFAULT_VALVES, FALLBACK_SILOS, build_mission,
)
from imdl_fake_robot.params import (  # noqa: E402
    group_of, load_param_file, type_name,
)

PORT = int(os.environ.get('FAKE_ROSBRIDGE_PORT', '9090'))

#: The GUID from RFC 6455. The handshake is a sha1 of the client's key and
#: this, and there is no negotiation beyond it.
WS_GUID = '258EAFA5-E914-47DA-95CA-C5AB0DC85B11'

CONTROL_HZ = 20.0


# ---------------------------------------------------------------------------
# The run
# ---------------------------------------------------------------------------

class Simulation:
    """The mission, stepped on a thread, with the topic table over it."""

    def __init__(self):
        silos, batch = self._load_silos()
        self.arena = feed_arena(silos)
        self.mission = build_mission(silos, DEFAULT_VALVES, batch, self.arena)
        self.inflated = self.arena.inflated()
        self.params = self._load_params()
        self.started = time.time()
        self.lock = threading.Lock()
        self.landmark_views = 0
        thread = threading.Thread(target=self._run, daemon=True)
        thread.start()

    def _load_silos(self):
        path = os.path.join(WORKSPACE, 'imdl_autonomy', 'config', 'silos.yaml')
        try:
            import yaml
            with open(path, encoding='utf-8') as handle:
                doc = yaml.safe_load(handle) or {}
            return (doc.get('silos') or FALLBACK_SILOS,
                    (doc.get('batch') or {}).get('name', 'Morning ration'))
        except Exception as exc:  # noqa: BLE001 - any failure is the same here
            print(f'[fake_rosbridge] silos.yaml unavailable ({exc}); using '
                  'the four silos built into imdl_fake_robot')
            return (FALLBACK_SILOS, 'Morning ration · Pen A')

    def _load_params(self) -> dict:
        """The /param_snapshot payload, read from the real parameter files.

        The real snapshot node asks each live node what it is set to. There
        are no nodes here, so the files are read directly -- the values are
        the same ones, and the payload is the same shape, which is what the
        page is written against.
        """
        files = {
            'nav2': os.path.join(WORKSPACE, 'imdl_autonomy', 'config',
                                 'nav2_params.yaml'),
            'slam': os.path.join(WORKSPACE, 'slam', 'config',
                                 'slam_toolbox_params.yaml'),
        }
        nodes: dict[str, dict] = {}
        for label, path in files.items():
            try:
                loaded = load_param_file(path)
            except Exception as exc:  # noqa: BLE001
                print(f'[fake_rosbridge] no {label} parameters ({exc})')
                continue
            for name, values in loaded.items():
                if name.startswith('/**'):
                    continue
                values = dict(values)
                if 'use_sim_time' in values:
                    # The real snapshot reports what a node is *running* on,
                    # not what its file asked for, and the ROS fake forces
                    # this false because nothing publishes /clock. Reporting
                    # the file's true here would make the two fakes disagree
                    # about the same robot.
                    values['use_sim_time'] = False
                nodes[name] = {
                    'parameters': values,
                    'types': {k: type_name(v) for k, v in values.items()},
                    'error': None,
                }

        # The nodes this fake does have parameters for, which the real
        # snapshot would pick up off the live graph.
        nodes['/imdl_fake_robot'] = {
            'parameters': {
                'robot_namespace': 'Team2',
                'control_hz': CONTROL_HZ,
                'note': 'Every value on this graph is simulated. Served by '
                        'dashboard/fake_rosbridge.py, not by ROS.',
            },
            'types': {'robot_namespace': 'string', 'control_hz': 'double',
                      'note': 'string'},
            'error': None,
        }
        nodes['/sllidar_node'] = {
            'parameters': {'frame_id': 'base_link', 'serial_baudrate': 460800,
                           'angle_compensate': True,
                           'channel_type': 'serial'},
            'types': {'frame_id': 'string', 'serial_baudrate': 'int',
                      'angle_compensate': 'bool', 'channel_type': 'string'},
            'error': None,
        }
        nodes['/valve_controller'] = {
            'parameters': {
                'channels': [v['channel'] for v in DEFAULT_VALVES],
                'topics': [v['name'] for v in DEFAULT_VALVES],
                'open_angle': [v['open'] for v in DEFAULT_VALVES],
                'closed_angle': [v['closed'] for v in DEFAULT_VALVES],
                'close_on_start': False, 'close_on_exit': True,
                'hold': False, 'move_time_s': 0.6,
                'calib_file': '/data/valve_calibration.json',
            },
            'types': {'channels': 'int[]', 'topics': 'string[]',
                      'open_angle': 'double[]', 'closed_angle': 'double[]',
                      'close_on_start': 'bool', 'close_on_exit': 'bool',
                      'hold': 'bool', 'move_time_s': 'double',
                      'calib_file': 'string'},
            'error': None,
        }

        groups: dict[str, list[str]] = {}
        for name in nodes:
            groups.setdefault(group_of(name), []).append(name)
        return {'nodes': nodes, 'unreachable': [],
                'groups': {k: sorted(v) for k, v in sorted(groups.items())}}

    def _run(self):
        dt = 1.0 / CONTROL_HZ
        while True:
            with self.lock:
                self.mission.step(dt)
            time.sleep(dt)


# ---------------------------------------------------------------------------
# Message builders: one per topic, returning the dict rosbridge would send
# ---------------------------------------------------------------------------

def _stamp() -> dict:
    now = time.time()
    return {'sec': int(now), 'nanosec': int((now % 1) * 1e9)}


def _header(frame: str) -> dict:
    return {'stamp': _stamp(), 'frame_id': frame}


def _quat(yaw: float) -> dict:
    return {'x': 0.0, 'y': 0.0, 'z': math.sin(yaw / 2), 'w': math.cos(yaw / 2)}


def _point(x: float, y: float, z: float = 0.0) -> dict:
    return {'x': float(x), 'y': float(y), 'z': float(z)}


def _grid(arena, cells, frame: str, origin=None, width=None,
          height=None) -> dict:
    ox, oy = (arena.origin_x, arena.origin_y) if origin is None else origin
    return {
        'header': _header(frame),
        'info': {
            'map_load_time': _stamp(),
            'resolution': arena.resolution,
            'width': arena.width if width is None else width,
            'height': arena.height if height is None else height,
            'origin': {'position': _point(ox, oy),
                       'orientation': {'x': 0.0, 'y': 0.0, 'z': 0.0, 'w': 1.0}},
        },
        'data': list(cells),
    }


def _path(points, frame: str) -> dict:
    header = _header(frame)
    poses = []
    for index, (x, y) in enumerate(points):
        if index + 1 < len(points):
            nxt = points[index + 1]
            yaw = math.atan2(nxt[1] - y, nxt[0] - x)
        else:
            yaw = 0.0
        poses.append({'header': header,
                      'pose': {'position': _point(x, y),
                               'orientation': _quat(yaw)}})
    return {'header': header, 'poses': poses}


def _transform(parent: str, child: str, x: float, y: float, z: float,
               yaw: float = 0.0) -> dict:
    return {'header': _header(parent), 'child_frame_id': child,
            'transform': {'translation': _point(x, y, z),
                          'rotation': _quat(yaw)}}


def build_topics(sim: Simulation) -> dict:
    """``topic -> (type, rate_hz, builder)`` for everything the pages read."""
    mission = sim.mission
    arena = sim.arena

    def scan(_):
        ranges = arena.scan_from(mission.x, mission.y, mission.yaw)
        return {
            'header': _header('base_link'),
            'angle_min': -math.pi, 'angle_max': math.pi,
            'angle_increment': 2 * math.pi / LASER_BEAMS,
            'time_increment': 0.1 / LASER_BEAMS, 'scan_time': 0.1,
            'range_min': LASER_MIN_RANGE, 'range_max': LASER_MAX_RANGE,
            # JSON has no infinity, and a browser's JSON.parse refuses the
            # Infinity literal. null is what a beam that hit nothing becomes;
            # the pages already drop anything outside [range_min, range_max].
            'ranges': [float(r) if math.isfinite(r) else None for r in ranges],
            'intensities': [],
        }

    def local_costmap(_):
        half = int(round(1.0 / arena.resolution))
        col0, row0 = arena.cell_of(mission.x, mission.y)
        col0, row0 = col0 - half, row0 - half
        size = 2 * half
        cells = []
        for row in range(row0, row0 + size):
            for col in range(col0, col0 + size):
                cells.append(cost_to_occupancy(
                    sim.inflated[row * arena.width + col])
                    if arena.inside(col, row) else -1)
        return _grid(arena, cells, 'odom',
                     origin=(arena.origin_x + col0 * arena.resolution,
                             arena.origin_y + row0 * arena.resolution),
                     width=size, height=size)

    def landmarks(_):
        sim.landmark_views += 1
        entries = {}
        for name, (x, y), sigma in (
                ('food_dispenser',
                 (mission.silos[0].x, mission.silos[0].y + 0.25), 0.07),
                ('cow_enclosure', (2.30, 2.50), 0.21)):
            entries[name] = {
                'landmark': name,
                'position': {'x': round(x, 4), 'y': round(y, 4)},
                'sigma_major_m': sigma, 'sigma_minor_m': round(sigma * .7, 4),
                'major_axis_deg': 12.0, 'views': sim.landmark_views,
                'views_used': sim.landmark_views, 'views_rejected': 0,
                'angular_spread_deg': 64.0,
                'sources': ['bearing', 'depth'],
                'converged': sim.landmark_views > 6,
                'reason': 'fake: dashboard/fake_rosbridge.py',
                'best_next_view_deg': 118.0, 'wall_cast_bias': False,
                'prior': None,
            }
        return {'data': json.dumps({
            'frames': sim.landmark_views, 'views': sim.landmark_views,
            'views_lost_to_tf': 0, 'samples_recorded': sim.landmark_views,
            'prior': 'none (fake_rosbridge)', 'landmarks': entries})}

    def valve_angle(name):
        def build(_):
            outlet = next(o for o in mission.outlets.values()
                          if o.valve and o.valve.name == name)
            return {'data': float(outlet.valve.angle)}
        return build

    topics = {
        '/map': ('nav_msgs/OccupancyGrid', 0.2,
                 lambda _: _grid(arena, arena.cells, 'map')),
        '/global_costmap/costmap': ('nav_msgs/OccupancyGrid', 0.2,
                                    lambda _: _grid(
                                        arena,
                                        [cost_to_occupancy(c)
                                         for c in sim.inflated], 'map')),
        '/local_costmap/costmap': ('nav_msgs/OccupancyGrid', 1.0,
                                   local_costmap),
        '/scan': ('sensor_msgs/LaserScan', 10.0, scan),
        '/scan_raw': ('sensor_msgs/LaserScan', 10.0, scan),
        '/plan': ('nav_msgs/Path', 1.0, lambda _: _path(mission.plan, 'map')),
        '/local_plan': ('nav_msgs/Path', 5.0,
                        lambda _: _path(mission.local_plan, 'odom')),
        '/amcl_pose': ('geometry_msgs/PoseWithCovarianceStamped', 10.0,
                       lambda _: {
                           'header': _header('map'),
                           'pose': {
                               'pose': {'position': _point(mission.x, mission.y),
                                        'orientation': _quat(mission.yaw)},
                               'covariance': ([0.0016] + [0.0] * 6
                                              + [0.0016] + [0.0] * 27
                                              + [0.0027])}}),
        '/tf': ('tf2_msgs/TFMessage', 10.0, lambda _: {'transforms': [
            _transform('map', 'odom', 0.0, 0.0, 0.0),
            _transform('odom', 'base_link', mission.x, mission.y, 0.0,
                       mission.yaw)]}),
        '/tf_static': ('tf2_msgs/TFMessage', 0.2, lambda _: {'transforms': [
            _transform('base_link', 'base_footprint', 0.0, 0.0, 0.0),
            _transform('base_link', 'imu_link', 0.05, 0.0, 0.06),
            _transform('base_link', 'mouse_link', -0.02, 0.0, 0.01),
            _transform('base_link', 'camera_link', 0.08, 0.0, 0.35)]}),
        '/Team2/odom': ('nav_msgs/Odometry', 10.0, lambda _: {
            'header': _header('odom'), 'child_frame_id': 'base_link',
            'pose': {'pose': {'position': _point(mission.x, mission.y),
                              'orientation': _quat(mission.yaw)},
                     'covariance': [0.0] * 36},
            'twist': {'twist': {'linear': _point(mission.v, 0.0),
                                'angular': _point(0.0, 0.0, mission.w)},
                      'covariance': [0.0] * 36}}),
        '/Team2/battery_state': ('sensor_msgs/BatteryState', 1.0, lambda _: {
            'header': _header('base_link'),
            'voltage': 12.0 + 2.6 * mission.battery_pct,
            'current': -2.1 if abs(mission.v) > 0.01 else -0.6,
            'charge': 3.4 * mission.battery_pct, 'capacity': 3.4,
            'design_capacity': 3.4, 'percentage': mission.battery_pct,
            'temperature': 27.5, 'present': True, 'power_supply_status': 2}),
        '/Team2/imu': ('sensor_msgs/Imu', 10.0, lambda _: {
            'header': _header('imu_link'), 'orientation': _quat(mission.yaw),
            'orientation_covariance': [0.0] * 9,
            'angular_velocity': _point(0.0, 0.0, mission.w),
            'angular_velocity_covariance': [0.0] * 9,
            'linear_acceleration': _point(mission.v, 0.0, 9.81),
            'linear_acceleration_covariance': [0.0] * 9}),
        '/Team2/wheel_ticks': ('irobot_create_msgs/WheelTicks', 10.0,
                               lambda _: {'header': _header('base_link'),
                                          'ticks_left': mission.left_ticks,
                                          'ticks_right': mission.right_ticks}),
        '/Team2/wheel_vels': ('irobot_create_msgs/WheelVels', 10.0, lambda _: {
            'header': _header('base_link'),
            'velocity_left': mission.v - mission.w * 0.1175,
            'velocity_right': mission.v + mission.w * 0.1175}),
        '/Team2/hazard_detection': (
            'irobot_create_msgs/HazardDetectionVector', 1.0,
            lambda _: {'header': _header('base_link'), 'detections': []}),
        '/Team2/dock_status': ('irobot_create_msgs/DockStatus', 1.0,
                               lambda _: {'header': _header('base_link'),
                                          'dock_visible': False,
                                          'is_docked': False}),
        '/Team2/stop_status': ('irobot_create_msgs/StopStatus', 1.0,
                               lambda _: {'header': _header('base_link'),
                                          'is_stopped': abs(mission.v) < .005}),
        '/Team2/kidnap_status': ('irobot_create_msgs/KidnapStatus', 1.0,
                                 lambda _: {'header': _header('base_link'),
                                            'is_kidnapped': False}),
        '/Team2/slip_status': ('irobot_create_msgs/SlipStatus', 1.0,
                               lambda _: {'header': _header('base_link'),
                                          'is_slipping': False}),
        '/loadcell/weight': ('std_msgs/Float32', 10.0,
                             lambda _: {'data': mission.weight_reading()}),
        '/loadcell/cells': ('std_msgs/Float32MultiArray', 5.0, lambda _: {
            'layout': {'dim': [], 'data_offset': 0},
            'data': mission.cell_readings()}),
        '/loadcell/raw': ('std_msgs/Int32MultiArray', 5.0, lambda _: {
            'layout': {'dim': [], 'data_offset': 0},
            'data': [int(-70000 + v * 21000) for v in mission.cell_readings()]}),
        '/mixer/motor_0': ('std_msgs/Float32', 5.0,
                           lambda _: {'data': mission.motors[0]}),
        '/mixer/motor_1': ('std_msgs/Float32', 5.0,
                           lambda _: {'data': mission.motors[1]}),
        '/door/position': ('std_msgs/Float32', 5.0, lambda _: {
            'data': next((o.door_position for o in mission.outlets.values()
                          if o.kind == 'door'), 0.0)}),
        '/silo/status': ('std_msgs/String', 5.0,
                         lambda _: {'data': json.dumps(
                             mission.silo_status())}),
        '/state_machine/state': ('std_msgs/String', 5.0,
                                 lambda _: {'data': mission.state}),
        '/landmarks/state': ('std_msgs/String', 1.0, landmarks),
        '/dispenser/status': ('std_msgs/String', 0.5, lambda _: {
            'data': 'range from bearing-only fusion '
                    '(fake_rosbridge: no sensor)'}),
        '/param_snapshot': ('std_msgs/String', 0.2, lambda _: {
            'data': json.dumps(dict(sim.params, stamp=time.time()))}),
        '/rosout': ('rcl_interfaces/Log', 1.0, lambda _: {
            'stamp': _stamp(), 'level': 20, 'name': 'fake_rosbridge',
            'msg': f'{mission.state}'
                   + (f' {mission.active}' if mission.active else '')
                   + f', mixer {mission.mixer_kg:.2f} kg',
            'file': 'fake_rosbridge.py', 'function': 'heartbeat', 'line': 0}),
    }
    for valve in DEFAULT_VALVES:
        topics[f'/{valve["name"]}/angle'] = (
            'std_msgs/Float32', 5.0, valve_angle(valve['name']))
    return topics


#: Topics a page may publish to, and what arriving on them does. Anything
#: else is accepted and dropped with a log line, the way rosbridge accepts a
#: publish to a topic nobody is listening on.
def build_sinks(sim: Simulation) -> dict:
    mission = sim.mission

    def gate_cmd(msg):
        command = json.loads(msg.get('data', '{}'))
        mission.operator_gate(command['id'],
                              float(command.get('gate_open_pct', 0.0)))

    def silo_command(msg):
        command = json.loads(msg.get('data', '{}'))
        action = command.get('action')
        if action == 'reset_batch':
            mission.batch_name = command.get('name', mission.batch_name)
            mission.start_batch()
        elif action == 'close_all':
            mission.close_all()
        elif action == 'refill':
            mission.refill(command['id'])
        elif action == 'fault':
            mission.set_fault(command['id'], bool(command.get('fault', True)))

    def cmd_vel(msg):
        linear = (msg.get('linear') or {}).get('x', 0.0)
        angular = (msg.get('angular') or {}).get('z', 0.0)
        mission.command_velocity(float(linear), float(angular))

    def valve_percent(name):
        def apply(msg):
            outlet = next(o for o in mission.outlets.values()
                          if o.valve and o.valve.name == name)
            outlet.set_open_pct(float(msg.get('data', 0.0)))
        return apply

    def valve_bool(name):
        def apply(msg):
            outlet = next(o for o in mission.outlets.values()
                          if o.valve and o.valve.name == name)
            outlet.set_open_pct(100.0 if msg.get('data') else 0.0)
        return apply

    def door(msg):
        for outlet in mission.outlets.values():
            if outlet.kind == 'door':
                outlet.door_position = max(0.0, min(1.0,
                                                    float(msg.get('data', 0))))

    def motor(index):
        def apply(msg):
            mission.motors[index] = max(-1.0, min(1.0,
                                                  float(msg.get('data', 0))))
        return apply

    sinks = {
        '/silo/gate_cmd': gate_cmd,
        '/silo/command': silo_command,
        '/Team2/cmd_vel': cmd_vel,
        '/cmd_vel': cmd_vel,
        '/door/position': door,
        '/mixer/motor_0': motor(0),
        '/mixer/motor_1': motor(1),
    }
    for valve in DEFAULT_VALVES:
        sinks[f'/{valve["name"]}/percent'] = valve_percent(valve['name'])
        sinks[f'/{valve["name"]}'] = valve_bool(valve['name'])
    return sinks


#: The nodes a page's Nodes panel lists, and which topics each owns. The real
#: list comes from rosapi; this is the same graph the ROS fake builds.
FAKE_NODES = {
    '/imdl_fake_robot': [],
    '/fake_director': ['/rosout'],
    '/Team2/robot_state': ['/Team2/battery_state', '/Team2/imu',
                           '/Team2/dock_status', '/Team2/kidnap_status',
                           '/Team2/slip_status', '/Team2/stop_status',
                           '/Team2/wheel_ticks', '/Team2/wheel_vels',
                           '/Team2/hazard_detection'],
    '/Team2/motion_control': ['/Team2/odom', '/Team2/tf'],
    '/Team2/static_transform': ['/Team2/tf_static', '/tf_static'],
    '/Team2/mobility_monitor': [],
    '/sllidar_node': ['/scan_raw'],
    '/scan_timestamp_fixer': ['/scan'],
    '/map_server': ['/map'],
    '/amcl': ['/amcl_pose', '/tf'],
    '/planner_server': ['/plan'],
    '/controller_server': ['/local_plan'],
    '/velocity_smoother': [],
    '/global_costmap/global_costmap': ['/global_costmap/costmap'],
    '/local_costmap/local_costmap': ['/local_costmap/costmap'],
    '/bt_navigator': [],
    '/behavior_server': [],
    '/smoother_server': [],
    '/collision_monitor': [],
    '/slam_toolbox': [],
    '/valve_controller': ['/valve1/angle', '/valve2/angle', '/valve3/angle'],
    '/esp_driver_node': ['/loadcell/weight', '/loadcell/cells',
                         '/loadcell/raw'],
    '/silo_status': ['/silo/status'],
    '/state_machine': ['/state_machine/state'],
    '/landmark_mapper': ['/landmarks/state'],
    '/dispenser_locator': ['/dispenser/status'],
    '/param_snapshot': ['/param_snapshot'],
}


# ---------------------------------------------------------------------------
# The websocket half
# ---------------------------------------------------------------------------

class Connection:
    """One browser. Owns its own subscription rates and its own send loop."""

    def __init__(self, handler, sim: Simulation, topics: dict, sinks: dict):
        self.handler = handler
        self.sim = sim
        self.topics = topics
        self.sinks = sinks
        self.subscribed: dict[str, dict] = {}
        self.open = True
        self.send_lock = threading.Lock()

    # -------------------------------------------------------------- frames

    def send_text(self, payload: str) -> None:
        self.send_frame(0x1, payload.encode('utf-8'))

    def send_frame(self, opcode: int, data: bytes) -> None:
        first = 0x80 | opcode
        length = len(data)
        if length < 126:
            header = struct.pack('!BB', first, length)
        elif length < (1 << 16):
            header = struct.pack('!BBH', first, 126, length)
        else:
            header = struct.pack('!BBQ', first, 127, length)
        with self.send_lock:
            try:
                self.handler.wfile.write(header + data)
                self.handler.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, OSError):
                self.open = False

    def read_frame(self) -> tuple[int, bytes] | None:
        """One frame, unmasked. Returns None when the socket closes."""
        head = self.handler.rfile.read(2)
        if len(head) < 2:
            return None
        opcode = head[0] & 0x0F
        masked = bool(head[1] & 0x80)
        length = head[1] & 0x7F
        if length == 126:
            length = struct.unpack('!H', self.handler.rfile.read(2))[0]
        elif length == 127:
            length = struct.unpack('!Q', self.handler.rfile.read(8))[0]
        mask = self.handler.rfile.read(4) if masked else b''
        payload = self.handler.rfile.read(length) if length else b''
        if masked:
            payload = bytes(b ^ mask[i % 4] for i, b in enumerate(payload))
        return (opcode, payload)

    # ---------------------------------------------------------- the protocol

    def serve(self) -> None:
        sender = threading.Thread(target=self._publish_loop, daemon=True)
        sender.start()
        while self.open:
            frame = self.read_frame()
            if frame is None:
                break
            opcode, payload = frame
            if opcode == 0x8:          # close
                break
            if opcode == 0x9:          # ping -> pong, same payload
                self.send_frame(0xA, payload)
                continue
            if opcode == 0xA:          # pong, nothing to do
                continue
            if opcode != 0x1:          # only text carries rosbridge ops
                continue
            try:
                self.handle(json.loads(payload.decode('utf-8')))
            except Exception as exc:  # noqa: BLE001 - one bad op, not a drop
                print(f'[fake_rosbridge] bad op: {exc}')
        self.open = False

    def handle(self, op: dict) -> None:
        kind = op.get('op')
        if kind == 'subscribe':
            self.on_subscribe(op)
        elif kind == 'unsubscribe':
            self.subscribed.pop(op.get('topic'), None)
        elif kind == 'publish':
            self.on_publish(op)
        elif kind == 'call_service':
            self.on_service(op)
        elif kind in ('advertise', 'unadvertise', 'advertise_service',
                      'set_level', 'status', 'auth'):
            pass    # accepted, nothing to do on a fake
        else:
            print(f'[fake_rosbridge] unsupported op {kind!r}; '
                  'run the real rosbridge if a client needs it')

    def on_subscribe(self, op: dict) -> None:
        topic = op.get('topic')
        if topic not in self.topics:
            # Honest rather than silent: a page subscribing to a topic this
            # fake has no builder for would otherwise just see nothing and
            # blame its own code.
            print(f'[fake_rosbridge] no fake publisher for {topic!r}')
            return
        kind, default_hz, _ = self.topics[topic]
        throttle = op.get('throttle_rate') or 0
        hz = min(default_hz, 1000.0 / throttle) if throttle else default_hz
        self.subscribed[topic] = {'hz': hz, 'next': 0.0, 'type': kind}

    def on_publish(self, op: dict) -> None:
        topic = op.get('topic')
        sink = self.sinks.get(topic)
        if sink is None:
            print(f'[fake_rosbridge] publish to {topic!r} went nowhere')
            return
        with self.sim.lock:
            sink(op.get('msg') or {})

    def on_service(self, op: dict) -> None:
        service = op.get('service', '')
        values, ok = self.service_result(service, op.get('args') or {})
        self.send_text(json.dumps({
            'op': 'service_response', 'id': op.get('id'),
            'service': service, 'result': ok, 'values': values}))

    def service_result(self, service: str, args: dict) -> tuple[dict, bool]:
        if service == '/rosapi/topics':
            return ({'topics': sorted(self.topics),
                     'types': [self.topics[t][0]
                               for t in sorted(self.topics)]}, True)
        if service == '/rosapi/nodes':
            return ({'nodes': sorted(FAKE_NODES)}, True)
        if service == '/rosapi/node_details':
            node = args.get('node', '')
            return ({'subscribing': [], 'services': [],
                     'publishing': FAKE_NODES.get(node, [])}, True)
        if service == '/rosapi/topic_type':
            topic = args.get('topic', '')
            entry = self.topics.get(topic)
            return ({'type': entry[0] if entry else ''}, bool(entry))
        if service in ('/loadcell/tare', '/esp_driver_node/loadcell/tare'):
            with self.sim.lock:
                self.sim.mission.mixer_kg = 0.0
            return ({'success': True, 'message': 'tared (fake)'}, True)
        return ({'success': False,
                 'message': f'{service} is not implemented by '
                            'dashboard/fake_rosbridge.py'}, False)

    def _publish_loop(self) -> None:
        while self.open:
            now = time.monotonic()
            due = [(t, s) for t, s in list(self.subscribed.items())
                   if now >= s['next']]
            for topic, state in due:
                state['next'] = now + 1.0 / state['hz']
                _, _, build = self.topics[topic]
                try:
                    with self.sim.lock:
                        msg = build(topic)
                except Exception as exc:  # noqa: BLE001
                    print(f'[fake_rosbridge] {topic} failed: {exc}')
                    self.subscribed.pop(topic, None)
                    continue
                self.send_text(json.dumps({
                    'op': 'publish', 'topic': topic, 'msg': msg}))
            time.sleep(0.01)


class Handler(http.server.SimpleHTTPRequestHandler):
    """Static files, unless the request is a websocket upgrade."""

    sim: Simulation
    topics: dict
    sinks: dict

    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=HERE, **kwargs)

    def log_message(self, fmt, *args):
        """Silence. One line per map frame fetched is not useful output."""

    def do_GET(self):   # noqa: N802 - the base class's name
        if self.headers.get('Upgrade', '').lower() == 'websocket':
            return self.upgrade()
        return super().do_GET()

    def upgrade(self):
        key = self.headers.get('Sec-WebSocket-Key', '')
        if not key:
            self.send_error(400, 'no Sec-WebSocket-Key')
            return
        accept = base64.b64encode(
            hashlib.sha1((key + WS_GUID).encode()).digest()).decode()
        self.send_response(101, 'Switching Protocols')
        self.send_header('Upgrade', 'websocket')
        self.send_header('Connection', 'Upgrade')
        self.send_header('Sec-WebSocket-Accept', accept)
        self.end_headers()
        print('[fake_rosbridge] a page connected')
        Connection(self, self.sim, self.topics, self.sinks).serve()
        print('[fake_rosbridge] a page went away')


class Server(socketserver.ThreadingTCPServer):
    daemon_threads = True
    allow_reuse_address = True


def main() -> int:
    sim = Simulation()
    Handler.sim = sim
    Handler.topics = build_topics(sim)
    Handler.sinks = build_sinks(sim)
    print(f'[fake_rosbridge] {len(Handler.topics)} topics, '
          f'{len(Handler.sinks)} commandable')
    print(f'[fake_rosbridge] rosbridge on ws://localhost:{PORT}')
    print(f'[fake_rosbridge] pages on http://localhost:{PORT}/rviz.html')
    print('[fake_rosbridge] every value it serves is simulated')
    try:
        Server(('0.0.0.0', PORT), Handler).serve_forever()
    except KeyboardInterrupt:
        print('\n[fake_rosbridge] stopped')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
