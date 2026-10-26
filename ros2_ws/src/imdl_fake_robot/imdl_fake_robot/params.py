"""Read a Nav2-style parameter file the way Nav2 reads it.

The point of this module is that the fake stack declares the *real*
parameters. ``nav2_params.yaml`` and ``slam_toolbox_params.yaml`` are loaded
and handed to nodes carrying the real node names, so ``ros2 param list
/planner_server`` and ``ros2 param get /amcl max_particles`` answer with the
values a real run would have used. A fake that invented plausible-looking
parameters would be a second place for them to drift from the ones Nav2 is
launched with, and the whole reason to look at a parameter is to find out
what the robot is actually configured to do.

The file format is ROS 2's own:

    node_name:
      ros__parameters:
        some_param: 1.0
        PluginName:
          plugin: some/Plugin

    namespace:
      node_name:
        ros__parameters:
          ...

Nested maps under ``ros__parameters`` are not structure -- ROS flattens them
to dotted names, so ``GridBased.plugin`` is the parameter and ``GridBased``
is not. This module does the same flattening, which is why the page can show
the tree back as a tree without having to guess where to split.
"""

from __future__ import annotations

from typing import Any

#: The key ROS 2 reserves inside a parameter file.
PARAMS_KEY = 'ros__parameters'


def flatten_params(block: dict, prefix: str = '') -> dict[str, Any]:
    """Turn one ``ros__parameters`` block into dotted name -> value."""
    flat: dict[str, Any] = {}
    for key, value in block.items():
        name = f'{prefix}{key}'
        if isinstance(value, dict):
            flat.update(flatten_params(value, f'{name}.'))
        else:
            flat[name] = value
    return flat


def parse_param_document(doc: dict) -> dict[str, dict[str, Any]]:
    """Map fully-qualified node name -> flat parameters.

    Keys come back the way ROS names the node, with a leading slash and the
    namespace included: ``/amcl``, ``/local_costmap/local_costmap``. A
    wildcard entry (``/**``) keeps its name, since that is what it is.
    """
    nodes: dict[str, dict[str, Any]] = {}
    for key, value in (doc or {}).items():
        if not isinstance(value, dict):
            continue
        if PARAMS_KEY in value:
            nodes[_qualify(key)] = flatten_params(value[PARAMS_KEY] or {})
            continue
        # One level of namespace, which is how Nav2 writes the costmaps.
        for inner_key, inner in value.items():
            if isinstance(inner, dict) and PARAMS_KEY in inner:
                nodes[_qualify(f'{key}/{inner_key}')] = flatten_params(
                    inner[PARAMS_KEY] or {})
    return nodes


def _qualify(name: str) -> str:
    return name if name.startswith('/') else f'/{name}'


def split_node_name(qualified: str) -> tuple[str, str]:
    """``/local_costmap/local_costmap`` -> (``/local_costmap``, ``local_costmap``).

    rclpy wants the namespace and the bare name separately, and gets upset
    about a trailing slash on the root namespace.
    """
    trimmed = qualified.lstrip('/')
    if '/' not in trimmed:
        return ('/', trimmed)
    namespace, _, name = trimmed.rpartition('/')
    return (f'/{namespace}', name)


def declarable(value: Any) -> bool:
    """Whether rclpy can infer a parameter type from this value.

    rclpy infers from the Python value, and there are three shapes it cannot:
    ``None``, an empty list (no element to look at) and a list of mixed
    types. All three appear in real parameter files, so they are detected
    here and reported by the caller rather than taking the stack down on
    startup.
    """
    if value is None:
        return False
    if isinstance(value, (bool, int, float, str, bytes)):
        return True
    if isinstance(value, (list, tuple)):
        if not value:
            return False
        kinds = {bool if isinstance(v, bool) else type(v) for v in value}
        if len(kinds) > 1:
            # int and float together is still a double array to ROS.
            return kinds <= {int, float}
        return next(iter(kinds)) in (bool, int, float, str, bytes)
    return False


#: Which stack a node belongs to, by exact name or by namespace. The first
#: match wins, so the costmaps land in nav2 before anything else gets a
#: chance at them. This is a convenience for a display, not a fact about
#: ROS -- a node nobody listed lands in 'other' rather than being dropped.
GROUPS: tuple[tuple[str, tuple[str, ...]], ...] = (
    ('nav2', (
        '/amcl', '/bt_navigator', '/controller_server', '/planner_server',
        '/smoother_server', '/behavior_server', '/behaviour_server',
        '/velocity_smoother', '/collision_monitor', '/map_server',
        '/waypoint_follower', '/lifecycle_manager', '/global_costmap',
        '/local_costmap', '/docking_server', '/twist_mux',
        '/bt_navigator_navigate_to_pose_rclcpp_node',
        '/bt_navigator_navigate_through_poses_rclcpp_node',
    )),
    ('slam', ('/slam_toolbox', '/sllidar_node', '/scan_timestamp_fixer',
              '/odom_tf_republisher', '/localization_guard')),
    ('base', ('/Team2', '/motion_control', '/robot_state',
              '/static_transform', '/mobility_monitor', '/system_health')),
    ('dispenser', ('/valve_controller', '/esp_driver_node', '/loadcell_node',
                   '/mixer_motor_node', '/silo_status', '/dispenser_locator',
                   '/state_machine')),
    ('perception', ('/landmark_mapper', '/landmark_detector', '/webcam',
                    '/v4l2_camera', '/camera_coverage', '/object_approach')),
    ('tooling', ('/param_snapshot', '/imdl_fake_robot', '/fake_director',
                 '/rosbridge_websocket', '/rosapi')),
)

#: Nodes whose parameters are never worth a snapshot: every node has them,
#: they are not configuration, and listing them triples the payload.
BORING_NODES = ('/transform_listener_impl',)


def group_of(node_name: str) -> str:
    for group, prefixes in GROUPS:
        if any(node_name == prefix or node_name.startswith(prefix + '/')
               for prefix in prefixes):
            return group
    return 'other'


def type_name(value: Any) -> str:
    """The name ROS 2 gives this value's parameter type.

    ``bool`` is checked before ``int`` on purpose: in Python a bool *is* an
    int, and a bool parameter reported as an int would be shown as 1 and 0.
    """
    if isinstance(value, bool):
        return 'bool'
    if isinstance(value, int):
        return 'int'
    if isinstance(value, float):
        return 'double'
    if isinstance(value, str):
        return 'string'
    if isinstance(value, (list, tuple)):
        if not value:
            return 'not set'
        return type_name(value[0]) + '[]'
    return 'unknown'


def load_param_file(path: str) -> dict[str, dict[str, Any]]:
    """``parse_param_document`` over a file on disk."""
    import yaml  # ROS always has it; imported here so the parsing is testable

    with open(path, encoding='utf-8') as handle:
        return parse_param_document(yaml.safe_load(handle))
