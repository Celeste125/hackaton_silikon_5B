#!/usr/bin/env python3
"""Publish every node's parameters as one JSON topic.

A browser cannot read ROS 2 parameters. rosbridge's ``rosapi`` has
``/rosapi/get_param``, but in ROS 2 that reads *rosapi's own* parameters --
parameters stopped being global when ROS 1 did, and there is no parameter
server left to ask. So anything that wants to show how Nav2 is configured has
to have a node walk the graph and ask each node itself.

That is this. It lists nodes, calls ``list_parameters`` and ``get_parameters``
on each, and publishes the lot on ``/param_snapshot`` as a latched
``std_msgs/String`` holding JSON. A page subscribes once and gets everything,
including from nodes it has never heard of.

This is not part of the fake. It works against the real robot exactly as it
works here, and that is the point: the RViz page shows the real Nav2's real
parameters when it is pointed at the real Nav2.

    ros2 run imdl_fake_robot param_snapshot
    ros2 topic echo /param_snapshot --once

Payload::

    {
      "stamp": 1761500000.0,
      "nodes": {
        "/planner_server": {
          "parameters": {"GridBased.plugin": "nav2_smac_planner/SmacPlanner2D"},
          "types": {"GridBased.plugin": "string"},
          "error": null
        }
      },
      "unreachable": ["/some_node_that_did_not_answer"],
      "groups": {"nav2": ["/planner_server", ...], "slam": [...], ...}
    }

``groups`` is a convenience for the page, not a fact about ROS: it sorts the
node names into the stacks a human thinks in -- nav2, slam, base, dispenser --
by prefix. A node it does not recognise lands in ``other`` rather than being
dropped.
"""

from __future__ import annotations

import json
import time

import rclpy
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters, ListParameters
from rclpy.callback_groups import (
    MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup,
)
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy,
)
from std_msgs.msg import String

from .params import BORING_NODES, group_of

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     history=HistoryPolicy.KEEP_LAST)

TYPE_NAMES = {
    ParameterType.PARAMETER_NOT_SET: 'not set',
    ParameterType.PARAMETER_BOOL: 'bool',
    ParameterType.PARAMETER_INTEGER: 'int',
    ParameterType.PARAMETER_DOUBLE: 'double',
    ParameterType.PARAMETER_STRING: 'string',
    ParameterType.PARAMETER_BYTE_ARRAY: 'byte[]',
    ParameterType.PARAMETER_BOOL_ARRAY: 'bool[]',
    ParameterType.PARAMETER_INTEGER_ARRAY: 'int[]',
    ParameterType.PARAMETER_DOUBLE_ARRAY: 'double[]',
    ParameterType.PARAMETER_STRING_ARRAY: 'string[]',
}


def value_of(parameter_value) -> object:
    """A ``ParameterValue`` as something ``json.dumps`` will take."""
    kind = parameter_value.type
    if kind == ParameterType.PARAMETER_BOOL:
        return bool(parameter_value.bool_value)
    if kind == ParameterType.PARAMETER_INTEGER:
        return int(parameter_value.integer_value)
    if kind == ParameterType.PARAMETER_DOUBLE:
        return float(parameter_value.double_value)
    if kind == ParameterType.PARAMETER_STRING:
        return str(parameter_value.string_value)
    if kind == ParameterType.PARAMETER_BOOL_ARRAY:
        return [bool(v) for v in parameter_value.bool_array_value]
    if kind == ParameterType.PARAMETER_INTEGER_ARRAY:
        return [int(v) for v in parameter_value.integer_array_value]
    if kind == ParameterType.PARAMETER_DOUBLE_ARRAY:
        return [float(v) for v in parameter_value.double_array_value]
    if kind == ParameterType.PARAMETER_STRING_ARRAY:
        return [str(v) for v in parameter_value.string_array_value]
    if kind == ParameterType.PARAMETER_BYTE_ARRAY:
        return [int(v) for v in parameter_value.byte_array_value]
    return None


class ParamSnapshot(Node):
    """Walk the graph on a timer and publish what every node is set to."""

    def __init__(self):
        super().__init__('param_snapshot')
        self.declare_parameter('period_s', 5.0)
        self.declare_parameter('service_timeout_s', 1.5)
        self.declare_parameter('topic', '/param_snapshot')
        # Asking a node that is busy or wedged costs service_timeout_s every
        # cycle. Once a node has failed this many times in a row it is listed
        # as unreachable and left alone until it next appears in the graph.
        self.declare_parameter('give_up_after', 3)

        self.publisher = self.create_publisher(
            String, str(self.get_parameter('topic').value), LATCHED)
        self.failures: dict[str, int] = {}
        self.cache: dict[str, dict] = {}
        # The walk blocks on service calls, and the responses to those calls
        # arrive on callbacks of their own. Put the clients in a reentrant
        # group and the timer in a group of its own, or the timer callback
        # holds the lock the response needs and every call times out.
        self.clients_group = ReentrantCallbackGroup()
        self.create_timer(float(self.get_parameter('period_s').value),
                          self.publish_snapshot,
                          callback_group=MutuallyExclusiveCallbackGroup())
        self.get_logger().info(
            'publishing every node\'s parameters on '
            f'{self.get_parameter("topic").value} every '
            f'{self.get_parameter("period_s").value} s')

    # ------------------------------------------------------------ the walk

    def publish_snapshot(self) -> None:
        timeout = float(self.get_parameter('service_timeout_s').value)
        give_up = int(self.get_parameter('give_up_after').value)

        live = set()
        for name, namespace in self.get_node_names_and_namespaces():
            qualified = (f'{namespace.rstrip("/")}/{name}'
                         if namespace != '/' else f'/{name}')
            if (qualified.endswith(BORING_NODES)
                    or qualified == self.get_fully_qualified_name()):
                continue
            live.add(qualified)

        nodes: dict[str, dict] = {}
        unreachable: list[str] = []
        for qualified in sorted(live):
            if self.failures.get(qualified, 0) >= give_up:
                unreachable.append(qualified)
                # Keep whatever was read before it went quiet, flagged, so a
                # page does not blank a panel because one node is wedged.
                if qualified in self.cache:
                    nodes[qualified] = dict(self.cache[qualified],
                                            error='stopped answering')
                continue
            entry = self.read_node(qualified, timeout)
            if entry.get('error'):
                self.failures[qualified] = self.failures.get(qualified, 0) + 1
                if qualified in self.cache:
                    entry = dict(self.cache[qualified], error=entry['error'])
            else:
                self.failures.pop(qualified, None)
                self.cache[qualified] = entry
            nodes[qualified] = entry

        # Anything that has left the graph should leave the snapshot with it.
        for gone in set(self.cache) - live:
            self.cache.pop(gone, None)
            self.failures.pop(gone, None)

        groups: dict[str, list[str]] = {}
        for qualified in nodes:
            groups.setdefault(group_of(qualified), []).append(qualified)

        self.publisher.publish(String(data=json.dumps({
            'stamp': time.time(),
            'nodes': nodes,
            'unreachable': unreachable,
            'groups': {k: sorted(v) for k, v in sorted(groups.items())},
        })))

    def read_node(self, qualified: str, timeout: float) -> dict:
        try:
            names = self.call(ListParameters,
                              f'{qualified}/list_parameters',
                              ListParameters.Request(depth=0, prefixes=[]),
                              timeout)
        except TimeoutError as exc:
            return {'parameters': {}, 'types': {}, 'error': str(exc)}
        if names is None:
            return {'parameters': {}, 'types': {},
                    'error': 'list_parameters returned nothing'}

        wanted = sorted(names.result.names)
        if not wanted:
            return {'parameters': {}, 'types': {}, 'error': None}

        parameters: dict[str, object] = {}
        types: dict[str, str] = {}
        # get_parameters takes a list, but a node with 600 parameters can
        # exceed the default service message size, so ask in batches.
        for start in range(0, len(wanted), 60):
            batch = wanted[start:start + 60]
            try:
                got = self.call(GetParameters,
                                f'{qualified}/get_parameters',
                                GetParameters.Request(names=batch), timeout)
            except TimeoutError as exc:
                return {'parameters': parameters, 'types': types,
                        'error': str(exc)}
            if got is None:
                continue
            for key, parameter_value in zip(batch, got.values):
                parameters[key] = value_of(parameter_value)
                types[key] = TYPE_NAMES.get(parameter_value.type, 'unknown')
        return {'parameters': parameters, 'types': types, 'error': None}

    def call(self, kind, service: str, request, timeout: float):
        """One blocking service call, cleaned up afterwards.

        A client per call rather than a cached one: nodes come and go, and a
        client held onto a node that has died keeps a stale endpoint in the
        graph. Creating one costs microseconds next to the call itself.
        """
        client = self.create_client(kind, service,
                                    callback_group=self.clients_group)
        try:
            if not client.wait_for_service(timeout_sec=timeout):
                raise TimeoutError(f'{service} did not appear')
            future = client.call_async(request)
            deadline = time.monotonic() + timeout
            while not future.done() and time.monotonic() < deadline:
                time.sleep(0.005)
            if not future.done():
                future.cancel()
                raise TimeoutError(f'{service} did not answer in {timeout} s')
            return future.result()
        finally:
            self.destroy_client(client)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ParamSnapshot()
        # Multi-threaded, because publish_snapshot blocks on service calls and
        # a single-threaded executor would be spinning the very callbacks the
        # responses arrive on -- the call would deadlock against its own timer.
        executor = MultiThreadedExecutor(num_threads=4)
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
