"""Publish /silo/status: what each silo has dispensed, from the mixer scale.

This is the bookkeeping between the load cell and anything that wants to show
or reason about silos -- the dashboard in dashboard/, a state machine deciding
when a leg is done, a log of what each cow group was actually fed.

    ros2 launch imdl_autonomy silo_status.launch.py
    ros2 topic echo /silo/status

What it subscribes to:

    /loadcell/weight    std_msgs/Float32    total kg in the mixer
    /silo/gate_cmd      std_msgs/String     {"id": "S1", "gate_open_pct": 70}
    /silo/command       std_msgs/String     {"action": "reset_batch"}

and it publishes /silo/status, a std_msgs/String of JSON, at status_hz.

It does not move a gate. No gate actuator exists on this robot yet, so this
node only *records* what was commanded, because the commanded opening is what
tells it which silo to credit the next kilogram to. When a gate driver is
built it should subscribe to the same /silo/gate_cmd, and this node needs no
change -- though at that point the driver should also publish the opening it
actually achieved, and the 'gate_open_pct' provenance here should stop saying
'commanded'.

The levels it reports are a configured start level minus what has come out
since. Nothing on this robot measures how full a silo is, so after a refill
somebody has to say so:

    ros2 topic pub --once /silo/command std_msgs/msg/String \\
        '{data: "{\\"action\\": \\"refill\\", \\"id\\": \\"S1\\"}"}'
"""

from __future__ import annotations

import json
import os

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float32, String
import yaml

from imdl_autonomy.silo_tracking import DispenseTracker, specs_from_config


DEFAULT_CONFIG = os.path.join('config', 'silos.yaml')


class SiloStatusNode(Node):

    def __init__(self) -> None:
        super().__init__('silo_status')

        self.declare_parameter('silo_config', '')
        self.declare_parameter('weight_topic', '/loadcell/weight')
        self.declare_parameter('gate_cmd_topic', '/silo/gate_cmd')
        self.declare_parameter('command_topic', '/silo/command')
        self.declare_parameter('status_topic', '/silo/status')
        self.declare_parameter('status_hz', 5.0)

        config_path = self._config_path()
        with open(config_path, 'r', encoding='utf-8') as handle:
            config = yaml.safe_load(handle)
        specs, batch_name = specs_from_config(config)
        self.tracker = DispenseTracker(specs, batch_name=batch_name)

        status_topic = self.get_parameter('status_topic').value
        self.status_pub = self.create_publisher(String, status_topic, 10)

        self.create_subscription(
            Float32, self.get_parameter('weight_topic').value, self.on_weight, 10)
        self.create_subscription(
            String, self.get_parameter('gate_cmd_topic').value, self.on_gate_cmd, 10)
        self.create_subscription(
            String, self.get_parameter('command_topic').value, self.on_command, 10)

        hz = max(0.5, float(self.get_parameter('status_hz').value))
        self.create_timer(1.0 / hz, self.publish_status)

        self.get_logger().info(
            f'{len(specs)} silos from {config_path}; '
            f'publishing {status_topic} at {hz:g} Hz'
        )
        self.get_logger().warn(
            'Gate openings are commanded, not measured, and silo levels are '
            'estimates: no gate feedback or level sensor exists on this robot.'
        )

    def _config_path(self) -> str:
        override = str(self.get_parameter('silo_config').value or '').strip()
        if override:
            return os.path.expanduser(override)
        return os.path.join(
            get_package_share_directory('imdl_autonomy'), DEFAULT_CONFIG)

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    # ------------------------------------------------------------ callbacks

    def on_weight(self, msg: Float32) -> None:
        self.tracker.update_weight(float(msg.data), self._now())

    def on_gate_cmd(self, msg: String) -> None:
        payload = self._parse(msg, 'gate command')
        if payload is None:
            return
        silo_id = str(payload.get('id', ''))
        try:
            open_pct = float(payload.get('gate_open_pct', 0.0))
        except (TypeError, ValueError):
            self.get_logger().warn(f'gate command with no usable opening: {msg.data!r}')
            return
        if not self.tracker.command_gate(silo_id, open_pct, self._now()):
            self.get_logger().warn(f'gate command for unknown silo {silo_id!r}')
            return
        self.get_logger().info(f'{silo_id} gate commanded to {open_pct:g}%')
        self.publish_status()

    def on_command(self, msg: String) -> None:
        payload = self._parse(msg, 'command')
        if payload is None:
            return
        action = str(payload.get('action', ''))
        now = self._now()

        if action == 'reset_batch':
            self.tracker.reset_batch(now, batch_name=payload.get('name'))
            self.get_logger().info(f'batch reset: {self.tracker.batch_name}')
        elif action in ('close_all', 'e_stop', 'return_to_dock'):
            # Driving the robot is somebody else's job; shutting the gates
            # before it drives off is this node's.
            self.tracker.close_all_gates(now)
            self.get_logger().info(f'all gates closed ({action})')
        elif action == 'refill':
            silo_id = str(payload.get('id', ''))
            if not self.tracker.refill(silo_id, now):
                self.get_logger().warn(f'refill for unknown silo {silo_id!r}')
                return
            start_kg = self.tracker.silos[silo_id].spec.start_kg
            self.get_logger().info(
                f'{silo_id} marked refilled to its configured start level '
                f'of {start_kg:g} kg')
        elif action == 'fault':
            silo_id = str(payload.get('id', ''))
            if not self.tracker.set_fault(silo_id, bool(payload.get('fault', True))):
                self.get_logger().warn(f'fault for unknown silo {silo_id!r}')
                return
        else:
            self.get_logger().warn(f'unknown command action {action!r}')
            return
        self.publish_status()

    def _parse(self, msg: String, what: str) -> dict | None:
        try:
            payload = json.loads(msg.data)
        except (ValueError, TypeError):
            self.get_logger().warn(f'{what} is not JSON: {msg.data!r}')
            return None
        if not isinstance(payload, dict):
            self.get_logger().warn(f'{what} is not a JSON object: {msg.data!r}')
            return None
        return payload

    # -------------------------------------------------------------- output

    def publish_status(self) -> None:
        snapshot = self.tracker.snapshot(self._now())
        self.status_pub.publish(String(data=json.dumps(snapshot)))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SiloStatusNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
