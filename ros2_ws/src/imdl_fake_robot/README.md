# imdl_fake_robot — the whole ROS graph, with nothing plugged in

```bash
ros2 launch imdl_fake_robot fake_stack.launch.py
```

Twenty-eight nodes come up, publish the topics a real feed run publishes, and
drive a believable batch end to end in about two minutes. No robot, no lidar,
no Raspberry Pi, no ESP32, no Gazebo, no GPU.

It exists for the two web pages in `dashboard/`. They need a ROS graph to
develop against, and the graph they need is one that has the Create 3's
`/Team2/*` topics *and* the Nav2 parameters *and* the dispenser's valve and
load-cell topics — which no single existing launch file produces away from
the arena.

**Every number it publishes is invented.** `/silo/status` says so in
`provenance.source`, a node called `/imdl_fake_robot` sits in the graph
saying so, and both pages render that into a banner. Nothing here should ever
be mistaken for a run.

## What comes up

### The base — `/Team2/*`, the 26 topics a Create 3 publishes

| Node | Topics |
| --- | --- |
| `/Team2/robot_state` | `battery_state`, `imu`, `dock_status`, `kidnap_status`, `slip_status`, `stop_status`, `wheel_status`, `wheel_ticks`, `wheel_vels`, `mouse`, `interface_buttons`, `hazard_detection`, `ir_intensity`, `cliff_intensity`, `ir_opcode`, `robot_state/transition_event` |
| `/Team2/motion_control` | `odom`, `tf`; subscribes `cmd_vel`, `cmd_audio`, `cmd_lightring` |
| `/Team2/static_transform` | `tf_static` (and the global `/tf_static`), `static_transform/transition_event` |
| `/Team2/mobility_monitor` | `mobility_monitor/transition_event` |

`/rosout` and `/parameter_events` come free with rclpy, as they do on the
real robot; `/rosout` carries a heartbeat and every state change.

The `/Team2` sensor topics need `irobot_create_msgs`, which is an apt package
(it is in `docker/Dockerfile`). Without it those topics are **skipped**, the
startup log says so, and everything else still comes up — the valve and
load-cell work this package exists for does not need it.

### The lidar

`/sllidar_node` publishes `/scan_raw` by ray-casting the arena;
`/scan_timestamp_fixer` restamps it onto `/scan`. Both nodes exist so the
topic list matches `slam/launch/lidar.launch.py`.

### Nav2 and slam_toolbox — **with their real parameters**

The launch file reads `imdl_autonomy/config/nav2_params.yaml` and
`slam/config/slam_toolbox_params.yaml` and gives each node in them its real
name and its real parameters. 448 parameters across 14 nodes, so this works:

```bash
ros2 param list /planner_server
ros2 param get /amcl max_particles
ros2 param get /local_costmap/local_costmap footprint
```

Seven of those nodes also publish, because the pages need the output:

| Node | Publishes |
| --- | --- |
| `/map_server` | `/map` — the arena, latched |
| `/amcl` | `/amcl_pose`, and `/tf` (`map`→`odom`, plus `odom`→`base_link` relayed) |
| `/planner_server` | `/plan` |
| `/controller_server` | `/local_plan`, `/cmd_vel` |
| `/velocity_smoother` | `/cmd_vel_smoothed` |
| `/global_costmap/global_costmap` | `/global_costmap/costmap` |
| `/local_costmap/local_costmap` | `/local_costmap/costmap`, a 2 m window that follows the robot |

The rest — `/bt_navigator`, `/behavior_server`, `/smoother_server`,
`/collision_monitor`, `/slam_toolbox` — hold their parameters and nothing
else. **This package does not run Nav2.** The plan comes from an A* over the
fake arena in `arena.py`. Ask this stack to do something Nav2 does and it
will not do it; for that, use `imdl_simulation`, which runs the real thing.

Two parameters are not taken from the files:

- **`use_sim_time` is forced false.** The files set it true for Gazebo, and a
  node that believes it is on simulated time waits for a `/clock` nobody here
  publishes — every timer on it would stop.
- Anything with no inferable type (`null`, an empty list, a mixed list) is
  held as a JSON string so the parameter still exists, and the startup log
  names each one. On the current files there are none.

`/amcl` and `/slam_toolbox` are both up at once, which no real run does: one
localises against a saved map, the other builds one. Both are here because
both have parameters worth looking at.

### The dispenser — the hardware no simulation of a Create 3 has

| Node | Topics |
| --- | --- |
| `/valve_controller` | publishes `/valve1/angle`, `/valve2/angle`, `/valve3/angle`; subscribes `/valveN`, `/valveN/percent`, `/valveN/calib` |
| `/esp_driver_node` | publishes `/loadcell/weight`, `/loadcell/cells`, `/loadcell/raw`; subscribes `/mixer/motor_0`, `/mixer/motor_1`, `/door/position`, `/door/raw_us`; serves `/loadcell/tare` |
| `/silo_status` | publishes `/silo/status`; subscribes `/silo/gate_cmd`, `/silo/command` |
| `/state_machine` | `/state_machine/state` |
| `/landmark_mapper` | `/landmarks/state`, `/landmarks/markers` |
| `/dispenser_locator` | `/dispenser/status` |

Valve angles are interpolated out of the measured calibration in
`raspberry/data/valve_calibration.json`, the same way
`valve_controller.set_percent` does it — and two of the three channels close
at a *higher* angle than they open at, so nothing assumes a direction.

**There are three valves and four silos.** The hardware has three PCA9685
servos plus the ESP32's door servo, so the fourth silo is dispensed through
`/door/position`, in 0..1 rather than 0..100 %. A `valve4` would cost
somebody an afternoon looking for it on the Pi.

## Parameters in a browser: `/param_snapshot`

A browser cannot read ROS 2 parameters. Parameters stopped being global when
ROS 1 did; there is no parameter server left to ask, and rosbridge's
`rosapi/get_param` reads *rosapi's own* parameters. So a node has to walk the
graph and ask each node itself:

```bash
ros2 run imdl_fake_robot param_snapshot
ros2 topic echo /param_snapshot --once
```

It publishes every node's parameters as one latched `std_msgs/String` of
JSON, every 5 seconds, grouped into the stacks a human thinks in. **This is
not part of the fake** — run it next to the real Nav2 and the page shows the
real robot's real parameters. It is in this package only because this is
where it was needed first.

A node that stops answering keeps its last values in the snapshot, flagged,
rather than blanking a panel; after three failures it is left alone until it
reappears in the graph.

## Driving it

The run cycles by itself: navigate to a silo, open its outlet, dispense to
target, move on, mix, restart. It also takes commands:

```bash
# open S1's gate 70% by hand -- the batch hands over to you
ros2 topic pub --once /silo/gate_cmd std_msgs/msg/String \
    '{data: "{\"id\": \"S1\", \"gate_open_pct\": 70}"}'

# the E-stop: stops, shuts every outlet, drops the batch, and picks itself
# up again rather than needing a restart
ros2 topic pub --once /Team2/cmd_vel geometry_msgs/msg/Twist '{}'

# drive it by hand for a moment; the run waits rather than fighting you
ros2 topic pub -r 10 /Team2/cmd_vel geometry_msgs/msg/Twist \
    '{linear: {x: 0.15}, angular: {z: 0.3}}'

ros2 topic pub --once /silo/command std_msgs/msg/String '{data: "{\"action\": \"close_all\"}"}'
ros2 topic pub --once /silo/command std_msgs/msg/String '{data: "{\"action\": \"refill\", \"id\": \"S4\"}"}'
ros2 service call /loadcell/tare std_srvs/srv/Trigger
```

## Launch arguments

| Argument | Default | Meaning |
| --- | --- | --- |
| `robot_namespace` | `Team2` | namespace for the base topics |
| `nav2_params_file` | `imdl_autonomy/config/nav2_params.yaml` | parameters the fake Nav2 holds |
| `slam_params_file` | `slam/config/slam_toolbox_params.yaml` | parameters the fake slam_toolbox holds |
| `silos_file` | `imdl_autonomy/config/silos.yaml` | the installation the batch works through |
| `seed` | `7` | load-cell noise seed; the same seed is the same run |
| `rosbridge` | `false` | also start `rosbridge_server` and `rosapi` on port 9090 |
| `param_snapshot` | `true` | also run the parameter walker |

For the web pages:

```bash
sudo apt install ros-humble-rosbridge-suite
ros2 launch imdl_fake_robot fake_stack.launch.py rosbridge:=true
# then open dashboard/rviz.html
```

## The arena

It is **not** `maps/arena_map.pgm`. That map is 45×47 cells — 2.25 m by
2.35 m — and the silo row in `silos.yaml` runs out to x = 1.95, well outside
it. A fake that loaded the real map would show the robot driving through
blank unknown space for most of a batch, which is a worse rehearsal than an
arena that contains the installation.

So the arena is synthetic: 6 m × 5 m, walled, with the configured silos
stamped into it as solids, two cattle pens and a roof post for the planner to
go round. The resolution (0.05 m) and the trinary occupancy convention are
the real ones, so no consumer can tell by the message.

## What is simulated honestly, and what is not

- **The load cell drives everything.** Opening an outlet only lets weight
  into the mixer; `dispensed_kg` is then read back *off the weight*. So the
  fake exercises the real attribution rules in `silo_tracking.py` rather than
  agreeing with them by construction. Weight gained with no outlet open is
  reported as `unattributed_kg`, not credited; two gates open at once sets
  `ambiguous_attribution`.
- **The base does not drift**, so `map`→`odom` is identity and AMCL's
  covariance is a plausible converged constant. A real Create 3 drifts, which
  is the whole reason AMCL exists. This fake cannot rehearse a localisation
  failure.
- **No hazards are invented.** `hazard_detection` is an empty vector. A fake
  bump would be read by the state machine as a real one; publish one yourself
  if you want to rehearse it.
- **IR intensities are derived from the arena**, not from a random number, so
  driving at a wall makes them climb.

## Layout

| File | What |
| --- | --- |
| `arena.py` | the grid, the ray cast, the costmap inflation, the A* — pure Python, no rclpy |
| `mission.py` | the batch as a `step(dt)` stepper, and the hardware description — pure Python |
| `params.py` | reading a Nav2 parameter file the way ROS reads it, and the node grouping |
| `fake_stack.py` | all the nodes, in one process |
| `param_snapshot.py` | the graph walker; works against the real robot |

The two pure modules are where the logic lives, and they have 68 tests:

```bash
colcon test --packages-select imdl_fake_robot
# or, from the top of the repository:
pytest ros2_ws/src/imdl_fake_robot/test
```

`test_params.py` opens the real `nav2_params.yaml` and
`slam_toolbox_params.yaml`, so a change to either that the fake could not
host fails a test instead of showing up as an empty panel in front of an
audience.

## No ROS at all

`dashboard/fake_rosbridge.py` serves the pages and speaks the rosbridge
websocket protocol using only the standard library, running the same
`arena.py` and `mission.py`:

```bash
python3 dashboard/fake_rosbridge.py
# http://localhost:9090/rviz.html
```

There is no ROS graph behind it — `ros2 topic echo` sees nothing, and the
only consumer is a browser. It is for a laptop with Python and nothing else,
which is the difference between demoing and not demoing when the arena
network is down.
