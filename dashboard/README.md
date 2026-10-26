# Feed Ops — the two browser pages

Two single HTML files. No build step, no npm.

| File | What it is for |
| --- | --- |
| [`index.html`](index.html) | **the operator view**: the silos, the batch, the camera. For somebody running a feed run. |
| [`rviz.html`](rviz.html) | **the engineering view**: an RViz-shaped render of the graph, plus the Nav2 and slam_toolbox parameters, the valve angles and the load cell. For somebody debugging one. |

Both talk to the robot over rosbridge and nothing else, and both run with no
robot at all — see [Without a robot](#without-a-robot).

---

# index.html — operator dashboard

Open `dashboard/index.html` in a browser and it runs.

It shows, in one view:

- **every silo** — feed type, level, **whether its gate is open and how far**,
  flow rate, and how much it has dispensed into the mixer so far;
- **the map** — the occupancy grid, the robot, the laser scan, the inflation
  layer, and the global and local plans;
- **the live camera**, top right, with the landmark detector's box on it;
- **the batch** — the ration recipe, what has been loaded, mixer weight off the
  load cells, mixer motor duty, and the state machine's current state.

## Running it

### Against the real robot

The page talks ROS 2 over **rosbridge**, which is not started by any of this
repository's launch files. Start it next to Nav2, on the laptop:

```bash
sudo apt install ros-humble-rosbridge-suite
ros2 launch rosbridge_server rosbridge_websocket_launch.xml
```

Then open the page and point it at that websocket:

```
dashboard/index.html?ros=ws://localhost:9090
```

Inside the Docker container, rosbridge's port has to be published
(`-p 9090:9090` in `docker/run.sh`) before a browser on the host can reach it.

### Camera

Two ways, in order of preference:

1. **web_video_server** — lower latency, and it does not push every frame
   through the websocket:
   ```bash
   sudo apt install ros-humble-web-video-server
   ros2 run web_video_server web_video_server
   ```
   ```
   dashboard/index.html?ros=ws://localhost:9090&video=http://localhost:8080/stream?topic=/webcam/image_raw
   ```
2. **Nothing extra** — the page subscribes to
   `/webcam/image_raw/compressed` over rosbridge. That needs the republisher,
   since `v4l2_camera` in `perception/launch/webcam.launch.py` publishes raw:
   ```bash
   ros2 run image_transport republish raw compressed \
     --ros-args -r in:=/webcam/image_raw -r out/compressed:=/webcam/image_raw/compressed
   ```

### Without a robot

There are two ways, and they are for different things.

**1. A fake ROS graph** — `imdl_fake_robot`. Twenty-eight nodes, every topic
a real run publishes, the real Nav2 and slam_toolbox parameters, and a batch
that drives itself end to end. This is what both pages are developed against,
and the only one of the two that `rviz.html` can use:

```bash
ros2 launch imdl_fake_robot fake_stack.launch.py rosbridge:=true
```

**No ROS installed at all?** The same simulation, served over the rosbridge
protocol by the standard library:

```bash
python3 dashboard/fake_rosbridge.py
# then open http://localhost:9090/rviz.html  (or /index.html)
```

See [`ros2_ws/src/imdl_fake_robot/README.md`](../ros2_ws/src/imdl_fake_robot/README.md).

**2. `index.html`'s own demo mode.** Open the file with no arguments, or with
`?demo=1`, and it runs a simulated barn in JavaScript: six silos, a robot
working down the row, gates opening and tapering shut as each target weight is
reached. It needs no server at all, which is its whole point — double-click
the file and it works.

Whichever it is, the pill above the map says **Simulated data** — neither page
ever dresses simulated numbers up as live ones.

The demo scenery is demo-only. Once a real rosbridge answers, the barn, the
pens and the drawn camera view are gone: the map shows whatever `/map`
reports and nothing if it reports nothing, and the camera panel reads **NO
SIGNAL** rather than drawing a silo nobody photographed.

## Topics it reads

| Topic | Type | Used for |
| --- | --- | --- |
| `/silo/status` | `std_msgs/String` (JSON) | the whole silo panel — from `imdl_autonomy silo_status`, see below |
| `/loadcell/weight` | `std_msgs/Float32` | mixer load, batch progress |
| `/mixer/motor_0`, `/mixer/motor_1` | `std_msgs/Float32` | mixer duty readout |
| `/state_machine/state` | `std_msgs/String` | the state under the robot marker |
| `/amcl_pose` | `geometry_msgs/PoseWithCovarianceStamped` | robot pose |
| `/map` | `nav_msgs/OccupancyGrid` | map background |
| `/scan` | `sensor_msgs/LaserScan` | red scan points, inflation halo |
| `/plan`, `/local_plan` | `nav_msgs/Path` | green and yellow paths |
| `/landmarks/state` | `std_msgs/String` (JSON) | fused landmark markers |
| `/dispenser/status` | `std_msgs/String` | which range source located the dispenser |
| `/webcam/image_raw/compressed` | `sensor_msgs/CompressedImage` | camera panel |

Everything is best-effort. A topic nobody publishes simply never fires, and
the panel it feeds keeps its last value with a stale timestamp.

It publishes only on the three buttons: `/silo/gate_cmd`, `/silo/command`,
and a zero `Twist` on `/Team2/cmd_vel` for the E-stop.

## `/silo/status`

Published by **`imdl_autonomy silo_status`**, which turns the mixer's single
load cell into per-silo dispensed weights:

```bash
ros2 launch imdl_autonomy silo_status.launch.py
ros2 topic echo /silo/status
```

It needs one of the two load cell drivers running (`loadcell_wrapper
loadcell_node` on the Pi's own GPIO, or `mixer_esp_driver esp_driver_node`
over the ESP32). Tare the mixer before a batch, or whatever is already in the
bowl counts as the first silo's delivery:

```bash
ros2 service call /loadcell/tare std_srvs/srv/Trigger
```

Which silos exist, where they stand and what the ration owes each one comes
from `ros2_ws/src/imdl_autonomy/config/silos.yaml`. **The positions in it are
placeholders** — measure them in the map frame before trusting where the
silos are drawn.

A `std_msgs/String` carrying JSON, at `status_hz` (5 Hz by default):

```json
{
  "active": "S1",
  "batch": { "name": "Morning ration · Pen A", "target_kg": 16.9 },
  "silos": [
    {
      "id": "S1",
      "name": "Silo 1",
      "feed": "silage",
      "x": 1.5, "y": 6.25,
      "fill_pct": 86.0,
      "capacity_kg": 240.0,
      "gate_open_pct": 70.0,
      "flow_kgps": 0.40,
      "dispensed_kg": 2.57,
      "target_kg": 6.0,
      "state": "dispensing",
      "drawn_since_refill_kg": 2.57,
      "temp_c": 18.4
    }
  ],
  "provenance": {
    "gate_open_pct": "commanded",
    "fill_pct": "estimated: configured start level minus dispensed",
    "dispensed_kg": "load cell",
    "weight_stale": false,
    "ambiguous_attribution": false,
    "unattributed_kg": 0.0
  }
}
```

- `x`, `y` are in the **map frame**, so the silo is drawn where it stands.
- `feed` is one of `silage`, `maize`, `concentrate`, `mineral`, `straw`,
  `water`; it only picks the colour. An unknown value falls back to `silage`.
- `state` is one of `dispensing`, `queued`, `done`, `idle`, `low`, `fault`.
- `gate_open_pct` is the opening, 0–100. It drives the gate bar in the list,
  the mouth under the hopper on the map, and the falling-feed animation.

Fields other than `id` may be omitted; each has a documented default in
`applySiloStatus()` in `index.html`.

### What is measured and what is not

`provenance` is the important block, and the dashboard renders it rather than
hiding it. Only two of the numbers on this page come off a sensor:

- **`dispensed_kg` and `flow_kgps` are measured.** The mixer gains weight
  while a gate is open, and that gain is credited to the silo whose gate it
  is. The tracker anchors to the weight at the moment the gate opened rather
  than integrating deltas, so load-cell noise does not accumulate over a long
  leg.
- **`gate_open_pct` is commanded, not measured.** No gate actuator or
  feedback exists on this robot yet. `silo_status` records what was asked for
  on `/silo/gate_cmd`, because that is what tells it which silo to credit. If
  a gate jams half shut, nothing here will know.
- **`fill_pct` is an estimate**: the configured `start_kg` minus everything
  drawn since the last refill. There is no level sensor. After refilling, say
  so, or the estimate stays low forever:
  ```bash
  ros2 topic pub --once /silo/command std_msgs/msg/String \
      '{data: "{\"action\": \"refill\", \"id\": \"S1\"}"}'
  ```
- **`ambiguous_attribution`** goes true when more than one gate is open at
  once. One scale cannot tell two feeds apart, so the split is apportioned by
  commanded opening — a guess, and the dashboard says so in an amber strip.
- **`unattributed_kg`** is weight the mixer gained with no gate open: someone
  leaning on it, or a knock. It is reported rather than silently credited.

### Commands it accepts

| Topic | Payload | Effect |
| --- | --- | --- |
| `/silo/gate_cmd` | `{"id": "S1", "gate_open_pct": 70}` | records the opening; feed from now on is credited to S1 |
| `/silo/command` | `{"action": "reset_batch", "name": "…"}` | new ration: dispensed totals to zero, levels untouched |
| `/silo/command` | `{"action": "close_all"}` | all gates shut, totals kept |
| `/silo/command` | `{"action": "refill", "id": "S1"}` | S1 is back at its configured start level |
| `/silo/command` | `{"action": "fault", "id": "S1", "fault": true}` | flag a silo as faulted |

The dashboard's three buttons publish the first two of these, plus a zero
`Twist` on `/Team2/cmd_vel` for the E-stop.

## Query parameters

| Parameter | Default | Meaning |
| --- | --- | --- |
| `ros` | `ws://localhost:9090` | rosbridge websocket |
| `video` | *(none)* | web_video_server MJPEG URL |
| `demo` | `0` | `1` skips the connection attempt entirely |

## Notes

- `roslibjs` loads from a CDN. In a barn with no internet the page still opens
  and still runs the simulation; it just cannot reach a robot.
- The laser scan is drawn from the robot pose rather than through a TF lookup,
  so it is off by the lidar mount. For the scan's purpose here — seeing where
  the walls and the costmap are — that is close enough; for anything metric,
  use RViz.


---

# rviz.html — the engineering view

```
dashboard/rviz.html?ros=ws://192.168.178.138:9090
```

RViz, in a browser, plus the three things RViz has no display for and this
robot needs.

### The render, centre

The same displays RViz has, with RViz's own colours, in an RViz-style tree on
the left that you tick on and off:

| Display | Topic |
| --- | --- |
| Map | `/map` |
| Global costmap | `/global_costmap/costmap` *(off by default)* |
| Local costmap | `/local_costmap/costmap` *(off by default)* |
| LaserScan | `/scan` |
| TF | `/tf`, `/tf_static` — axes and labels for every frame |
| Robot footprint | read from the **costmap's own `footprint` parameter** |
| Pose estimate | `/amcl_pose`, with its 2σ covariance ellipse |
| Global plan | `/plan` |
| Local plan | `/local_plan` |
| Landmarks | `/landmarks/state`, with each estimate's error ellipse |
| Silos | `/silo/status`, drawn where the config says they stand |

Drag to pan, scroll to zoom about the pointer, double-click to centre,
**f** to follow the robot, **0** to fit the map. The footer carries the fixed
frame, the pose, the zoom, the message count and the render rate.

The footprint is worth calling out: it is parsed out of
`local_costmap.footprint` rather than being a hard-coded robot outline, so
editing `nav2_params.yaml` changes what the page draws.

### Parameters, right

**448 parameters across 14 nodes**, grouped by stack, searchable by name or
value, with each one's ROS type.

This needs a helper, and the reason is worth knowing: **ROS 2 has no
parameter server.** Parameters belong to nodes, and rosbridge's
`rosapi/get_param` reads *rosapi's own* parameters — there is nothing to ask
for Nav2's. So one node has to walk the graph and ask each node itself:

```bash
ros2 run imdl_fake_robot param_snapshot
```

It publishes the lot as one latched JSON topic, `/param_snapshot`. **It is
not part of the fake** — run it next to the real Nav2 and this panel shows
the real robot's real configuration. Without it the panel says so and tells
you the command.

### Dispenser, right

Everything the feed hardware reports, which no RViz display covers:

- **the mixer load cell** — the filtered total off `/loadcell/weight` against
  the batch target, then each of the four HX711 channels from
  `/loadcell/cells` beside its **raw counts** from `/loadcell/raw`;
- **the mixer motors** — duty off `/mixer/motor_0` and `/mixer/motor_1`,
  signed, so reverse reads as reverse;
- **the valves** — the commanded angle off `/valveN/angle` beside the opening
  the silo tracker is crediting, and which silo each servo feeds. The valve
  names come from `/valve_controller`'s own `topics` parameter, so three is a
  default and not an assumption;
- **the ESP32 door** — `/door/position`, in 0..1, because the fourth silo has
  no valve;
- **the silos** — dispensed against target, level, gate;
- **`provenance`** — which of those numbers came off a sensor and which did
  not, rendered rather than hidden. See the provenance notes above.

### Topics, TF and Nodes, right

`Topics` and `Nodes` come from **`rosapi`**, which is a separate node from
rosbridge (`ros2 run rosapi rosapi_node`); the launch file's
`rosbridge:=true` starts both. A rate is shown only for the topics this page
subscribes to — the rest show no rate rather than a guess. `TF` draws the
frame tree with each transform's age and translation.

### What it will not do

- **It does not plan, drive or command.** It is a monitor; it publishes
  nothing. The operator buttons are on `index.html`.
- **It is not a TF library.** Frames are resolved into the fixed frame by
  walking parents, with no interpolation and no time travel, so a frame
  published in the past is drawn where it last was. For anything metric, use
  RViz.
- **It is 2D.** There is no 3D camera, no point cloud, no mesh and no robot
  model.
- **It never invents data.** A topic nobody publishes leaves its display
  switched off and its panel empty, with the command that would fill it.
  Until something has told it which it is looking at, the header says
  **Source unconfirmed** rather than guessing "live".

### Query parameters

| Parameter | Default | Meaning |
| --- | --- | --- |
| `ros` | `ws://<this host>:9090` | rosbridge websocket |
