# Feed Ops — operator dashboard

A single HTML file. No build step, no server, no npm: open
`dashboard/index.html` in a browser and it runs.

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

Open the file with no arguments, or with `?demo=1`, and it runs a simulated
barn: six silos, a robot working down the row, gates opening and tapering shut
as each target weight is reached. The pill above the map says **Simulated
data** whenever this is what you are looking at — it never dresses simulated
numbers up as live ones.

## Topics it reads

| Topic | Type | Used for |
| --- | --- | --- |
| `/silo/status` | `std_msgs/String` (JSON) | the whole silo panel — see below |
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

**This topic does not exist in the workspace yet.** Nothing in `ros2_ws/src`
publishes it — gate position is not sensed or commanded anywhere in the
current tree. It is the contract the dashboard expects, so whoever builds the
silo gate node has a target to publish against; until then the panel runs on
simulated values and says so.

A `std_msgs/String` carrying JSON, at a few Hz:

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
      "temp_c": 18.4
    }
  ]
}
```

- `x`, `y` are in the **map frame**, so the silo is drawn where it stands.
- `feed` is one of `silage`, `maize`, `concentrate`, `mineral`, `straw`,
  `water`; it only picks the colour. An unknown value falls back to `silage`.
- `state` is one of `dispensing`, `queued`, `done`, `idle`, `low`, `fault`.
- `gate_open_pct` is the opening, 0–100. It drives the gate bar in the list,
  the mouth under the hopper on the map, and the falling-feed animation.

Fields other than `id` may be omitted; each has a documented default in
`CONFIG`/the subscriber in `index.html`.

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
