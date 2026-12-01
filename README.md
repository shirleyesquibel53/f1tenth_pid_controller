# F1TENTH Global Path Planner (Dijkstra + PCHIP) & PID Trajectory Tracking — AutoDRIVE Simulator

Mapping, Global Planning and Trajectory Tracking project, built on top of the
**AutoDRIVE** simulator (F1TENTH) using **ROS 2 (Humble)**. The system:

1. Builds a 2D map of the environment with **SLAM Toolbox** (Part A).
2. Plans a global path between a start point and a goal using **Dijkstra**, and
   smooths it with a **PCHIP spline** (shape-preserving) to obtain a continuous,
   kinematically feasible curve (Part B — package [`f1tenth_global_planner`](src/f1tenth_global_planner/)).
3. Follows that trajectory autonomously in the simulator with a **trajectory tracking
   controller** (Pure Pursuit for steering + PID for speed), which also
   **closes the path into a continuous circuit** so it can run laps indefinitely, compensates
   pose latency, and keeps a lap counter with a stopwatch (Part C — package
   [`f1tenth_pid_controller`](src/f1tenth_pid_controller/)).

## 🎥 Visual Demonstrations

📺 **[Map generation with SLAM](https://www.youtube.com/watch?v=9VNgWsDzoU8)**

📺 **[Car moving in AutoDRIVE over the map and the generated trajectory](https://www.youtube.com/watch?v=JdyhFhaaJMo)**

📺 **[Autonomous control (PID) — 10 consecutive laps without collision](https://youtu.be/s5QKGuLzz3s)**
> **Test 1 (stability):** the video shows the vehicle driving the circuit
> autonomously for 10 consecutive laps without colliding, together with the terminal where
> the lap counter and each lap time are printed.

📺 **[Fastest lap (Test 2) — 16.801 s](https://youtu.be/83M86Cqro2E)**
> **Test 2 (speed):** timed lap with the aggressive speed profile.

### Results

| Test | Metric | Result |
|---|---|---|
| 1 — Stability | 10 consecutive laps without collision | ✅ Completed |
| 1 — Stability | Lap time | ~35–37 s |
| 2 — Fast lap | **Best lap** | **16.801 s** |

The times are read directly from the controller's terminal, which prints one line per
completed lap (see [Option C](#option-c--full-demo-with-autonomous-driving-dijkstra--pchip--pid)).

Each test uses a **different speed profile**, since they optimize opposite goals:

| Parameter | Test 1 (stability) | Test 2 (fast lap) |
|---|---|---|
| `base_speed` | `1.1` | `3.0` |
| `min_speed` | `0.80` | `1.80` |
| `curvature_gain` | `3.0` | `1.5` |
| `min_lookahead_m` | `1.3` | `1.8` |
| `max_prediction_sec` | `0.8` | `1.0` |
| Average speed | ~0.81 m/s | ~1.73 m/s |
| Result | 10 chained laps without collision | 16.801 s (single lap) |

All other parameters are identical in both profiles. The repository ships with the Test 1
profile in `pid_params.yaml`; to reproduce the fast lap, apply the values from the
right-hand column (live with `ros2 param set`, or by editing the YAML and rebuilding).

> ⚠️ **The Test 2 profile is tuned for a single flying lap, not for
> endurance.** The vehicle completes the timed lap cleanly, but after crossing
> the finish line it loses control and crashes: at that speed, the margin left to absorb a
> jump in pose arrival is smaller than the error that jump introduces. It is a
> deliberate trade-off — Test 2 rewards the fastest lap, while the
> conservative Test 1 configuration is the one that sustains the 10 chained laps.
> Both profiles are documented because each is the right answer to its own test.

> 📌 Note on `base_speed = 3.0`: with `throttle_feedforward_per_mps = 0.16`, that target
> requests a throttle of `0.48`, above the `max_throttle = 0.45` ceiling. In practice it
> saturates, and the actual top speed ends up at `0.45 / 0.16 ≈ 2.81 m/s`. In other words, the value
> `3.0` acts as *"ask for all the speed the safety ceiling allows"*. That ceiling
> was kept on purpose: it is the protection that prevents the vehicle from running away if the
> speed estimate fails again (see [Controller evolution](#-controller-evolution-final-version), change #1).

Below you can see the algorithms in action:

**Trajectory generation with Dijkstra:**
![Trajectory generation](docs/media/trajectory_generation.gif)

**Visual comparison: Raw path (Dijkstra) vs. Smoothed path (PCHIP):**
![Raw vs smoothed comparison](docs/media/raw_vs_smoothed_comparison.gif)

**Final trajectory (map + raw and smoothed waypoints overlaid):**
![Final trajectory](docs/media/trajectory_overlay.png)

> **Note:** The start and goal points were changed with respect to the first part so that they match the actual starting point.

## 📂 Repository structure

```text
.
├── docs/
│   ├── debug_images/            # Diagnostic screenshots used during development
│   └── media/                   # GIFs, final trajectory image and other README media
├── waypoints/                    # Generated waypoints (CSV) for the raw and smoothed paths
│   ├── raw_path.csv
│   └── smoothed_path.csv
├── scripts/                     # Development tools (not part of any ROS2 package)
│   ├── visualize_map.py         # Shows the map (.pgm/.yaml) with a world-coordinate grid
│   ├── pick_start_goal.py       # Visually pick start/goal by clicking on the inflated map
│   ├── plot_waypoints.py        # Generates the final image (map + raw and smoothed waypoints)
│   └── collision_lap_monitor.py # Lap / collision monitor used during the tests
└── src/
    ├── f1tenth_global_planner/  # ROS2 package (ament_python) — Parts A and B
    │   ├── f1tenth_global_planner/
    │   │   ├── global_planner_node.py     # Dijkstra (with lane centering) on the inflated OccupancyGrid
    │   │   ├── path_smoother_node.py      # Simplification (Douglas-Peucker) + PCHIP spline
    │   │   └── sim_tf_broadcaster_node.py # Publishes TF map->f1tenth_1 (simulator ips + imu)
    │   ├── launch/
    │   │   ├── map_launch.py         # Map only (map_server + lifecycle_manager)
    │   │   ├── planning_launch.py    # Map + Dijkstra + smoothing + RViz
    │   │   └── demo_launch.py        # Full pipeline + TF broadcaster (for recording with the simulator)
    │   ├── maps/
    │   │   ├── F1tenth_Map.{pgm,yaml}         # Raw map generated with SLAM Toolbox
    │   │   └── F1tenth_Map_walled.{pgm,yaml}  # Copy with a "virtual wall" (see explanation below)
    │   ├── config/
    │   │   └── mapper_params_online_async.yaml  # SLAM Toolbox parameters used for mapping
    │   ├── package.xml
    │   └── setup.py
    └── f1tenth_pid_controller/  # ROS2 package (ament_python) — Part C
        ├── f1tenth_pid_controller/
        │   └── pid_controller_node.py   # Control (Pure Pursuit + speed PID), circuit
        │                                # closing, latency compensation, laps and stopwatch
        ├── launch/
        │   └── pid_control_launch.py    # Launches the node; resolves the waypoints CSV path
        ├── config/
        │   └── pid_params.yaml          # Control and runtime parameters
        ├── package.xml
        └── setup.py
```

## 🔧 Dependencies

Tested on **Ubuntu 22.04 + ROS 2 Humble**.

| Package | Notes |
|---|---|
| `ros-humble-desktop` | Base ROS 2 installation |
| `ros-humble-nav2-map-server` | Serves the map as an `OccupancyGrid` |
| `ros-humble-nav2-lifecycle-manager` | Activates `map_server` automatically |
| `ros-humble-slam-toolbox` | Used in the mapping stage (Part A) |
| `ros-humble-tf2-ros`, `ros-humble-tf2-geometry-msgs` | Used by `sim_tf_broadcaster_node` and `pid_controller_node` (Part C) |
| `python3-numpy`, `python3-scipy` | Dijkstra, distance transform, PCHIP interpolation |
| `python3-matplotlib`, `python3-pillow`, `python3-yaml` | Only for the scripts in `scripts/` (not installed with the ROS2 packages) |
| [AutoDRIVE Simulator + `autodrive_ros2`](https://github.com/Tinker-Twins/AutoDRIVE) | Simulator and ROS2 bridge (see the official devkit instructions) |

Quick install of system dependencies:

```bash
sudo apt update
sudo apt install ros-humble-nav2-map-server ros-humble-nav2-lifecycle-manager \
                 ros-humble-slam-toolbox ros-humble-rviz2 \
                 ros-humble-tf2-ros ros-humble-tf2-geometry-msgs

pip3 install numpy scipy matplotlib pillow pyyaml --user
# If your Ubuntu complains about an "externally managed environment":
# pip3 install numpy scipy matplotlib pillow pyyaml --break-system-packages
```

## 🚀 Installation

1. Clone this repository into the `src/` folder of your ROS 2 workspace (or use symlinks, as
   was done during development):

   ```bash
   cd ~/autodrive_ws/src
   git clone https://github.com/shirleyandrea052004-sketch/f1tenth-dijkstra-global-planner.git
   ln -s ~/f1tenth-dijkstra-global-planner/src/f1tenth_global_planner f1tenth_global_planner
   ln -s ~/f1tenth-dijkstra-global-planner/src/f1tenth_pid_controller f1tenth_pid_controller
   ```

   *(Alternative without symlinks: copy `f1tenth-dijkstra-global-planner/src/f1tenth_global_planner`
   and `f1tenth-dijkstra-global-planner/src/f1tenth_pid_controller` directly into `~/autodrive_ws/src/`).*

2. Build both packages:

   ```bash
   cd ~/autodrive_ws
   colcon build --packages-select f1tenth_global_planner f1tenth_pid_controller --symlink-install
   source install/setup.bash
   ```

   > ⚠️ **`source install/setup.bash` must be run in EVERY new terminal** that will
   > use these packages. It is the most common cause of `package not found`. To avoid repeating it:
   > ```bash
   > echo "source ~/autodrive_ws/install/setup.bash" >> ~/.bashrc
   > ```
   > Keep in mind that `--symlink-install` links the Python code (changes to the `.py` files
   > show up on relaunch), but **YAML configuration files do require a rebuild**.

## ▶️ Usage

### Option A — Planning only (static map, no simulator)

Quick test of Dijkstra + smoothing on the saved map, without having to start
AutoDRIVE:

```bash
ros2 launch f1tenth_global_planner planning_launch.py
```

This starts `map_server` (with the "virtual wall", see below), the Dijkstra node, the
smoothing node, and RViz. In RViz, add manually (if they are not already in the config):

- **Map** → topic `/map`
- **Path** → topic `/raw_path` (raw Dijkstra path)
- **Path** → topic `/smoothed_path` (smoothed path)

You can trigger a new plan at any time using the **"2D Nav Goal"** tool in RViz's top
toolbar and clicking on the map.

### Option B — Planning + simulator (no autonomous control)

1. Start the Unity simulator:
   ```bash
   cd ~/Downloads/AutoDRIVE_Sim
   ./"AutoDRIVE Simulator.x86_64"
   ```
2. Start the ROS2 bridge:
   ```bash
   cd ~/autodrive_ws
   source install/setup.bash
   ros2 launch autodrive_f1tenth simulator_bringup_rviz.launch.py
   ```
3. Start the planning + smoothing + vehicle TF pipeline (new terminal,
   remember to source):
   ```bash
   cd ~/autodrive_ws && source install/setup.bash
   ros2 launch f1tenth_global_planner demo_launch.py
   ```
4. (Optional) Drive the vehicle with teleoperation to see the `Path` aligned with its
   actual position:
   ```bash
   ros2 run autodrive_f1tenth teleop_keyboard
   ```

In the RViz window opened by `demo_launch.py`, add the **TF** display (By display type → TF) to see
the `f1tenth_1` frame (actual vehicle position in the simulator) moving over the map and
the planned `Path`.

### Option C — Full demo with autonomous driving (Dijkstra + PCHIP + PID)

> ⚠️ **Source in EVERY terminal.** Each of the following steps runs in a
> separate terminal, and **all** of them need the environment loaded before any command:
> ```bash
> cd ~/autodrive_ws
> source install/setup.bash
> ```
> If a `ros2 launch` replies *"package not found"*, this step was almost certainly missed.

This is the recommended flow for the competition tests. The key difference from
Option B is that **the planning pipeline is shut down once the path has been generated**, and only
the node that publishes the vehicle TF is kept alive (see the
[note on CPU load](#-why-shut-down-demo_launchpy-during-the-race)).

**Terminal 1 — Unity simulator:**
```bash
cd ~/Downloads/AutoDRIVE_Sim
./"AutoDRIVE Simulator.x86_64"
```
Load the default map and confirm that the `f1tenth_1` vehicle is *spawned* on the track.

**Terminal 2 — ROS 2 bridge:**
```bash
cd ~/autodrive_ws && source install/setup.bash
ros2 launch autodrive_f1tenth simulator_bringup_rviz.launch.py
```
Make sure port 4567 is free; if you get `OSError: [Errno 98] Address already in use`,
there is a zombie bridge from a previous run (see [Troubleshooting](#-troubleshooting)).

**Terminal 3 — Generate the trajectory (only once):**
```bash
cd ~/autodrive_ws && source install/setup.bash
ros2 launch f1tenth_global_planner demo_launch.py
```
Wait for the log to confirm the CSV export:
```
[path_smoother_node]: Smoothed waypoints exported to: /home/<user>/f1tenth-dijkstra-global-planner/waypoints/smoothed_path.csv
```
Then **stop this launch with `Ctrl+C`**: it is no longer needed for driving.

**Terminal 3 (again) — TF broadcaster only:**
```bash
ros2 run f1tenth_global_planner sim_tf_broadcaster_node
```
This is the only node from the planning package that must stay alive during the race.
Before continuing, confirm in another terminal that the TF is being published:
```bash
ros2 topic hz /tf              # should be around 20 Hz
ros2 run tf2_ros tf2_echo map f1tenth_1
```

**Terminal 4 — PID controller:**
```bash
cd ~/autodrive_ws && source install/setup.bash
ros2 launch f1tenth_pid_controller pid_control_launch.py 2>&1 \
  | grep -v -e TF_OLD_DATA -e buffer_core -e "Possible reasons"
```
The `grep` filter silences `tf2` warnings that do not come from this project (see
[Troubleshooting](#-troubleshooting)). Expected output:
```
[pid_controller_node]: Loop closed: 2 tail point(s) trimmed, 12 bridge point(s) ...
[pid_controller_node]: Trajectory loaded from CSV: 284 points (.../smoothed_path.csv)
[pid_controller_node]: 🏁 Lap 1 completed | time: 42.180 s
[pid_controller_node]: 🏁 Lap 2 completed | time: 39.902 s  ⭐ best time
```

> 💡 Enable the vehicle's **autonomous mode** from the AutoDRIVE interface. If the TF looks
> fine but the car does not move, this is almost always the reason.

**Live tuning (no rebuild or relaunch):**
```bash
ros2 param set /pid_controller_node base_speed 1.2
ros2 param set /pid_controller_node debug_logging true     # show per-cycle telemetry
```
Changes made with `ros2 param set` are lost when the node restarts. To make them permanent,
edit them in `src/f1tenth_pid_controller/config/pid_params.yaml` and **rebuild**
(`colcon build`), since the node reads the copy installed in `install/`, not the one in `src/`.

### 🧵 Why shut down `demo_launch.py` during the race

`demo_launch.py` starts six processes: `map_server`, `lifecycle_manager`, Dijkstra, the
smoother, the TF broadcaster and RViz. Once `smoothed_path.csv` exists, the controller
reads it from disk (`path_source: "csv"`) and **does not need** the planner to keep running.

Keeping them alive competes for CPU with the Unity simulator and the bridge, which increases
the jumps in `/ips` arrival — precisely the factor that limits the achievable top speed
(see [Notes and limitations](#-notes-and-known-limitations)). That is why only the following
should be alive during the race:

| Process | Role |
|---|---|
| Unity simulator | Physics and rendering |
| `autodrive_f1tenth` (bridge) | Publishes `/ips`, `/imu`; receives `steering_command`, `throttle_command` |
| `sim_tf_broadcaster_node` | Converts `/ips` + `/imu` into the `map -> f1tenth_1` TF |
| `pid_controller_node` | Control |

Closing RViz also helps: it uses CPU/GPU only for drawing and plays no role in control.

> ⚠️ The vehicle must start autonomous mode from its default spawn pose in
> AutoDRIVE: `start_x/start_y` in `demo_launch.py` were set to match that pose
> (see [Part B — Global planning](#part-b--global-planning-dijkstra)), so
> that the first waypoint of the path —and therefore the "finish line" used by the lap
> counter— matches the actual starting point.

## 🧠 Algorithms and design decisions

### Part A — Mapping (SLAM Toolbox)

The official tutorial *["Generating a 2D Map of the F1TENTH in AutoDRIVE Using SLAM
Toolbox"](#)* was followed, manually driving the vehicle around the circuit with teleoperation and
saving the resulting map (`F1tenth_Map.pgm` / `.yaml`) with `map_saver_cli`. The
SLAM Toolbox parameters used are in `config/mapper_params_online_async.yaml`.

### Part B — Global planning (Dijkstra)

`global_planner_node.py`:
- Subscribes to `/map` (QoS `TRANSIENT_LOCAL`, since `map_server` publishes in *latched* mode).
- **Inflates obstacles** by the robot radius (`robot_radius`, `0.20 m` in the launch
  files) using a distance transform (`scipy.ndimage.distance_transform_edt`):
  any free cell closer than `robot_radius` meters to an obstacle is marked as
  occupied. The same distance map is reused for lane centering (see below).
- Turns the grid into an implicit graph with **8-connectivity** (allows diagonal
  moves, base cost `√2`) and runs **Dijkstra** (with `heapq` as the priority queue) from
  `start` to `goal`.
- **Lane centering:** a penalty inversely proportional to the distance to the nearest wall
  is added to the base cost of each move
  (`penalty = centering_weight / (dist_to_wall_in_cells + 0.1)`, with `centering_weight`
  defaulting to `5.0`). Without this penalty, Dijkstra produces the geometrically
  shortest path, which tends to hug the inner edges of the curves; with it, the path stays away
  from the walls and remains more centered in the lane, leaving room to maneuver for the
  PID controller (Part C).
- `start`/`goal` can be set by parameter (`start_x`, `start_y`, `goal_x`, `goal_y`)
  or overridden live from RViz (`2D Pose Estimate` / `2D Nav Goal`).
- Publishes the resulting path on `/raw_path` (`nav_msgs/Path`).

**About the start/goal point:** `start_x/y` and `goal_x/y` in `demo_launch.py` and
`planning_launch.py` were adjusted to match the **actual position and orientation**
of the vehicle when autonomous mode starts in AutoDRIVE (instead of an arbitrary point on the
circuit). This way, the first segment of the path generated by Dijkstra —and the tangent computed by
the PCHIP smoother at that point— point in the same direction the car is already
facing when it spawns, avoiding a large *heading*/*cross-track* error right as the
PID control starts (Part C). The coordinates were chosen with `scripts/pick_start_goal.py` on the
actual inflated grid (see [🛠️ Development tools](#-development-tools-scripts)).

**About the "virtual wall" (`F1tenth_Map_walled.pgm`):** the circuit in this map is a
closed *loop* (two parallel lanes connected by curves at both ends). To force
Dijkstra to travel (almost) the entire circuit instead of taking the shortest shortcut between two
nearby points, a copy of the map was edited (with GIMP) adding a short wall that closes
one lane right at the start/goal point. This way, `start` and `goal` are geometrically
very close but *separated* by that wall, forcing the path to go all the way around. The
original, unmodified map (`F1tenth_Map.pgm`) is kept as raw SLAM evidence.

### Part B — Smoothing (Douglas-Peucker + PCHIP)

`path_smoother_node.py`:
1. **Simplification (Douglas-Peucker):** instead of fitting a curve through the ~400+
   raw Dijkstra points (which would produce a curve almost identical to the original zigzag),
   the path is reduced to a minimal subset of control points that still faithfully
   represent its shape (tolerance `simplify_epsilon`, default 0.15 m).
2. **PCHIP interpolation** (`scipy.interpolate.PchipInterpolator`), parameterized by
   cumulative arc length (`x(s)`, `y(s)`), instead of a "natural" Cubic Spline. PCHIP was
   chosen because it is *shape-preserving*: it does not produce *overshoot* in tight
   turns, a real problem that appeared in the first tests of this project when the
   smoothed curve left the track at the tight corner near the start/goal point.
3. **Validation + local refinement:** the node checks every point of the smoothed curve against
   the map (with a safety margin `safety_radius`, smaller than the planner's `robot_radius`
   since here the goal is only to avoid crossing a wall, not to keep maneuvering
   distance). If any segment enters an occupied area, an additional control point is added **locally**
   (the raw point closest to that area) and the spline is refit — without
   affecting the simplification of the rest of the path, which can stay heavily smoothed.
4. Publishes the result on `/smoothed_path`, including the orientation (yaw) tangent to the curve
   at each point — this orientation is what the PID controller uses as its *heading*
   reference (Part C).

### Part C — PID trajectory tracking control (`f1tenth_pid_controller`)

`pid_controller_node.py` reads the smoothed trajectory (by default from
`waypoints/smoothed_path.csv`, or live from `/smoothed_path`) and publishes
steering/throttle commands so that the vehicle drives it autonomously in AutoDRIVE.

> 📌 This section describes the **current version** of the node. Several design decisions
> were made based on real track telemetry; the details of the process are in
> [Controller evolution](#-controller-evolution-final-version).

#### 1. Closing the circuit (`loop_path`)

The Dijkstra path is an **open** array: it starts at `start` and ends at `goal`. Since the
`goal` is on the other side of the [virtual wall](#part-b--global-planning-dijkstra), it lies
~1.2 m from the `start` with a heading jump of ~32°. When it reached the end, the controller
ran out of points ahead and lost control.

When loading the trajectory, the node turns it into a **closed circuit**:

1. It tries increasing trims of the tail (up to `loop_max_trim` points). The last points
   deviate to "reach" the `goal` and are not part of the racing line.
2. For each trim it builds a bridge to `path_xy[0]` and evaluates it with two criteria:
   - **internal curvature** of the bridge ≤ the vehicle's minimum turning radius
     (`wheelbase / tan(max_steering_angle)`, with margin `loop_curvature_margin`);
   - **heading kink** at both joints ≤ `loop_max_kink_rad`.
   The second criterion is essential in `straight` mode: a straight line has zero internal
   curvature by definition, so without measuring the kinks the algorithm picked bridges with up to 61°
   of discontinuity, which made the vehicle weave when closing the lap.
3. It also checks that the **kept** segment is followable (curvature sustained over a
   ~0.5 m window, not point to point: an isolated spike from the smoother is absorbed by the
   *lookahead* and is not something the vehicle has to follow literally).
4. It resamples the bridge to the same spacing as the rest of the path and makes **all**
   indices wrap modulo *n* (nearest point, *lookahead* and curvature).

`loop_bridge_mode` supports two bridges:

| Mode | When to use it |
|---|---|
| `straight` (default) | Direct joint. The virtual wall **does not physically exist** in Unity (it was only drawn on the map image to force Dijkstra around the circuit), the track is wide and the car turns sharply enough. Having zero curvature, it tolerates trimming more of the tail, removing the curvature spike the smoother leaves when forced to pass exactly through the `goal`. |
| `hermite` | Cubic spline that respects the tangents at both ends (0° kink by construction). Useful if the `goal` is moved and the gap becomes large or the headings very different. |

#### 2. Vehicle pose and latency compensation

On each cycle, the `map -> f1tenth_1` transform published by
`sim_tf_broadcaster_node` (from `/autodrive/f1tenth_1/ips` and `/imu`) is queried via `tf2`.

`/ips` arrives **irregularly**, with gaps of up to ~0.8 s. Controlling on the last known
pose means aiming at where the car *was*: at 1.1 m/s that is ~0.9 m of lag.
That is why the node projects the pose forward with the **bicycle model**, using the
estimated speed and the last published steering command, integrating over the mean heading
of the interval to follow the arc rather than a straight line (`latency_compensation`, capped at
`max_prediction_sec`). All errors are computed on that projected pose.

If the TF is older than `max_tf_age_sec`, zero commands are published for safety. On
recovery, both PIDs are reset and a full nearest-index search is forced:
during the outage the car kept moving blindly and its heading may have diverged a lot,
so trusting the accumulated state produced a full-authority steering whip.

#### 3. Speed estimation

`v_est` is the **displacement between the endpoints** of a time window
(`speed_window_sec`), divided by its duration. Two alternatives were ruled out with data:

- `dist/dt` between two **consecutive** poses: with irregular `/ips`, two samples 50 ms
  apart give an absurd value. That noise reached the PID and switched the throttle on and off.
- **Sum of the lengths** of each segment: since each `|segment|` is positive, position noise
  *accumulates* instead of cancelling out and the speed ends up biased upwards.

With ~2 cm position noise and the car at constant speed, the deviation of `v_est` drops
from 0.074 to 0.029 m/s (band from ±31% to ±14%) when switching to the current method.

**Teleportation** (e.g. a manual reset in Unity) is also detected, with a threshold that
**scales with elapsed time**: a fixed threshold classified legitimate `/ips` jumps
as teleportation, forced `v_est = 0` and left the throttle saturated.

#### 4. Steering law: Pure Pursuit

By default (`use_pure_pursuit: true`) the steering angle comes from the geometry of the
car→target-point triangle:

```
Ld    = distance to the target point (lookahead)
alpha = angle to the target point in the vehicle frame
delta = atan2( 2 * wheelbase * sin(alpha),  Ld )
```

with `Ld = max(min_lookahead_m, lookahead_speed_gain * v_est)`. It is more robust than Stanley in
tight curves because it does not depend on the heading error and the lateral error having the same sign:
it always steers towards the target point.

`delta` is saturated to `± max_steering_angle_rad`, normalized to `[-1, 1]` (with a configurable
`steering_sign` in case the car turns the wrong way) and rate-limited
(`max_steering_rate`) before being published on `steering_command`.

> The *lookahead* must be **greater than the offset introduced by latency**. A short value
> makes the car aim at a point it has already passed, which causes oversteer and oscillation.

<details>
<summary>Alternative law: Stanley-style (<code>use_pure_pursuit: false</code>)</summary>

Combines the heading error with a non-linear lateral correction that fades at high speed:

```
e_total = e_psi + atan2(k_cte * e_y, v_estimated + speed_epsilon)
delta   = Kp_s * e_total + Ki_s * ∫e_total dt + Kd_s * d(e_total)/dt
```

It is kept for completeness; the gains `kp_steer`/`ki_steer`/`kd_steer`, `k_cte` and
`speed_epsilon` only have an effect in this mode.
</details>

Tracking errors are computed the same way in both modes:

- **Signed lateral (cross-track) error**, projecting the car→nearest-point vector onto
  the path normal: `e_y = -sin(psi_p)*(x - x_p) + cos(psi_p)*(y - y_p)`
- **Heading error:** `e_psi = normalize_angle(psi_p - yaw)`
- **Nearest point:** local search with a sliding window (circular in loop mode) and
  fallback to a full search if the result touches the edge of the window.

#### 5. Speed profile and throttle loop

The target speed drops in curves according to the **maximum curvature ahead** within
`speed_lookahead_m` meters (not just the local curvature), so braking
anticipates the curve instead of reacting on it:

```
v_target = clip( base_speed / (1 + curvature_gain * kappa),  min_speed,  base_speed )
```

The throttle combines **feedforward + corrective PID**:

```
throttle = throttle_feedforward_per_mps * v_target  +  PID(v_target - v_est)
```

The feedforward provides the operating point and the PID only corrects the difference. Without it, all
the effort fell on the integral term —the slowest one and the most prone to *windup*— and the
throttle saturated before the car moved.

Two details turned out to be critical:

- **The PID is only updated when a new pose arrives.** With the loop at 10 Hz and `/ips` at
  ~1.4 Hz, updating it every cycle integrated the same old error ~7 times.
- **`min_speed` cannot be arbitrarily low.** With `min_speed = 0.40`, the feedforward
  was 0.064: so low that any negative correction drove the throttle to 0.000 and the
  car sat in neutral, producing a go-and-stop cycle.

`max_throttle` acts as a **safety ceiling**: even if the speed estimate fails,
the vehicle cannot run away.

#### 6. Safeguards and telemetry

- **Anti-stall:** if `v_est` stays below `stall_speed_threshold` for more than `stall_timeout`
  seconds, both PIDs are reset so the integral does not keep pushing uselessly.
- **Anti-windup:** the integral term is not updated while the output is saturated
  pushing in the direction of the error.
- **Missing TF warning:** if the transform does not exist, the node reports it every 2 s instead of
  failing silently (the previous symptom was a node that loaded the path and never
  printed anything again).
- **Lap counter:** the "finish line" is `path_xy[0]`. Simple state machine:
  when the vehicle moves farther than `lap_trigger_radius * lap_exit_radius_factor` it is marked
  "out of zone"; when it comes back within `lap_trigger_radius` **and** more than
  `min_lap_time` seconds have passed, the lap is counted and its time is printed.
- **`debug_logging`**: when `false` (default) only laps and safety warnings are
  printed. When `true` it adds per-cycle telemetry (`idx`, `e_y`, `e_head`, `steer_cmd`,
  `v_est`, `v_target`, `curv`, `thr`, `age`), useful for diagnostics.

### Important variables/parameters

**Global planning and smoothing**

| Node | Parameter | Default | Description |
|---|---|---|---|
| `global_planner_node` | `robot_radius` | `0.30` (node) / `0.20` (launch) | Safety margin (m) for inflating obstacles before Dijkstra |
| `global_planner_node` | `centering_weight` | `5.0` | Penalty for proximity to walls; favors centered paths |
| `global_planner_node` | `start_x/y`, `goal_x/y` | see `demo_launch.py` | Start/goal, aligned with the actual spawn pose |
| `global_planner_node` | `use_rviz_goals` | `True` | Allows overriding start/goal from RViz |
| `path_smoother_node` | `points_per_meter` | `10.0` | Sampling density of the final curve (~0.10 m between points) |
| `path_smoother_node` | `simplify_epsilon` | `0.15` | Douglas-Peucker tolerance (m) |
| `path_smoother_node` | `safety_radius` | `0.08` | Margin (m) for validating the smoothed path |
| `path_smoother_node` | `max_local_refinements` | `25` | Local refinement iterations before falling back to the raw path |
| both | `waypoints_csv_path` | `<repo>/waypoints/*.csv` | CSV destination (see [Waypoints](#-generated-waypoints)) |

**PID controller** — all in `src/f1tenth_pid_controller/config/pid_params.yaml`

| Group | Parameter | Value | Description |
|---|---|---|---|
| Loop | `control_frequency` | `10.0` | Hz. Higher only reprocesses old data (`/ips` runs at ~1.4 Hz) and wastes CPU |
| Loop | `max_tf_age_sec` | `1.5` | Maximum TF age before cutting out for safety |
| Steering | `use_pure_pursuit` | `true` | `false` = Stanley-style law |
| Steering | `min_lookahead_m` | `1.3` | Base distance to the target point. **Must exceed the latency offset** |
| Steering | `lookahead_speed_gain` | `1.0` | The lookahead grows with speed |
| Steering | `wheelbase_m` | `0.33` | Wheelbase (F1TENTH geometry) |
| Steering | `max_steering_angle_rad` | `0.5236` | ~30°. Implies a minimum turning radius of ~0.57 m |
| Steering | `max_steering_rate` | `2.0` | Rate-of-change limit; dampens the whip after a TF outage |
| Steering | `steering_sign` | `1.0` | Invert if the car turns the wrong way |
| Speed | `base_speed` / `min_speed` | `1.1` / `0.80` | Target range (m/s). **Validated on track**; above it, the car weaves |
| Speed | `curvature_gain` | `3.0` | How much to slow down in curves. Too high saturates against `min_speed` all around the circuit |
| Speed | `speed_lookahead_m` | `1.2` | Braking anticipation distance |
| Speed | `lookahead_curvature_pts` | `10` | Points used to estimate local curvature |
| Throttle | `throttle_feedforward_per_mps` | `0.16` | Throttle per desired m/s. **Recalibrate if the simulator physics change** |
| Throttle | `kp_speed` / `ki_speed` / `kd_speed` | `0.25` / `0.02` / `0.02` | Corrective PID on top of the feedforward |
| Throttle | `max_throttle` / `min_throttle` | `0.45` / `0.0` | Safety ceiling against estimation failures |
| Throttle | `max_throttle_rate` | `0.5` | Rate-of-change limit |
| Speed est. | `speed_window_sec` | `1.5` | Estimator window. Increase if noisy, decrease if it reacts slowly |
| Speed est. | `speed_history_len` | `8` | Poses stored for the computation |
| Latency | `latency_compensation` | `true` | Projects the pose forward (dead reckoning) |
| Latency | `max_prediction_sec` | `0.8` | Projection cap |
| Loop path | `loop_path` | `true` | Closes the open path into a continuous circuit |
| Loop path | `loop_bridge_mode` | `"straight"` | `straight` or `hermite` |
| Loop path | `loop_max_trim` | `12` | Max. tail points to trim while looking for a feasible bridge |
| Loop path | `loop_max_kink_rad` | `0.44` | Maximum kink (25°) at the bridge joints |
| Loop path | `loop_curvature_margin` | `0.8` | Margin over the minimum turning radius |
| Laps | `lap_trigger_radius` / `lap_exit_radius_factor` / `min_lap_time` | `0.45` / `4.0` / `8.0` | Radii (m) and minimum time (s) to count a lap |
| Anti-stall | `stall_speed_threshold` / `stall_timeout` | `0.05` / `3.0` | Threshold (m/s) and time (s) to reset the PIDs |
| Anti-stall | `max_plausible_speed` | `6.0` | Speed (m/s) above which teleportation is assumed |
| Debug | `debug_logging` / `debug_period` | `false` / `0.5` | Per-cycle telemetry and its period (s) |
| Source | `path_source` / `path_csv` | `"csv"` / see launch | Trajectory source |

> ⚠️ Editing the YAML **is not enough**: the node reads the copy installed in `install/`, so you
> need to rebuild (`colcon build --packages-select f1tenth_pid_controller`). To test without
> rebuilding, use `ros2 param set` (changes are lost when the node restarts).

## 🔄 Controller evolution (final version)

Summary of the changes with respect to the first version of the PID node, with the symptom that
motivated each one. They are documented because several are **counterintuitive** and should not be reverted:

| # | Change | Symptom that motivated it |
|---|---|---|
| 1 | Teleportation threshold **scaled by time** (previously fixed at 2.0 m) | With `/ips` at ~1.4 Hz, legitimate jumps were classified as teleportation → `v_est = 0` → throttle saturated at 1.0 → the car ran away to 4.3 m/s with a 1.85 target and crashed |
| 2 | The **speed PID is only updated on a new pose** | With the loop at 20 Hz and `/ips` at 1.4 Hz, the same old error was integrated ~14 times: the throttle reached 1.000 with the car stopped (*windup*) |
| 3 | **Throttle feedforward** (`throttle_feedforward_per_mps`) | Without it, all the effort came from the integral. It allowed lowering `ki_speed` from 0.05 to 0.02 |
| 4 | Feedforward recalibrated **0.23 → 0.16** | 0.23 was measured during the runaway episode (broken estimator). With clean telemetry, `thr ≈ 0.22` sustains ~1.4 m/s. With 0.23 the car ran ~50% too fast on straights and arrived over-accelerated at the curve → weaving |
| 5 | **Latency compensation** (dead reckoning) | The controller aimed at where the car had been. In curves it could ignore up to 84° of turning already performed |
| 6 | `min_lookahead_m` **0.7 → 1.3** | It was *smaller* than the latency offset: the car aimed at a point already passed → oversteer |
| 7 | Steering law: **Pure Pursuit** by default | More robust than Stanley in tight curves; does not depend on heading and lateral error having the same sign |
| 8 | **Circuit closing** (`loop_path`) | On reaching the `goal` the path ended and the car lost control completely |
| 9 | The bridge criterion includes the **heading kink**, not just internal curvature | A straight line has zero curvature by definition: without measuring kinks, bridges with 61° of discontinuity were chosen → weaving when closing the lap |
| 10 | Speed estimator based on **displacement over a time window** | `dist/dt` between consecutive poses gave a ±31% band with the car at constant speed; that noise switched the throttle on and off (jerky motion) |
| 11 | `STALE_TIMEOUT` **1.0 → 2.0 s** | The normal `/ips` interval (~0.7 s) is irregular; with 1.0 s, a long interval inserted a 0.0 into the history and dragged `v_est` down |
| 12 | `min_speed` **0.40 → 0.80** | At 0.40 the feedforward was 0.064: any negative correction drove the throttle to 0.000 and the car sat in neutral |
| 13 | `curvature_gain` **6.0 → 3.0** | With 6.0 the target speed saturated against `min_speed` all around the circuit: the whole lap ran at the minimum (74 s) |
| 14 | `control_frequency` **20 → 10 Hz** | At 20 Hz only old data was reprocessed, wasting CPU that worsened the lag |
| 15 | **Smooth recovery after a TF outage** | When the pose came back, the heading could have diverged by >1 rad, causing a full-authority steering whip |
| 16 | **Explicit missing-TF warning** | The node loaded the path and never printed anything again: it looked frozen when in fact `sim_tf_broadcaster_node` was missing |
| 17 | Waypoint save path **resolved automatically** | The CSVs were saved to `~/f1tenth_waypoints/`, outside the repository, and the versioned copy went stale |
| 18 | Simplified console output | Per-cycle telemetry flooded the terminal during the race |
| 19 | `min_lookahead_m` **1.3 → 1.8** and `max_prediction_sec` **0.8 → 1.0** | Every attempt to increase speed ended in a collision. Lengthening the lookahead reduced steering demand **and** improved lap time at the same time; that freed-up margin is what allowed more than double the average speed in the fast lap |

**Progression of on-track results:**

| State | Result |
|---|---|
| Initial version | Could not complete a single lap |
| After #1–#4 | Completes laps, but with weaving and jerks |
| After #5–#9 | No weaving; the jerky motion persisted |
| After #10–#11 | No jerks; ~40 s/lap at `base_speed = 1.0` |
| After #12–#13 | Consistent laps at `base_speed = 1.1` (~35–37 s) |
| After #19 (Test 1) | **10 chained laps without collision** |
| After #19 (Test 2) | **Fast lap in 16.801 s** |

## 🗺️ Generated waypoints

The global path waypoints are automatically exported to CSV every time the
nodes run (`global_planner_node` and `path_smoother_node`), and are also stored in this
repository as evidence:

| File | Contents |
|---|---|
| [`waypoints/raw_path.csv`](waypoints/raw_path.csv) | Raw Dijkstra path: `index, x, y` |
| [`waypoints/smoothed_path.csv`](waypoints/smoothed_path.csv) | Smoothed path (PCHIP): `index, x, y, yaw_rad` — this is what `pid_controller_node` uses by default |

The nodes automatically resolve **where to write** the CSV, in this order:

1. The `F1TENTH_WAYPOINTS_DIR` environment variable, if defined.
2. `~/f1tenth-dijkstra-global-planner/waypoints/` — the repository folder, so that the
   CSV is versioned together with the code that generates it.
3. `<colcon workspace root>/waypoints/`, if the previous one does not exist.
4. `~/f1tenth_waypoints/` as a last resort.

Before the first run it is a good idea to create the destination folder:

```bash
mkdir -p ~/f1tenth-dijkstra-global-planner/waypoints
```

Check in the `path_smoother_node` log that the path is the expected one:

```
[path_smoother_node]: Smoothed waypoints exported to: /home/<user>/f1tenth-dijkstra-global-planner/waypoints/smoothed_path.csv
```

To force a different location:

```bash
ros2 launch f1tenth_global_planner demo_launch.py waypoints_csv_path:=/any/path/you/want.csv
# or permanently:
export F1TENTH_WAYPOINTS_DIR=~/another/folder
```

`pid_control_launch.py` uses **the same resolution**, so the controller reads exactly the
CSV the planner just wrote. The path is passed *after* the YAML so that it takes
precedence, preventing the node from pointing at an old CSV through a hand-written path.

## 🛠️ Development tools (`scripts/`)

These scripts run standalone (no ROS2):

- **`visualize_map.py`**: generates an image of the map with a real-world coordinate grid
  overlaid.
  ```bash
  python3 scripts/visualize_map.py src/f1tenth_global_planner/maps/F1tenth_Map_walled.yaml
  ```

- **`pick_start_goal.py`**: loads the map, applies the same obstacle inflation used by the
  Dijkstra node, and lets you click directly on the image to choose start/goal,
  checking in real time whether the point is free. This is how the current
  `start_x/y` and `goal_x/y` coordinates were chosen (see [Part B](#part-b--global-planning-dijkstra)) so that
  they match the vehicle's actual spawn pose.
  ```bash
  python3 scripts/pick_start_goal.py src/f1tenth_global_planner/maps/F1tenth_Map_walled.yaml --radius 0.20
  ```

- **`plot_waypoints.py`**: generates the final trajectory image (map + raw and smoothed
  waypoints overlaid, see "Visual Demonstrations" above).
  ```bash
  python3 scripts/plot_waypoints.py \
      src/f1tenth_global_planner/maps/F1tenth_Map_walled.yaml \
      waypoints/raw_path.csv \
      waypoints/smoothed_path.csv \
      -o docs/media/trajectory_overlay.png
  ```

## 🎛️ PID tuning

> The node already ships with **track-validated** values. This guide is for re-tuning it if
> the map, the path or the simulator version changes.

All parameters can be tested live with `ros2 param set` without rebuilding; once
a good value is found, set it in `pid_params.yaml` and rebuild.

**1. Check the infrastructure first, not the gains.** Most of the tracking
problems in this project turned out to be data problems, not tuning ones. With `debug_logging: true`:

- Does `v_est` follow the actual speed? Compare it with the progress of `idx` (waypoints are
  ~0.10 m apart): `v ≈ Δidx * 0.102 / Δt`. If `v_est` drops to 0 while `idx` advances quickly, the speed
  loop is broken and **no gain will fix it**.
- Does `age` stay low? Frequent spikes indicate jumps in `/ips`.
- Does `thr` get stuck at `0.000` or at `max_throttle`? A sign of *windup* or a badly
  calibrated feedforward.

**2. Calibrate the feedforward.** On a straight segment at steady speed, note `thr` and `v_est`:
`throttle_feedforward_per_mps ≈ thr / v_est`. With this term set correctly, the PID
correction (`pid=` in the log) should stay small.

**3. Tune the lookahead before the gains.** In Pure Pursuit, `min_lookahead_m` is the
main lever:

| Symptom | Adjustment |
|---|---|
| Weaves / oversteers | Increase `min_lookahead_m` |
| Runs wide in curves (understeer) | Decrease `min_lookahead_m` |

It must be **greater than the latency offset** (`v * typical_age`).

> 💡 **The lookahead turned out to be the decisive lever for the fast lap.** It is tempting
> to think that a short lookahead tracks the line more precisely and allows going faster;
> in this system the opposite happens. With a delayed pose, a short lookahead is equivalent to
> high gain, which is exactly what destabilizes a loop with latency. Going from `1.3` to
> `1.8` lowered steering demand **and** improved lap time simultaneously, and only then
> did raising the speed become viable: previous attempts to go faster without touching the lookahead
> ended in collisions. Beyond ~2.6 m the error grows again, because the vehicle
> starts cutting corners.

**3b. Increase speed only after you have steering margin.** Order matters: first
find the configuration that minimizes steering effort at constant speed, and that
freed-up margin is what is later "spent" on speed.

**4. Speed profile.** Raise `base_speed` in small steps while watching `e_y` in the log.
If `v_target` stays pinned at `min_speed` for most of the lap, `curvature_gain` is
too high. If the car moves jerkily, `min_speed` may be below the threshold at
which the vehicle moves steadily.

**5. Steering gains** (`kp_steer`, `kd_steer`, `k_cte`): only apply in Stanley mode
(`use_pure_pursuit: false`).

## 📌 Notes and known limitations

**`/ips` latency is the factor that limits top speed.** The AutoDRIVE bridge
talks to Unity over a websocket, and the pose arrives irregularly: most of the
time every 0.0–0.2 s, but with spikes of up to 0.8 s. During a spike the vehicle moves
blindly — almost 1.4 m at Test 2 speed. **It is not a CPU or track-width
problem**: the cadence is set by Unity and the websocket, not by the available cores. It can be
measured with `ros2 topic hz /autodrive/f1tenth_1/ips` (both the mean and the spread matter).

What this project shows is that this limit **is not fixed**: it depends on how much maneuvering
margin the controller has left when the jump arrives. With the original short lookahead, the
maximum stable speed was `base_speed ≈ 1.1`; with the long lookahead and tuned latency
compensation, the same hardware and the same simulator sustain a lap at more than double the
average speed. The freed-up steering margin is what turns into speed.

**About using simulation for tuning.** During development a kinematic
bicycle model was used to narrow down the search space before testing on track. It was useful
for organizing experiments, but its absolute predictions should be taken with caution: it predicted
the time of one configuration to the millisecond, yet it was **pessimistic** about
the final configuration (it predicted ~19.5 s where the track gave 16.801 s), and it also
systematically overestimated the lateral error by a factor of ~3. It helps decide *what to try*, not
*what is correct*: every configuration documented here has been verified on track.

**The path contains a curvature spike near the `goal`.** The PCHIP smoother forces the path to pass
exactly through the `goal`, which leaves a very high local curvature (~3.7 1/m versus the physical
limit of 1.75 1/m). Measured over a 0.5 m window it drops to ~1.7 1/m, and in practice the
Pure Pursuit *lookahead* absorbs it. The node emits an informational warning at startup about
the margin consumed; it does not prevent completing laps.

**Other notes:**

- The map has a strip of mapping noise on the right edge (approx. `x∈[1.3, 1.6]`,
  `y∈[-2, 2]`); it does not interfere with the planned path.
- The "virtual wall" is a design decision to force the full lap; **it does not physically exist
  in the simulator**. That is why the circuit-closing bridge can cross it.
- The lap counter uses `path_xy[0]` as the finish line: if the planner's `start` is
  changed, the finish line moves with it.
- The crossing instant is evaluated at `control_frequency` (10 Hz), so lap times
  have an uncertainty of ~0.1 s. Tenths are reliable; milliseconds are cosmetic.
- If the CSV does not contain the `yaw_rad` column (e.g. when using `raw_path.csv`), the node computes the
  yaw by finite differences.
- Check the topic names (`steering_command`, `throttle_command`, `ips`, `imu`)
  with `ros2 topic list`: they may vary depending on the devkit version and are configurable in the
  YAML without rebuilding.

## 🔧 Troubleshooting

| Symptom | Likely cause | Fix |
|---|---|---|
| `OSError: [Errno 98] Address already in use: ('', 4567)` | Zombie bridge from a previous run holding the port | `sudo fuser -k 4567/tcp` and relaunch. Rebooting the machine also works |
| The node loads the path and **prints nothing else** | There is no `map -> f1tenth_1` TF: `sim_tf_broadcaster_node` is missing or the bridge is not publishing | Check with `ros2 topic hz /tf` and `ros2 topic hz /autodrive/f1tenth_1/ips`. Since this version the node warns about it every 2 s |
| `Stale TF for f1tenth_1 (NNNs)` with a very large N | An orphan process is republishing an old pose | `ps aux \| grep sim_tf_broadcaster`, kill the leftovers, or reboot the machine |
| The TF looks fine but the car does not move | Autonomous mode disabled in the AutoDRIVE interface | Enable it from the simulator UI |
| The car turns the wrong way in every curve | `steering_sign` inverted | `ros2 param set /pid_controller_node steering_sign -1.0` (or `1.0`) |
| I changed the YAML and it has no effect | The node reads the copy in `install/`, not the one in `src/` | `colcon build --packages-select f1tenth_pid_controller && source install/setup.bash` |
| `Warning: TF_OLD_DATA ... buffer_core.cpp` | Emitted by `tf2` (C++) directly to stderr; it does **not** go through ROS logging, so `debug_logging` does not control it | Filter the output: `... 2>&1 \| grep -v -e TF_OLD_DATA -e buffer_core -e "Possible reasons"` |
| `package not found` when launching | The workspace was not sourced in that terminal | `source install/setup.bash` (must be done in **every** terminal) |

## Author

Shirley Andrea — Individual project. Implemented algorithms: **Dijkstra** (global
planning, Part B) and **PID** (trajectory tracking, Part C).
