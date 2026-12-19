# Autonomous Frontier-Exploration & Mapping AMR

<!-- portfolio-context -->
**Research track — Control.** Autonomous mapping and navigation as a reference robotics application. [Research index](https://github.com/adityamourya-hub).
<!-- /portfolio-context -->

A ROS 2 robot that maps an unknown building **on its own**. It builds a map with SLAM, chooses the most promising edge of unexplored space (a *frontier*), drives there with Nav2 while avoiding obstacles, and repeats until nothing reachable is left. Then it saves the map.

Everything runs in simulation (Gazebo Harmonic + RViz2), so no hardware is needed. It is a complete autonomy stack: **slam_toolbox → Nav2 → explore_lite → a custom completion monitor**.

| | |
|---|---|
| **Robot type** | Differential-drive AMR (autonomous mobile robot), 2D LiDAR + IMU |
| **Robotics layers covered** | Robot modelling (URDF) · simulation · SLAM · costmaps · global/local planning · exploration · mission logic |
| **Runs on** | Ubuntu 24.04 · ROS 2 Jazzy · Gazebo Harmonic (Humble/Fortress notes in [workstation](https://github.com/adityamourya-hub/workstation/blob/main/setup/HUMBLE_NOTES.md)) |
| **Status** | Exploration logic tested (12/12 tests) and demonstrated in a 2D simulator using the real world file. Gazebo recording pending; see [Status](#status-limits-and-roadmap) |

**Contents:** [Demo](#demo) · [Concepts](#robotics-concepts-in-this-project) · [Architecture](#architecture) · [How it works](#how-it-works-step-by-step) · [Tuning](#tuning-decisions-with-numbers) · [How it's done in industry](#how-professionals-build-this) · [Getting started](#getting-started) · [Testing](#testing-and-verification) · [Roadmap](#status-limits-and-roadmap)

---

## Demo

![Exploration run](docs/demo/exploration.gif)

A run of `demo/explore_sim.py` on 2026-12-12. It is a **lightweight 2D Python simulation, not Gazebo**: it loads every box from this repo's `cluttered_warehouse.sdf`, ray-casts the URDF's 360-beam, 8 m LiDAR from the default spawn pose, and lets the repo's own `frontier_utils.analyze_map()` and `CompletionTracker` (with the launch-file parameters) choose frontiers and decide when to stop. Goals are scored with the `explore.yaml` weights. Mapping assumes perfect odometry, and paths come from grid A*, standing in for slam_toolbox and Nav2.

In this run the robot visited 18 frontiers over 48 m of driving. At t = 164 s the completion monitor declared the map finished (no frontier ≥ 0.5 m left), with 100 % of the obstacle-free floor mapped. Orange = frontier cells, blue = path, red cross = current goal.

| Final map | Unit tests + run log |
|---|---|
| ![Final map](docs/demo/exploration_final.png) | ![Run log](docs/demo/run_log.png) |

```bash
pip install numpy scipy opencv-python pillow && python3 demo/explore_sim.py
```

<!-- Gazebo slot: add a screen recording of `scripts/start_workstation.sh` (Gazebo + RViz2 +
     explore_lite) and the saved map (docs/demo/gazebo_run.gif, docs/demo/saved_map.png) here. -->

The picture below is a drawn **illustration** of the intended workstation layout, not a screenshot:

![Workstation screen (illustration)](docs/screen_layout.png)

---

## Robotics concepts in this project

| Concept | What it means | Where it lives here |
|---|---|---|
| **URDF / Xacro** | An XML description of the robot: links (rigid parts), joints, sensors, masses and inertias. Xacro adds variables and macros. | `amr_description/urdf/amr.urdf.xacro` |
| **TF tree / coordinate frames** | Every sensor reading has a frame. TF2 keeps the transforms between frames so a LiDAR point can be expressed in the map. | `map → odom → base_footprint → base_link → lidar_link` |
| **Odometry** | An estimate of motion from wheel rotation. Smooth, but it drifts without limit. | Gazebo DiffDrive → `/odom` + `odom → base_footprint` |
| **2D LiDAR scan** | A ring of range measurements: 360 beams, 0.12–8 m, 10 Hz here. Each beam (r, θ) becomes a point `x = r·cosθ`, `y = r·sinθ`. | URDF `gpu_lidar` sensor → `/scan` |
| **Occupancy grid** | The map as a grid of cells (5 cm here). Each cell is free (0), occupied (100) or unknown (−1). | `/map` from slam_toolbox |
| **SLAM** | Simultaneous Localisation And Mapping: build the map and locate the robot in it at the same time. | slam_toolbox (online async) |
| **Scan matching** | Find the rigid motion (rotation + translation) that best aligns a new scan with the map. Gives a correction for odometry drift. | slam_toolbox correlative matcher |
| **Pose graph & loop closure** | Each node is a robot pose; edges are measured motions. When the robot recognises a place it has seen before, a *loop closure* edge is added and the whole graph is re-optimised (here with Ceres, non-linear least squares). | `slam_toolbox.yaml` loop-closure section |
| **`map → odom` transform** | SLAM's drift correction. Odometry stays smooth in `odom`; SLAM publishes how `odom` is offset in `map`. | slam_toolbox, 50 Hz |
| **Costmap** | A grid of traversal cost for the planner: lethal obstacles, an inflated safety band around them, free space. Built from layers. | Nav2 global + local costmaps |
| **Inflation** | Cost decays with distance from obstacles: `cost = 252·exp(−k·(d − r_inscribed))`, so paths keep clear of walls. | `inflation_radius 0.35`, `cost_scaling_factor 5.0` |
| **Global planner** | Finds a collision-free path on the whole costmap (Dijkstra/A*-style). | NavFn (`allow_unknown: true`) |
| **Local controller** | Turns the path into velocity commands at high rate, reacting to new obstacles. | Regulated Pure Pursuit @ 20 Hz |
| **Pure pursuit** | Steer towards a point a "lookahead" distance ahead on the path: curvature `κ = 2·y_L / L²`. "Regulated" = slow down on tight curves and near obstacles. | `FollowPath` in `nav2_params.yaml` |
| **Behaviour tree / recovery** | Nav2's navigator is a behaviour tree: plan → follow → on failure, spin/back up/wait and retry. | `bt_navigator`, `behavior_server` |
| **Lifecycle nodes** | ROS 2 nodes with explicit states (unconfigured → inactive → active), so the system starts in a known order. | `lifecycle_manager_navigation` |
| **Frontier** | A free cell next to an unknown cell: the edge of what is known. Driving there reveals new space. | `find_frontier_mask()` |
| **Connected-component labelling** | Grouping touching cells into clusters (8-connected here) to get frontier "objects" with a size and centroid. | `cluster_frontiers()` |
| **Exploration as greedy search** | Score each frontier `cost = 3·distance − 1·size` and go to the cheapest; blacklist ones without progress for 30 s. | explore_lite + `explore.yaml` |

---

## Architecture

### Data flow

```mermaid
flowchart LR
  subgraph GZ["Gazebo Harmonic (world + robot physics)"]
    LIDAR["gpu_lidar<br/>360 beams, 10 Hz"]
    DD["DiffDrive plugin"]
    IMU["IMU 100 Hz"]
  end
  LIDAR -->|/scan| BR["ros_gz_bridge"]
  DD -->|"/odom, TF odom→base_footprint"| BR
  IMU -->|/imu/data| BR
  BR -->|/scan| SLAM["slam_toolbox<br/>online async"]
  BR -->|TF| SLAM
  SLAM -->|"/map (transient-local)"| GC["Nav2 global costmap<br/>static + obstacle + inflation"]
  SLAM -->|"TF map→odom"| GC
  BR -->|/scan| LC["Nav2 local costmap<br/>3×3 m rolling window"]
  GC -->|"/global_costmap/costmap"| EX["explore_lite<br/>frontier scoring"]
  EX -->|"NavigateToPose goal"| BT["bt_navigator"]
  BT --> PL["planner_server<br/>NavFn"]
  BT --> CT["controller_server<br/>Regulated Pure Pursuit"]
  LC --> CT
  CT -->|/cmd_vel_nav| VS["velocity_smoother"]
  VS -->|/cmd_vel| BR2["ros_gz_bridge"] --> DD
  SLAM -->|/map| MON["exploration_monitor<br/>(this repo)"]
  MON -->|"/explore/resume = false"| EX
  MON -->|"save_map, serialize_map"| SLAM
  MON -->|/exploration/status JSON| OUT["status / logs"]
```

### TF tree

```mermaid
flowchart TD
  map -->|"slam_toolbox (map→odom, 50 Hz)"| odom
  odom -->|"Gazebo DiffDrive via bridge"| base_footprint
  base_footprint -->|"robot_state_publisher (fixed)"| base_link
  base_link --> lidar_link
  base_link --> imu_link
  base_link --> left_wheel_link
  base_link --> right_wheel_link
  base_link --> caster_link
```

Exactly one node publishes each transform. Two publishers for the same transform is the most common cause of a robot that "flickers" in RViz. A rendered version with publishers is in [`docs/tf_tree.png`](docs/tf_tree.png).

### Startup order

| t | Started | Why then |
|---|---|---|
| 0 s | Gazebo, robot spawn, bridge, robot_state_publisher | Everything else needs `/scan`, `/clock` and TF |
| 0 s | slam_toolbox (lifecycle, via upstream launch file) | Needs `/scan` and `odom→base_footprint`; produces `/map` and `map→odom` |
| 0 s | Nav2 servers + lifecycle manager | Lifecycle manager waits for TF before activating |
| 0 s | exploration_monitor | Passive until `/map` arrives; 30 s warm-up |
| 15 s | explore_lite | Needs a first `/map` and an *active* Nav2 action server, or its first goal is rejected |

---

## How it works, step by step

**1. Mapping.** slam_toolbox takes each `/scan`, matches it against recent scans, and adds a pose-graph node every 0.2 m or 0.2 rad of motion. When a scan matches an older part of the map strongly enough (a chain of 12 consecutive scans, response ≥ 0.40 coarse / 0.50 fine), it adds a loop-closure edge and Ceres re-optimises the graph. The occupancy grid is re-rendered every 2 s.

**2. Costmaps.** The **global costmap** stacks the SLAM map (static layer), live LiDAR obstacles, and inflation. `track_unknown_space: true` keeps unknown cells unknown instead of treating them as free; without it there are no frontiers and exploration "finishes" instantly. The **local costmap** is a 3 × 3 m window around the robot from live scans only.

**3. Choosing a frontier (explore_lite).** Every 4 s it finds frontiers on the global costmap and scores each:

```text
cost = potential_scale · distance_to_robot  +  orientation_scale · heading_change  −  gain_scale · frontier_size
     =       3.0       · d                  +        0.0        · Δψ              −     1.0    · size
```

The cheapest frontier becomes a `NavigateToPose` goal. Reading the costmap rather than the raw map means goals inside the inflation band score badly, so the robot isn't sent to hug walls. `orientation_scale` is 0 because a differential-drive robot turns in place.

**4. Driving there (Nav2).** NavFn plans across the costmap. `allow_unknown: true` matters: every frontier sits next to unknown space, and without it the planner rejects most goals. Regulated Pure Pursuit follows the path at up to 0.3 m/s, with lookahead scaled by speed (0.25–0.9 m) and speed reduced where inflation cost is high. The velocity smoother limits acceleration before `/cmd_vel` reaches Gazebo. If progress stalls, the behaviour tree runs spin / back-up / wait recoveries.

**5. Deciding when it's done (this repo).** explore_lite alone stops only when it has no *reachable* frontier, and it blacklists ones it failed to reach, so a frontier behind a shelf can stay in the map forever. `exploration_monitor` re-analyses `/map` every 2 s with `frontier_utils.analyze_map()` and the `CompletionTracker` declares completion when, after a 30 s warm-up, **either**

- no frontier cluster is at least 0.5 m long, **or**
- the known area has not grown by 0.5 m² for 90 s (the honest definition of "nothing left this robot can reach").

**6. Finishing.** The monitor publishes `/explore/resume = false`, then calls slam_toolbox's `save_map` (→ `.pgm` + `.yaml` for Nav2's map server) and `serialize_map` (→ `.posegraph` + `.data`, so mapping or localisation can resume later). explore_lite's `return_to_init: true` drives the robot back to its start pose.

### Frontier detection, vectorised

`find_frontier_mask()` uses no Python loops:

```python
free    = (grid >= 0) & (grid <= free_max)          # 0..25 counts as free
unknown = grid == -1
p = np.pad(unknown, 1, constant_values=False)        # the map border is never a frontier
unknown_neighbour = p[:-2,1:-1] | p[2:,1:-1] | p[1:-1,:-2] | p[1:-1,2:]   # 4-connected
frontier = free & unknown_neighbour
```

`cluster_frontiers()` then labels 8-connected clusters with `scipy.ndimage.label`, drops ones shorter than `min_frontier_size`, and converts each centroid from (row, col) to metres in the map frame: `x = origin_x + (col + 0.5)·resolution`.

---

## Tuning decisions with numbers

| Parameter | Value | Upstream default | Reason |
|---|---|---|---|
| `inflation_radius` / `cost_scaling_factor` | 0.35 m / 5.0 | 0.55 m / 3.0 | Robot footprint is 0.34 × 0.30 m (inscribed radius 0.15 m). In a 0.8 m aisle the centre line is 0.40 m from each shelf, outside a 0.35 m inflation band, so cost is 0 there (with the defaults it is ≈ 119) and the robot doesn't crawl |
| Footprint | polygon `[[0.17,0.15],…]` | `robot_radius` | A circle around a box over-estimates width and closes off narrow aisles |
| `inflation_cost_scaling_factor` (RPP) | 5.0 | — | Must equal the costmap's `cost_scaling_factor`, or speed regulation reads cost wrongly |
| `loop_match_minimum_chain_size` | 12 | 10 | Shelf rows look alike; a false loop closure bends the whole map, a missed one costs little |
| `loop_match_minimum_response_coarse/fine` | 0.40 / 0.50 | 0.35 / 0.45 | Same reason: stricter acceptance |
| `minimum_travel_distance/heading` | 0.2 m / 0.2 rad | 0.5 / 0.5 | More graph nodes in a cluttered 12 × 10 m room |
| `map_update_interval` | 2.0 s | 5.0 s | explore_lite and Nav2 see newly mapped space sooner |
| `max_laser_range` | 8.0 m | 20.0 m | Matches the simulated LiDAR; beyond that is noise |
| `stall_timeout_s` | 90 s | — | Long enough for a recovery behaviour plus a re-plan; short enough to end the run |

More reasoning and likely follow-up questions: [`INTERVIEW_QA.md`](INTERVIEW_QA.md).

---

## How professionals build this

| Area | This repo | Production practice |
|---|---|---|
| **Mapping** | Robot explores and maps autonomously, once | Usually a **mapping run** (often tele-operated or supervised), a human cleans up the map (doors, no-go zones, keep-out filters), then robots **localise** on the fixed map |
| **Localisation after mapping** | slam_toolbox keeps mapping | AMCL or slam_toolbox in localisation mode on a saved map; 3D LiDAR localisation for large sites |
| **Global planning** | NavFn (Dijkstra) | Smac planners (Hybrid-A*, State Lattice) for kinematic feasibility; route graphs for fixed lanes in warehouses |
| **Local control** | Regulated Pure Pursuit | RPP, MPPI (model predictive path integral) or DWB depending on vehicle and environment |
| **Safety** | Costmap inflation only | Independent safety layer below Nav2 (e.g. Nav2 [Collision Monitor](https://docs.nav2.org/configuration/packages/configuring-collision-monitor.html)) **and** a certified safety laser scanner with hardware protective stop |
| **Dynamic obstacles** | Static warehouse | People and forklifts tracked, speed zones, keep-out filters, sometimes detection-based costmap layers |
| **Exploration** | Greedy frontier selection | Information-gain / next-best-view planners, multi-robot coordination; often avoided entirely in commercial deployments in favour of supervised mapping |
| **Startup** | 15 s timer before explore_lite | Wait on lifecycle state `active` and action-server availability, not wall time |
| **Fleet & ops** | Single robot, local tmux | Fleet manager (e.g. Open-RMF), map versioning, remote monitoring, logs shipped to a backend |
| **Validation** | Unit tests + 2D sim + map vs ground truth | Scenario suites in simulation on every commit, then site acceptance tests with success-rate and intervention metrics |

---

## Repository layout

```
├── README.md
├── INTERVIEW_QA.md                     design decisions, tuning maths, follow-up questions
├── demo/explore_sim.py                 2D simulator used for the GIF (uses the real world + monitor)
├── docs/                               pipeline, TF tree, world layout, screen illustration, demo images
├── scripts/
│   ├── install_deps.sh                 apt packages + explore_lite from source + colcon build
│   ├── start_workstation.sh            tmux layout for the full run
│   ├── check_system.sh                 "is everything running?" health check
│   └── save_map.sh                     save the map manually
└── robot_ws/src/
    ├── amr_description/                the robot and its world
    │   ├── urdf/amr.urdf.xacro           chassis, wheels, LiDAR, IMU, Gazebo plugins
    │   ├── worlds/cluttered_warehouse.sdf
    │   ├── config/gz_bridge_exploration.yaml   every Gazebo↔ROS topic, with direction
    │   └── launch/sim.launch.py          Gazebo + spawn + robot_state_publisher + bridge
    └── amr_exploration/                the autonomy stack
        ├── config/nav2_params.yaml       costmaps, planner, controller, behaviours
        ├── config/slam_toolbox.yaml      TUNED lines are commented
        ├── config/explore.yaml           frontier scoring weights
        ├── launch/exploration.launch.py  everything, in the right order
        ├── amr_exploration/frontier_utils.py       ROS-free frontier + completion logic
        ├── amr_exploration/exploration_monitor.py  ROS 2 node: status, stop, save
        ├── rviz/exploration.rviz
        └── test/test_frontier_utils.py   12 tests
```

---

## Getting started

### Prerequisites

Ubuntu 24.04 with ROS 2 Jazzy, Gazebo Harmonic, Nav2, slam_toolbox, colcon, rosdep and tmux. The base install script is in [workstation](https://github.com/adityamourya-hub/workstation); `scripts/install_deps.sh` here adds the rest.

```bash
bash scripts/install_deps.sh          # first time only: apt deps + explore_lite + colcon build
```

### Run the full exploration

```bash
bash scripts/start_workstation.sh     # Gazebo, RViz2 and a tmux layout
# or headless:
ros2 launch amr_exploration exploration.launch.py headless:=true rviz:=false
ros2 topic echo /exploration/status --field data   # known area, frontier count, done flag
bash scripts/check_system.sh          # topics, nodes, TF chain, Nav2 lifecycle states
```

Green frontier markers appear in RViz, the robot visits them, the map fills in, and the monitor logs `Exploration complete` and saves the map to `~/maps/`.

### Build it up layer by layer

```bash
cd robot_ws && colcon build --symlink-install && source install/setup.bash

ros2 launch amr_description sim.launch.py                     # 1. robot + LiDAR
ros2 topic hz /scan                                           #    ~10 Hz

ros2 launch slam_toolbox online_async_launch.py \             # 2. hand-drive while SLAM maps
    slam_params_file:=src/amr_exploration/config/slam_toolbox.yaml use_sim_time:=true
ros2 run teleop_twist_keyboard teleop_twist_keyboard

ros2 launch amr_exploration exploration.launch.py explore:=false   # 3. Nav2, click goals in RViz
ros2 launch amr_exploration exploration.launch.py                  # 4. full autonomy
```

`--symlink-install` means Python and YAML edits apply without rebuilding. `ros2 run tf2_tools view_frames` writes a PDF of the TF tree whenever something looks misplaced.

---

## Testing and verification

```bash
cd robot_ws/src/amr_exploration && python3 -m pytest -q test/   # 12 passed, no ROS needed (re-checked 2026-12-19)
```

| Level | What is checked |
|---|---|
| Unit | Frontier mask on hand-made grids, border handling, clustering and centroids in metres, min-size filter, completion by "no frontiers" and by "stall", warm-up |
| 2D simulation | Full exploration of the real warehouse geometry with the real monitor (`demo/explore_sim.py`) |
| Gazebo, layer by layer | `/scan` publishes → TF tree correct → hand-built map looks right → autonomous run |
| Map quality | Saved map vs the true layout ([`docs/world_layout.png`](docs/world_layout.png)): straight walls, open doorways, no doubled walls (a doubled wall usually means a bad loop closure) |

---

## Things that bit me

| Symptom | Cause | Fix |
|---|---|---|
| Scan rotated/offset in RViz | URDF→SDF merge stamps the scan with the wrong frame | `<gz_frame_id>lidar_link</gz_frame_id>` on the sensor |
| Exploration finishes instantly | Global costmap treats unknown space as free → no frontiers | `track_unknown_space: true` |
| Most frontier goals rejected | Planner refuses to plan into unknown cells | `allow_unknown: true` in NavFn |
| Robot crawls in 0.8 m aisles | Default inflation makes the whole aisle expensive | Inflation 0.35 m / k = 5; polygon footprint |
| Two shelf rows merged into one | False loop closure on repeating geometry | Stricter loop-closure response and chain length |
| explore_lite's first goal rejected | Nav2 not yet active when explore_lite starts | Delay explore_lite 15 s (proper fix: wait for lifecycle `active`) |
| Exploration never "finishes" | A frontier behind a shelf is unreachable but still counted | Monitor also stops when the map hasn't grown for 90 s |

---

## Status, limits and roadmap

**Works:** frontier logic and completion monitor (unit-tested and demonstrated on the real world geometry); full launch, configs and tooling for Gazebo.

**Honest limits**

- The 2D demo assumes perfect odometry and A* paths; the Gazebo recording is still to be added.
- Loop-closure thresholds are tuned for this warehouse; repetitive geometry is the hard case.
- No dynamic obstacles; a walking person would exercise the obstacle layer much harder.
- explore_lite's start is a fixed 15 s delay rather than a lifecycle check.
- Map quality is judged by eye, not with a metric.

**Roadmap (in order)**

1. Record the Gazebo run and add the saved map next to the true layout.
2. Replace the 15 s timer with a wait on Nav2 lifecycle state / action-server availability.
3. Add a map-quality metric: occupied-cell precision/recall against a rasterised `cluttered_warehouse.sdf`.
4. Add Nav2 Collision Monitor below the controller as an independent safety layer.
5. Fuse IMU + wheel odometry with the EKF from [lidar_imu_sensor](https://github.com/adityamourya-hub/lidar_imu_sensor) instead of raw DiffDrive odometry.
6. Try Smac Hybrid-A* and MPPI and compare exploration time and path length.
7. Second phase: localise on the saved map (AMCL or slam_toolbox localisation mode) and run waypoint missions.
8. Moving actors in Gazebo to test dynamic-obstacle handling.

---

## Where to study each concept

| Topic | Study |
|---|---|
| Frames, transforms, URDF | Handbook ch. 3.2–3.3 and 13; [TF2 tutorials](https://docs.ros.org/en/jazzy/Tutorials/Intermediate/Tf2/Tf2-Main.html) |
| LiDAR geometry, occupancy grids | Handbook ch. 2.3, 6, 9.2 |
| SLAM, scan matching, loop closure, pose graphs | Handbook ch. 9; *Probabilistic Robotics* (Thrun, Burgard, Fox) |
| Path planning (Dijkstra, A*), costmaps, pure pursuit | Handbook ch. 10; [Nav2 docs](https://docs.nav2.org/) |
| Behaviour trees, lifecycle nodes | Handbook ch. 13–14 |

## Related projects

Part of a set that shares one [workstation](https://github.com/adityamourya-hub/workstation): [lidar_imu_sensor](https://github.com/adityamourya-hub/lidar_imu_sensor) uses the same robot and world for EKF fusion · [microros-obstacle-rover](https://github.com/adityamourya-hub/microros-obstacle-rover) (real hardware) · [gps_spoofing_detection](https://github.com/adityamourya-hub/gps_spoofing_detection) · [fpga_dvs_event_processing](https://github.com/adityamourya-hub/fpga_dvs_event_processing).

## Docs

- [`INTERVIEW_QA.md`](INTERVIEW_QA.md) — design decisions with numbers (inflation maths, loop-closure thresholds, how "done" is decided) and likely follow-up questions
- [`docs/`](docs/) — pipeline diagram, TF tree, world layout, screen layout
