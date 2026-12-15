# Autonomous Frontier-Exploration & Mapping AMR

<!-- portfolio-context -->
**Research track — Control.** Autonomous mapping and navigation as a reference robotics application. [Research index](https://github.com/adityamourya-hub).
<!-- /portfolio-context -->


A ROS 2 robot that explores an unknown environment on its own: it builds a map with SLAM, picks the nearest frontier of unexplored space, navigates there while avoiding obstacles, and keeps going until the map is complete — then saves the result.

Everything runs in simulation (Gazebo Harmonic + RViz2), so there's no hardware to set up. It's a full autonomy stack: **slam_toolbox → Nav2 → explore_lite → custom completion monitor**.

## Demo: the exploration logic running end to end

![Exploration run](docs/demo/exploration.gif)

This animation is a real run of `demo/explore_sim.py` on 2026-12-12. It is a **lightweight 2D
Python simulation, not Gazebo**: it loads every box from this repo's
`cluttered_warehouse.sdf`, ray-casts the URDF's 360-beam 8 m LiDAR from the default spawn pose,
and lets the repo's own `frontier_utils.analyze_map()` and `CompletionTracker` (with the
launch-file parameters) choose frontiers and decide when to stop. Goals are scored with the
`explore.yaml` weights. Mapping assumes perfect odometry and paths come from grid A*, standing in
for slam_toolbox and Nav2.

In this run the robot visited 18 frontiers over 48 m of driving. At t = 164 s the completion
monitor declared the map finished (no frontier ≥ 0.5 m left), with 100 % of the obstacle-free
floor mapped. Orange = frontier cells, blue = path, red cross = current goal.

| Final map | Unit tests + run log |
|---|---|
| ![Final map](docs/demo/exploration_final.png) | ![Run log](docs/demo/run_log.png) |

Reproduce with `pip install numpy scipy opencv-python pillow && python3 demo/explore_sim.py`.

<!-- Gazebo slot: add a screen recording of `scripts/start_workstation.sh` (Gazebo + RViz2 +
     explore_lite) and the saved map (docs/demo/gazebo_run.gif, docs/demo/saved_map.png) here. -->

The picture below is a drawn **illustration** of the intended workstation layout, not a screenshot:

![Workstation screen (illustration)](docs/screen_layout.png)

## What it does

- Drives a differential-drive robot with a 2D LiDAR through a cluttered 12 × 10 m warehouse
- Builds an occupancy-grid map online (white = free, black = walls, grey = unknown)
- Detects frontiers — the boundary between known free space and unknown space — and plans goals there
- Plans and follows paths with Nav2, slowing down in narrow aisles and recovering from blocked paths
- Detects when exploration is "done" (map stopped growing) and saves the map automatically

## Architecture

![Data pipeline](docs/pipeline.png)

```
Gazebo LiDAR ──/scan──┐
Gazebo wheels ─/odom──┼──> slam_toolbox ──/map──> Nav2 global costmap ──> explore_lite ──goal──> Nav2
                      │         │                                                               │
                      │     map→odom TF                                         /cmd_vel <──────┘
                      └──> Nav2 local costmap (obstacles)              exploration_monitor ──> saved map
```

The interesting parts live in `amr_exploration/`:

- `frontier_utils.py` — pure-Python frontier detection over the occupancy grid (no ROS dependency, unit-tested)
- `exploration_monitor.py` — watches mapped area over time, declares exploration complete, triggers map save
- `nav2_params.yaml`, `slam_toolbox.yaml`, `explore.yaml` — tuned configs for narrow aisles and repetitive geometry

TF tree and who publishes each transform: [`docs/tf_tree.png`](docs/tf_tree.png). True warehouse layout for comparing maps: [`docs/world_layout.png`](docs/world_layout.png).

## Repository layout

```
├── README.md
├── INTERVIEW_QA.md               ← design decisions, tuning rationale, follow-up questions
├── docs/                         ← screen layout, pipeline, TF tree, world layout
├── scripts/
│   ├── install_deps.sh           ← apt packages + explore_lite from source + colcon build
│   ├── start_workstation.sh      ← tmux layout for the full run
│   ├── check_system.sh           ← "is everything running?" health check
│   └── save_map.sh               ← save the map manually
├── .vscode/                      ← tasks (build, test, launch), settings
└── robot_ws/
    └── src/
        ├── amr_description/      ← the robot and its world
        │   ├── urdf/amr.urdf.xacro           (chassis, wheels, LiDAR, IMU, Gazebo plugins)
        │   ├── worlds/cluttered_warehouse.sdf
        │   ├── config/gz_bridge_exploration.yaml
        │   └── launch/sim.launch.py          (Gazebo + spawn + robot_state_publisher + bridge)
        └── amr_exploration/      ← the autonomy stack
            ├── config/nav2_params.yaml
            ├── config/slam_toolbox.yaml
            ├── config/explore.yaml
            ├── launch/exploration.launch.py  (everything, in the right order)
            ├── amr_exploration/frontier_utils.py
            ├── amr_exploration/exploration_monitor.py
            ├── rviz/exploration.rviz
            └── test/test_frontier_utils.py   (12 tests)
```

## Getting started

### Prerequisites

- Ubuntu 24.04 (or 22.04 — the workflow is identical) with **ROS 2 Jazzy** (or Humble), **Gazebo Harmonic** (or Garden), Nav2, `slam_toolbox`, `colcon`, `rosdep`, `tmux`
- A helper repo with the base install script lives at [adityamourya-hub/workstation](https://github.com/adityamourya-hub/workstation); `scripts/install_deps.sh` here covers everything else this project needs

### Install

```bash
bash scripts/install_deps.sh          # first time only: apt deps + explore_lite + colcon build
```

### Run the full exploration

```bash
bash scripts/start_workstation.sh     # opens Gazebo, RViz2, and a tmux layout
# or headless:
ros2 launch amr_exploration exploration.launch.py
ros2 topic echo /exploration/status --field data   # known area, frontier count, done flag
```

You'll see green frontier markers appear in RViz. The robot visits them on its own, the map fills in, and the monitor logs `Exploration complete` and saves the map to `~/maps/`.

To sanity-check that everything is alive at any point:

```bash
bash scripts/check_system.sh          # topics, nodes, TF chain, Nav2 lifecycle states
```

## Building and driving it step by step

The launch file brings everything up at once, but it's worth knowing the layers:

```bash
cd robot_ws && colcon build --symlink-install && source install/setup.bash

# 1. Robot + LiDAR alone
ros2 launch amr_description sim.launch.py
ros2 topic hz /scan                   # ~10 Hz

# 2. Hand-drive while SLAM maps
ros2 launch slam_toolbox online_async_launch.py \
    slam_params_file:=src/amr_exploration/config/slam_toolbox.yaml use_sim_time:=true
ros2 run teleop_twist_keyboard teleop_twist_keyboard

# 3. Add Nav2, send a goal by hand in RViz
ros2 launch amr_exploration exploration.launch.py explore:=false

# 4. Full autonomy
ros2 launch amr_exploration exploration.launch.py
```

`--symlink-install` means Python and YAML edits apply without rebuilding. `ros2 run tf2_tools view_frames` writes a PDF of the TF tree (`odom → base_footprint → base_link → lidar_link`) whenever something looks misplaced in RViz.

## Testing

```bash
cd robot_ws/src/amr_exploration && python3 -m pytest -q test/   # 12 tests, no ROS needed
```

Beyond unit tests, verification is layer-by-layer: confirm `/scan` publishes, confirm the TF tree is correct, build a map by hand before trusting the explorer, then check the saved map against the true layout — straight walls, open doorways, no doubled walls (a doubled wall usually means a bad loop closure).

## Things that bit me (and how I fixed them)

| Symptom | Cause | Fix |
|---|---|---|
| Scan rotated/offset in RViz | URDF→SDF merge stamps the scan with the wrong frame | `<gz_frame_id>lidar_link</gz_frame_id>` on the sensor |
| Exploration finishes instantly | Global costmap treats unknown space as free → no frontiers | `track_unknown_space: true` |
| Most frontier goals rejected | Planner refuses to plan into unknown cells | `allow_unknown: true` in NavFn |
| Robot crawls in 0.8 m aisles | Default inflation makes the whole aisle expensive | Inflation 0.35 m / k = 5; polygon footprint |
| Two shelf rows merged into one | False loop closure on repeating geometry | Stricter loop-closure response and chain length |
| explore_lite's first goal rejected | Nav2 not yet active when explore_lite starts | Delay explore_lite 15 s (proper fix: wait for lifecycle `active`) |
| Exploration never "finishes" | A frontier behind a shelf is unreachable but still counted | Monitor also stops when the map hasn't grown for 90 s |

## Status

Working end-to-end in simulation. Honest limits: it's a differential-drive robot in a known-size world, loop closure is tuned for this specific warehouse (repetitive shelf geometry is the hard case), and there's no dynamic obstacles — a moving person would need the local costmap's obstacle layer exercised more aggressively.

## Docs

- [`INTERVIEW_QA.md`](INTERVIEW_QA.md) — design decisions with numbers (inflation maths, loop-closure thresholds, how "done" is decided) and likely follow-up questions
- [`docs/`](docs/) — screen layout, pipeline diagram, TF tree, world layout
