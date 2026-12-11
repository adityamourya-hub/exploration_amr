# 1. Autonomous Frontier-Exploration & Mapping AMR

**ROS 2 · Nav2 · slam_toolbox · explore_lite · Gazebo · RViz2**

> **This is a technical reconstruction of the workstation.** It shows what the setup, screen and workflow look like
> when this project is built with the code in this folder. Only describe the parts you have actually run. Do the
> walkthrough below once and you will have run all of it.

![Project 1 workstation screen](docs/screen_layout.png)

## Your workstation

**An Ubuntu 24.04 laptop running ROS 2 Jazzy, Gazebo Harmonic, RViz2 and VS Code, with tmux in the terminal.**
No robot hardware: the robot, its LiDAR and the warehouse are all simulated.
On Ubuntu 22.04 + Humble the workflow is identical; see [`HUMBLE_NOTES.md`](../00_common_workstation/setup/HUMBLE_NOTES.md) for the few edits.

The screen has four working areas:

| Area | What you see there | Why you look at it |
|---|---|---|
| **Gazebo** (top left) | The robot driving through a 12 × 10 m cluttered warehouse, with LiDAR rays | Confirms the *physical* behaviour: is it stuck, colliding, turning in place? |
| **RViz2** (top right) | The map growing (white = free, black = walls, grey = unknown), the laser scan, costmaps, green frontier markers, the blue planned path | Shows what the *robot believes*. Most debugging happens here. |
| **VS Code** (bottom left) | `robot_ws/src`: launch files, URDF/xacro, YAML configs, Python nodes | Where you tune parameters and write code |
| **Terminals** (bottom right) | tmux session `amr_explore`: launch logs, `ros2 topic hz`, `/exploration/status`, `tf2_echo` | Shows whether data is *flowing*, and at what rate |

`bash scripts/start_workstation.sh` opens exactly this terminal layout; Gazebo and RViz2 open as their own windows.

## What was installed?

| Software | Purpose | Installed by |
|---|---|---|
| Ubuntu 24.04 LTS | Operating system | (base) |
| ROS 2 Jazzy (desktop) | Robotics middleware: nodes, topics, TF, launch, RViz2, rqt | [`install_ros2_jazzy.sh`](../00_common_workstation/setup/install_ros2_jazzy.sh) |
| Gazebo Harmonic + `ros_gz` | Robot + world simulation, ROS↔Gazebo bridge | same |
| Nav2 | Path planning, obstacle avoidance, behaviour trees | [`scripts/install_deps.sh`](scripts/install_deps.sh) |
| slam_toolbox | Builds the occupancy-grid map (SLAM) | same |
| explore_lite (m-explore-ros2) | Frontier exploration: picks where to go next | same (built from source) |
| colcon, rosdep | Build tool and dependency installer | `ros-dev-tools` |
| VS Code (+ Python, YAML, XML extensions) | Editing code and configs | [`.vscode/`](.vscode) |
| tmux | Several terminals in one window | base script |
| pytest, numpy, scipy | Unit tests for the frontier logic | base script |

Check what is on a machine with `bash ../00_common_workstation/setup/check_workstation.sh`.

## What did your workspace look like?

```
01_frontier_exploration_amr/
├── README.md                     ← this guide
├── INTERVIEW_QA.md               ← design decisions and follow-up questions
├── docs/                         ← screen layout, pipeline, TF tree, world layout
├── scripts/
│   ├── install_deps.sh           ← apt + explore_lite from source + colcon build
│   ├── start_workstation.sh      ← tmux layout
│   ├── check_system.sh           ← "is everything running?" health check
│   └── save_map.sh               ← save the map by hand
├── .vscode/                      ← tasks (build, test, launch), settings
└── robot_ws/
    └── src/
        ├── amr_description/      ← the robot and its world
        │   ├── urdf/amr.urdf.xacro           (chassis, wheels, LiDAR, IMU, Gazebo plugins)
        │   ├── worlds/cluttered_warehouse.sdf
        │   ├── config/gz_bridge_exploration.yaml
        │   └── launch/sim.launch.py          (Gazebo + spawn + robot_state_publisher + bridge)
        └── amr_exploration/      ← the autonomy
            ├── config/nav2_params.yaml
            ├── config/slam_toolbox.yaml
            ├── config/explore.yaml
            ├── launch/exploration.launch.py  (everything, in the right order)
            ├── amr_exploration/frontier_utils.py       (frontier detection, ROS-free)
            ├── amr_exploration/exploration_monitor.py  (decides "done", saves the map)
            ├── rviz/exploration.rviz
            └── test/test_frontier_utils.py   (12 tests)
```

## What did you actually do at the workstation?

The real workflow builds the system up one layer at a time. You check each layer before adding the next.

**1. Build the workspace**
```bash
cd 01_frontier_exploration_amr && bash scripts/install_deps.sh   # first time only
cd robot_ws && colcon build --symlink-install && source install/setup.bash
```
*You should see:* `Summary: 3 packages finished`. `--symlink-install` means Python and YAML edits apply without rebuilding.

**2. Bring up the robot alone and check the LiDAR publishes `/scan`**
```bash
ros2 launch amr_description sim.launch.py
ros2 topic list                 # /scan /odom /tf /clock /joint_states /imu/data /cmd_vel
ros2 topic hz /scan             # ~10 Hz
ros2 topic echo /scan --once    # ranges[] array of 360 values, frame_id: lidar_link
```
*If `/scan` is missing:* the bridge YAML is wrong or Gazebo is paused. Check `ros2 topic info /scan -v`.

**3. Visualize in RViz2 and check the TF tree**
```bash
rviz2 -d src/amr_exploration/rviz/exploration.rviz
ros2 run tf2_tools view_frames  # writes frames_*.pdf: odom -> base_footprint -> base_link -> lidar_link
```
Set Fixed Frame to `odom` for now; `map` doesn't exist until SLAM runs. The scan should line up with the walls.

**4. Start SLAM and drive by hand to build a first map**
```bash
ros2 launch slam_toolbox online_async_launch.py \
    slam_params_file:=src/amr_exploration/config/slam_toolbox.yaml use_sim_time:=true
ros2 run teleop_twist_keyboard teleop_twist_keyboard     # drive around with i / j / l / ,
```
*You should see:* in RViz (Fixed Frame `map`), the map grow as you drive. `map → odom` now appears in TF.

**5. Add Nav2 and send a goal by hand**
```bash
ros2 launch amr_exploration exploration.launch.py explore:=false    # SLAM + Nav2, no explorer
```
Click **2D Goal Pose** in RViz and drag the arrow.
*You should see:* a blue path appear and the robot follow it, slowing down in narrow aisles.

**6. Test obstacle avoidance.** In Gazebo, drop a box in the robot's path (Insert → Box). The local costmap marks it, and the
controller slows and steers around it (or the behaviour tree triggers a recovery: spin, back up).

**7. Add frontier exploration: the full autonomous run**
```bash
ros2 launch amr_exploration exploration.launch.py          # or: bash scripts/start_workstation.sh
ros2 topic echo /exploration/status --field data           # known area, frontier count, done flag
bash scripts/check_system.sh                               # topics, nodes, TF chain, Nav2 lifecycle
```
*You should see:* green frontier markers. The robot visits them on its own, the map fills in, and then the monitor logs
`Exploration complete` and saves the map.

**8. Save and inspect the generated map**
```bash
ls ~/maps/                       # warehouse.pgm  warehouse.yaml  warehouse.posegraph  warehouse.data
eog ~/maps/warehouse.pgm         # look at it: straight walls? doorways open? no double walls?
```
Compare it with the true layout in [`docs/world_layout.png`](docs/world_layout.png). A doubled or bent wall means a bad loop closure.

## Commands you should recognize

```bash
# Build and environment
colcon build --symlink-install            # build every package in src/
source install/setup.bash                 # make this workspace's packages visible
rosdep install --from-paths src -y --ignore-src   # install missing dependencies

# Inspect the running system
ros2 node list                            # what is running
ros2 topic list                           # what is being published
ros2 topic hz /scan                       # is it publishing, how fast
ros2 topic echo /scan --once              # one message
ros2 topic info /map -v                   # publishers, subscribers, QoS (reliable / transient-local)
ros2 param get /controller_server FollowPath.desired_linear_vel
ros2 lifecycle get /bt_navigator          # Nav2 servers are lifecycle nodes: should be "active"

# Coordinate frames
ros2 run tf2_tools view_frames            # PDF of the TF tree
ros2 run tf2_ros tf2_echo map base_footprint   # robot pose in the map

# Maps
ros2 service call /slam_toolbox/save_map slam_toolbox/srv/SaveMap "{name: {data: '/home/$USER/maps/test'}}"

# Tests
cd src/amr_exploration && python3 -m pytest -q test/
```

## Data pipeline

![Project 1 pipeline](docs/pipeline.png)

```
Gazebo LiDAR ──/scan──┐
Gazebo wheels ─/odom──┼──> slam_toolbox ──/map──> Nav2 global costmap ──> explore_lite ──goal──> Nav2
                      │         │                                                               │
                      │     map→odom TF                                         /cmd_vel <──────┘
                      └──> Nav2 local costmap (obstacles)              exploration_monitor ──> saved map
```
TF tree and who publishes each transform: [`docs/tf_tree.png`](docs/tf_tree.png).

## How you tested it

- **Unit tests** (no ROS): `python3 -m pytest -q test/` gives 12 tests on frontier detection and the "done" logic.
- **Layer by layer:** scan → TF → SLAM by hand → Nav2 single goal → full exploration (steps 2–7 above).
- **Health check:** `scripts/check_system.sh` confirms topics, nodes, the TF chain and that the Nav2 lifecycle is active.
- **Map quality:** compare the saved map against the true layout (wall straightness, room sizes, doorways).
- **Repeatability:** run it 3 times, record time to finish and mapped area in the table in `INTERVIEW_QA.md`.

## Problems you would have hit (good "tell me about a bug" answers)

| Symptom | Cause | Fix |
|---|---|---|
| Scan appears rotated or offset in RViz | URDF→SDF merges fixed links, so the scan is stamped with the wrong frame | `<gz_frame_id>lidar_link</gz_frame_id>` on the sensor |
| Exploration finishes instantly | Global costmap treats unknown space as free, so there are no frontiers | `track_unknown_space: true` |
| Most frontier goals rejected, robot stops after one room | Planner refuses to plan into unknown cells | `allow_unknown: true` in NavFn |
| Robot crawls or refuses 0.8 m aisles | Default inflation makes the whole aisle "expensive" | Inflation 0.35 m / k = 5; polygon footprint |
| Two shelf rows merged into one in the map | False loop closure on repeating geometry | Stricter loop-closure response and chain length |
| explore_lite's first goal is rejected | Nav2 not yet active when explore_lite starts | Start explore_lite 15 s later (better: wait for lifecycle `active`) |
| Exploration never "finishes" | A frontier behind a shelf is unreachable and blacklisted, but still in the map | Monitor also stops on "map stopped growing for 90 s" |

## Interview explanation

> "My development environment was an Ubuntu laptop with ROS 2. Gazebo simulated a differential-drive robot with a 2D LiDAR
> in a cluttered warehouse. RViz2 showed me the map, the scan, the costmaps and the planned path, and VS Code was where
> I worked on the launch files, the URDF and the YAML configs. I built it up in layers. First I checked the LiDAR was
> publishing and the TF tree was right. Then I mapped by hand with slam_toolbox, then sent single Nav2 goals, and finally
> added explore_lite so the robot chose unexplored areas by itself. A small monitor node I wrote decides when the map is
> complete and saves it. Most of the real work was tuning: inflation for narrow aisles, and stricter loop closure so
> similar shelf rows don't get merged."

**If they push deeper:** [`INTERVIEW_QA.md`](INTERVIEW_QA.md) has the 10 design decisions with numbers (inflation maths,
loop-closure thresholds, why `allow_unknown`, how "done" is decided) and the likely follow-up questions.
