# Project 1: Autonomous Frontier-Exploration & Mapping AMR

> **Deeper interview Q&A.** The workstation walkthrough (setup, screen, step-by-step workflow, commands) is in [README.md](README.md). Paths in the tables below are relative to the workspace `src/` folder.


**Stack:** ROS 2 Jazzy · Nav2 · slam_toolbox · explore_lite (m-explore-ros2) · Gazebo Harmonic · RViz2

## 30-second pitch

> "I built a differential-drive robot in Gazebo that maps an unknown, cluttered warehouse with no human input.
> slam_toolbox builds the occupancy grid from a 2D LiDAR. explore_lite finds the frontiers, meaning the edges
> between known free space and unknown space, and sends them to Nav2 as goals. Nav2 plans the path and avoids
> obstacles. I wrote a monitor node that decides when exploration is really finished, stops the explorer and
> saves the map. Most of the work was tuning. I tightened inflation so the robot uses 0.8 m aisles, and
> I made loop closure stricter so similar-looking shelf rows don't get merged."

## Architecture

```mermaid
flowchart LR
  subgraph Gazebo Harmonic
    LIDAR[gpu_lidar 360 deg, 10 Hz] --> B
    DD[DiffDrive plugin] --> B
    B[ros_gz_bridge]
  end
  B -- /scan --> SLAM[slam_toolbox<br/>async mapping]
  B -- /odom + TF odom→base_footprint --> SLAM
  SLAM -- /map + TF map→odom --> GC[Nav2 global costmap]
  B -- /scan --> LC[Nav2 local costmap]
  GC -- /global_costmap/costmap --> EX[explore_lite]
  EX -- NavigateToPose goal --> BT[bt_navigator]
  BT --> PL[planner_server NavFn<br/>allow_unknown]
  BT --> CT[controller_server RPP]
  CT -- /cmd_vel_nav --> VS[velocity_smoother] -- /cmd_vel --> B
  SLAM -- /map --> MON[exploration_monitor]
  MON -- /explore/resume=false --> EX
  MON -- save_map / serialize_map --> SLAM
```

**TF tree:** `map → odom → base_footprint → base_link → {lidar_link, imu_link, wheels}`
- `map → odom`: slam_toolbox (corrects drift)
- `odom → base_footprint`: Gazebo DiffDrive (smooth but drifts)
- everything below: robot_state_publisher from the URDF

## Files and what to say about each

| File | What it does | Talking point |
|---|---|---|
| `amr_description/urdf/amr.urdf.xacro` | Robot model, LiDAR, IMU, Gazebo plugins | `<gz_frame_id>` is needed because URDF→SDF merges fixed-joint links. Without it the scan is stamped with the wrong frame. |
| `amr_description/worlds/cluttered_warehouse.sdf` | 12×10 m, 3 rooms, 0.8 m aisles, 25 obstacles | Every obstacle is taller than the 0.12 m scan plane. A 2D LiDAR cannot see anything lower. |
| `amr_description/config/gz_bridge_exploration.yaml` | Gazebo↔ROS topics | DiffDrive owns `odom→base_footprint` in this project, so its TF is bridged. |
| `config/slam_toolbox.yaml` | SLAM tuning | Stricter loop closure (`minimum_response_fine 0.45→0.50`, `chain_size 10→12`) because a false closure bends the whole map. |
| `config/nav2_params.yaml` | Nav2 servers | Polygon footprint, inflation `0.35 m / k=5`, `allow_unknown: true`, `track_unknown_space: true`. |
| `config/explore.yaml` | Frontier selection | Reads the **global costmap**, not `/map`, so goals are not placed against walls. |
| `launch/exploration.launch.py` | Brings it all up | Launches only the Nav2 servers needed. explore_lite starts 15 s late so Nav2 is active. |
| `amr_exploration/frontier_utils.py` | Frontier detection + "done" logic | Vectorised numpy and scipy `ndimage.label`, with no ROS imports so it can be unit-tested. |
| `amr_exploration/exploration_monitor.py` | Stops exploration, saves map | Saves both `.pgm/.yaml` (Nav2) and `.posegraph` (slam_toolbox, to resume or localize later). |
| `test/test_frontier_utils.py` | 12 pytest cases | Run with `python3 -m pytest -q test/` |

## How to run

The quickest path is `bash scripts/install_deps.sh` followed by `bash scripts/start_workstation.sh`. The manual steps are:

```bash
# deps (Jazzy)
sudo apt install ros-jazzy-navigation2 ros-jazzy-slam-toolbox ros-jazzy-ros-gz \
                 ros-jazzy-xacro python3-scipy
# explore_lite has no binary release: build from source
cd ~/ros2_ws/src && git clone https://github.com/robo-friends/m-explore-ros2.git
cd ~/ros2_ws && colcon build --symlink-install && source install/setup.bash

ros2 launch amr_exploration exploration.launch.py
# watch progress
ros2 topic echo /exploration/status
# maps land in ~/maps/warehouse.{pgm,yaml,posegraph,data}
```

## Design decisions (the "why" questions)

**1. Why frontier exploration and not a lawnmower or random walk?**
A frontier is where new information is. A greedy nearest-big-frontier policy covers a room in roughly linear time
and needs no prior map. The cost is that it's myopic, so it sometimes backtracks.

**2. How does explore_lite choose a frontier?**
`cost = potential_scale·distance − gain_scale·frontier_size (+ orientation term)`. It picks the lowest cost.
I set `orientation_scale: 0` because a diff-drive robot turns in place, so heading change is cheap.

**3. Why `allow_unknown: true` in the planner?**
A frontier goal sits next to unknown space by definition. With `allow_unknown: false`, NavFn rejects most goals
and exploration stalls after the first room.

**4. Why `track_unknown_space: true` in the global costmap?**
Otherwise unknown cells are stored as free, there are no frontiers in the costmap, and explore_lite finishes immediately.

**5. Inflation tuning: what did you change and why?**
Inflated cost is `252·exp(−k·(d − r_inscribed))`, with `r_inscribed = 0.15 m` here. The centre of a 0.8 m aisle is 0.40 m from each shelf.
- Default (`radius 0.55, k 3`): the centre line costs about 119, so the whole aisle is "expensive". RPP slows down and the planner prefers detours.
- Tuned (`radius 0.35, k 5`): the centre line costs 0, but cost still rises fast near shelves (about 119 at 0.30 m and about 196 at 0.20 m).
- The RPP `inflation_cost_scaling_factor` **must match** the costmap's `cost_scaling_factor`, or its speed regulation is computed against the wrong curve.

**6. Polygon footprint vs `robot_radius`?**
The box is 0.34 × 0.30 m. A circle large enough to contain it has a 0.21 m radius, but the real inscribed radius is 0.15 m.
Using the circle in 0.8 m aisles throws away about 12 cm of clearance.

**7. Loop-closure tuning?**
Repeated shelving produces similar scans. A false loop closure (matching aisle A to aisle B) warps the whole graph and
can't be undone online. A missed closure only leaves a little drift. So I raised the acceptance thresholds, required a longer
chain of agreeing scans, and kept the search radius local (3 m).
I also lowered `minimum_travel_distance/heading` to 0.2 so the graph gets more nodes in tight spaces.

**8. How do you know exploration is finished?**
explore_lite stops when nothing *reachable* is left, but blacklisted frontiers stay in the map. The monitor declares
"done" when either (a) no frontier above 0.5 m remains, or (b) the known area grows by less than 0.5 m² in 90 s.
In practice (b) fires because of the strip behind the shelf next to the east wall, which is too narrow to enter.

**9. Why save a `.posegraph` as well as the `.pgm`?**
The `.pgm/.yaml` is what Nav2's map_server/AMCL needs. The serialized pose graph lets slam_toolbox continue mapping
or run in localization mode later without re-mapping.

**10. Why is explore_lite delayed 15 s?**
Its first goal is rejected if the Nav2 action server is not active yet, or if there is no `/map`. A better fix is to
wait on the lifecycle manager's `is_active` service. The timer is the quick fix, and I would say so.

## Likely follow-up questions

- *What would break on a real robot?* Wheel slip skews `odom` (that's Project 2), glass and black surfaces drop LiDAR returns, and people moving create phantom frontiers.
- *Why RPP instead of DWB or MPPI?* RPP is simple to tune and slows down by itself near obstacles. MPPI handles dynamic obstacles better and is the next step.
- *Sync vs async slam_toolbox?* Async skips scans when it falls behind and stays real-time. Sync processes every scan and can lag on a weak CPU.
- *Multi-robot?* m-explore-ros2 includes `map_merge`. Each robot needs a namespace, and the merge works best with known initial poses.
- *How would you measure map quality?* Compare against the ground-truth layout. Wall straightness, room dimensions, and IoU against a rasterised world are all options.

## Your measured results (fill these in after you run it yourself)

| Metric | Value |
|---|---|
| Time to complete exploration (sim time) | ___ min |
| Mapped area at completion | ___ m² (world is ~120 m² minus obstacles) |
| Number of Nav2 goals sent / failed | ___ / ___ |
| Recovery behaviours triggered | ___ |
| Loop closures accepted | ___ |
