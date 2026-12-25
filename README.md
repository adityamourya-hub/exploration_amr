# exploration_amr

Autonomous mapping of an unknown indoor space with a simulated differential-drive robot. The repository integrates SLAM Toolbox, Nav2 and `explore_lite` on ROS 2 Jazzy and Gazebo Harmonic, and adds a monitor that decides when exploration has finished and saves the map.

Status: the frontier and completion logic is unit-tested and exercised by an offline simulation. No recorded Gazebo run or saved map is included, and the stack has not run on a physical robot.

![Pipeline](docs/pipeline.png)

## Components

| Function | Implementation | Origin |
|---|---|---|
| Robot model, world, sensor bridge | `robot_ws/src/amr_description` | This repository |
| SLAM | `slam_toolbox`, 5 cm grid, 8 m range | Upstream, configured here |
| Planning and control | Nav2, NavFn planner, Regulated Pure Pursuit | Upstream, configured here |
| Frontier goals | `explore_lite` from `m-explore-ros2` | Upstream, configured here |
| Completion and map saving | `robot_ws/src/amr_exploration/amr_exploration/exploration_monitor.py` | This repository |
| Frontier analysis | `robot_ws/src/amr_exploration/amr_exploration/frontier_utils.py` | This repository |

The project's own runtime code is the monitor and the analysis library. Goal selection in the ROS system is done by `explore_lite`, not by `frontier_utils`.

## Completion criterion

A frontier cell is a free cell with a 4-connected unknown neighbour. Cells are grouped into 8-connected clusters, and clusters shorter than 0.5 m are ignored.

`explore_lite` stops when it has no reachable frontier, but it blacklists goals it fails to reach, so a frontier behind an obstacle can remain in the map indefinitely. After a 30 s warm-up, the monitor therefore declares completion when either condition holds:

- no cluster above the minimum size remains, or
- the known area has not grown by 0.5 m^2 for 90 s.

It then stops exploration through `/explore/resume` and calls SLAM Toolbox to save the occupancy grid and the serialized pose graph. Progress is published on `/exploration/status` as JSON.

The second condition also ends a run in which the robot is stuck. The reported reason distinguishes the two cases, and an operator should read it before trusting the map.

## Tests and offline simulation

    pip install numpy scipy pytest opencv-python pillow matplotlib
    (cd robot_ws/src/amr_exploration && python3 -m pytest -q test)      # 12 tests
    python3 demo/explore_sim.py

The simulation reads the obstacle geometry from the Gazebo world file and drives `frontier_utils` and `CompletionTracker` with ideal localization and a 2D ray model. It covers the 110.4 m^2 of obstacle-free floor with 18 goals and 48.2 m of travel, and completes at 164 s of simulated time because no frontier remains.

![Offline exploration](docs/demo/exploration_final.png)

This checks the added logic. It does not exercise SLAM error, Nav2 recovery or `explore_lite`.

## Running in Gazebo

Requires Ubuntu 24.04 with ROS 2 Jazzy.

    bash scripts/install_deps.sh        # Nav2, SLAM Toolbox, m-explore-ros2 from source, workspace build
    bash scripts/check_system.sh
    source robot_ws/install/setup.bash
    ros2 launch amr_exploration exploration.launch.py

Maps are written to `~/maps` by default. Configuration values that differ from upstream defaults are marked `TUNED` in `config/`, with the reason.

## Limitations

- The world is static. Moving obstacles would be mapped or block the robot.
- Costmap inflation and loop-closure parameters are tuned for one 12 x 10 m warehouse with 0.8 m aisles.
- Repeated shelf geometry is the hard case for loop closure, and no quantitative map-quality metric is computed.
- `explore_lite` starts after a fixed delay rather than waiting for Nav2 to become active.

The ROS package manifests declare Apache-2.0. No license file is included. `m-explore-ros2`, Nav2 and SLAM Toolbox are installed separately under their own licenses.
