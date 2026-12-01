# dmp_haptic_guidance

A ROS (catkin) package for **Learning from Demonstration (LfD)** and **haptic virtual-fixture guidance** using Dynamic Movement Primitives (DMPs) and a Sensable PHANToM Omni haptic device.

A project exploring trajectory learning and haptic-guided execution in ROS (focused on a simulated 4-segment suturing task, along with basic geometric shape benchmarks).

## Built On (Upstream Dependencies)

This repository contains **only my own ROS nodes, libraries, launch files, and RViz configuration**. It depends on the following two upstream ROS packages, which should be cloned alongside this package in your `catkin_ws/src/`:

1. **[`dmp`](https://github.com/sniekum/dmp)** (Scott Niekum) — provides the `dmp_server` node and `dmp` message/service definitions (`DMPTraj`, `DMPData`, `LearnDMPFromDemo`, `SetActiveDMP`, `GetDMPPlan`).
2. **[`phantom_omni`](https://github.com/fsuarez6/phantom_omni/tree/hydro-devel)** (`hydro-devel` branch, Francisco Suárez Ruiz / CAR UPM-CSIC) — provides `omni_msgs` and `omni_description` (URDF & meshes).

## Architecture Overview

1. **Demonstration Recording & Task Guides:** RViz marker nodes (`suturing_task`, `square`, `circle`, `line_straight`) display target task geometry while `omni_test` publishes the stylus pose on `/phantom/pose` (transformed from `tip` to `base` via TF) for recording to a `.bag` file.
2. **Segmentation & DMP Learning (`gbd`, `dmp_client`, `dmp_run`):**
   - `gbd::demoSegmentation` finds the timestamps where the recorded `/phantom/pose` trajectory passes closest to predefined 3D segmentation waypoints.
   - `gbd::getBagfileData` splits the recording into segmented `dmp/DMPTraj` trajectories.
   - `dmp_run` learns a DMP per segment via `learn_dmp_from_demo` and generates planned trajectories via `set_active_dmp` and `get_dmp_plan`.
3. **Trajectory Visualization (`vis_plan2`):** Subscribes to `/dmp/planned_traj` and publishes alternating green/blue `visualization_msgs/Marker` point clouds on `visualization_trajectory`.
4. **Haptic Guidance (`dmp_run` + `omni_test`):**
   - `dmp_run` monitors `/phantom/pose`, advances through DMP segments as each goal is reached, finds the closest point on the active planned trajectory (`/dmp/cart`), and publishes a proportional restoring wrench (`F = K * (p_closest - p_current)`) on `/dmp/wrench`.
   - `omni_test` subscribes to `/dmp/wrench` and applies the guidance force on the PHANToM Omni when force feedback is enabled via the grey stylus button.

## Package Contents

- `src/dmp_run.cpp` — Main orchestrator: demo segmentation, DMP learning/planning, closest-point tracking, and `/dmp/wrench` guidance publisher.
- `src/gbd.cpp`, `include/dmp_haptic_guidance/gbd.h` — Rosbag reader and waypoint-based trajectory segmentation library.
- `src/dmp_client.cpp`, `include/dmp_haptic_guidance/dmp_client.h` — ROS service client wrappers for `dmp_server`.
- `src/vis_plan.cpp`, `src/vis_plan2.cpp`, `include/dmp_haptic_guidance/vis_plan.h` — RViz planned trajectory marker publishers.
- `src/omni_test.cpp` — Modified PHANToM Omni driver (based on `phantom_omni/omni_common`) adding `/dmp/wrench` haptic feedback and `tip -> base` TF pose publishing.
- `src/line.cpp` (`suturing_task`), `src/line_straight.cpp`, `src/circle.cpp`, `src/square.cpp` — RViz task and shape guide marker nodes.
- `launch/omni_test.launch` & `rviz/omni.rviz` — Launch file and RViz configuration.

## Build & Run

Place this repository alongside `dmp` and `phantom_omni` in a ROS catkin workspace:

```bash
cd ~/catkin_ws/src
git clone https://github.com/sniekum/dmp.git
git clone -b hydro-devel https://github.com/fsuarez6/phantom_omni.git
# clone this repo into ~/catkin_ws/src/dmp_haptic_guidance

cd ~/catkin_ws
catkin_make
source devel/setup.bash
```

> **Note:** `omni_test` requires the OpenHaptics SDK (`HD`/`HDU`). If OpenHaptics is not installed, `CMakeLists.txt` automatically skips `omni_test` and still builds all DMP and visualization nodes.

### Running the Pipeline

```bash
# 1. Start the upstream DMP server
roslaunch dmp dmp.launch

# 2. Launch the PHANToM Omni driver + RViz
roslaunch dmp_haptic_guidance omni_test.launch

# 3. (Optional) Display the suturing task environment in RViz
rosrun dmp_haptic_guidance suturing_task

# 4. Start the planned trajectory visualizer
rosrun dmp_haptic_guidance vis_plan2

# 5. Run DMP learning, planning, and haptic guidance from a recorded demo bag
rosrun dmp_haptic_guidance dmp_run /path/to/demo.bag
```
