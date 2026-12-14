# tiago_pro_isaac

TIAGo Pro (PAL Robotics) with ROS 2 Jazzy, MoveIt 2 for the arms and Nav2 for the holonomic base, integrated with Isaac Sim 6.2.

PAL publishes the TIAGo Pro packages for Humble only. This package builds them from source under Jazzy and leaves them unchanged. Everything we added lives here:
- mock hardware for MoveIt
- `move_group` with Jazzy fixes
- Nav2 parameters
- a combined bringup
- URDF export for Isaac
- driver for the virtual base

**Status:**
- Locally (without Isaac), MoveIt with mock hardware and Nav2 with `nav2_loopback_sim` run together and are tested by script.
- Tested in Isaac Sim 6.2 (2026-12-11): arms with MoveIt, torso, head, head camera (RGB and depth), holonomic base, Nav2 with SLAM and lidar.
  Setup, reproduction steps, findings and open points: [docs/isaac_lab_2026-12-11.md](docs/isaac_lab_2026-12-11.md) (in German).
- Fixed on 2026-12-14: the gripper fingers now follow the controller (Isaac read the URDF mimic factors in degrees instead of radians), the lidar sees down to 0.1 m (default `nearRangeM` and `minDistBetweenEchosM` of the sensor model), and `scan_fov_filter.py` removes the robot's own body from the 360° scans. Like PAL's robot, it has two lidars (front right, rear left corner); `scan_merger.py` combines them into one 360° `/scan`.

## Prerequisites
- Ubuntu 24.04, [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)
- `python3-vcstool`, `python3-rosdep`, `python3-colcon-common-extensions`
- 11 GB of RAM is enough locally (with 2 build jobs).
- For the Isaac part: Isaac Sim 6.2 with an RTX GPU

## Installation
```bash
git clone https://github.com/Tunaccino/tiago_pro_isaac.git ~/tiago_pro_ws/src/tiago_pro_isaac
~/tiago_pro_ws/src/tiago_pro_isaac/scripts/setup_workspace.sh ~/tiago_pro_ws [--jobs N] [--no-build]
source ~/tiago_pro_ws/install/setup.bash
```
The script:
- checks for ROS 2 Jazzy and the tools
- fetches all repos from `tiago_pro_jazzy.repos` (PAL repos pinned to fixed commits)
- sets `COLCON_IGNORE` for the Gazebo and MuJoCo parts
- checks dependencies with `rosdep` and builds with `--symlink-install`

Commands that need sudo (`rosdep init`, `rosdep install`) are only printed. Run them, then start the script again.

## Running
```bash
ros2 launch tiago_pro_isaac bringup.launch.py                       # arms + base, mock + loopback simulator
ros2 launch tiago_pro_isaac moveit.launch.py                        # arms only
ros2 launch tiago_pro_isaac nav2_loopback.launch.py                 # base only
ros2 launch tiago_pro_isaac bringup.launch.py hardware:=isaac virtual_base:=true slam:=true   # with Isaac Sim
```
Arguments of `bringup.launch.py`:

| Argument | Values | Meaning |
|---|---|---|
| `hardware` | `mock` (default), `isaac` | `mock`: mock hardware and loopback simulator on system time. `isaac`: Isaac provides `/clock`, joint states, camera and scan. ros2_control then runs `JointStateTopicSystem` over `/isaac_joint_states` and `/isaac_joint_commands`. All nodes use `use_sim_time:=true`. |
| `moveit` | `true`, `false` | start `move_group` |
| `navigation` | `true`, `false` | start Nav2 |
| `map` | path | map YAML, default `pal_maps/maps/pal_office/map.yaml` |
| `slam` | `false`, `true` | `isaac` only: `slam_toolbox` instead of AMCL |
| `rviz` | `true`, `false` | one RViz with `config/tiago_pro.rviz` |
| `virtual_base` | `false`, `true` | `isaac` only: base driven through virtual joints (`docs/base_strategy.md`) |

Nav2 needs the initial pose within about 60 s after startup (RViz "2D Pose Estimate"). Without `map→odom`, the global costmap aborts its activation.

**Before driving:** Nav2 only knows the footprint of the base, so stretched-out arms hit obstacles. Bring the robot into PAL's home pose first (torso to 0.15 m, then both arms via MoveIt):
```bash
ros2 run tiago_pro_isaac home_pose.py
```

Tests (the launch must be running; with Isaac, append `--ros-args -p use_sim_time:=true`):
```bash
ros2 run tiago_pro_isaac nav2_goal_test.py     # sets the initial pose, drives to two goals in pal_office (one sideways)
ros2 run tiago_pro_isaac moveit_goal_test.py   # plans and executes both arms
```
Checks for Isaac (run with `python3`, no build needed):
```bash
python3 scripts/checks/gripper_check.py left   # opens/closes the gripper, compares every mimic joint with the URDF
python3 scripts/checks/scan_check.py /scan     # beams, hits, nearest obstacles, hits below 1 m by direction
```

## Isaac Sim
```bash
cd ~/tiago_pro_ws/src/tiago_pro_isaac
ros2 run tiago_pro_isaac export_urdf.py --virtual-base   # isaac_export/tiago_pro_virtual_base.urdf
ros2 run tiago_pro_isaac export_urdf.py                  # isaac_export/tiago_pro.urdf (base on wheels)
```
The following documents are in German:
- [docs/isaac_lab_2026-12-11.md](docs/isaac_lab_2026-12-11.md): **current status**, Docker containers, reproduction with `scripts/isaac/setup_scene.py`, findings
- [docs/isaac_import_checklist.md](docs/isaac_import_checklist.md): preparation before the first lab day (partly outdated, see the report)
- [docs/base_strategy.md](docs/base_strategy.md): why the base is driven through virtual joints, fallback via the Action Graph
- [docs/lab_runbook.md](docs/lab_runbook.md): schedule for a lab day with time slots and fallback plans

## Layout
| File | Contents |
|---|---|
| `launch/bringup.launch.py` | All the logic: exactly one `robot_state_publisher`, controllers, MoveIt, Nav2, RViz |
| `launch/moveit.launch.py`, `launch/nav2_loopback.launch.py` | Wrappers around `bringup.launch.py` with fixed switches |
| `urdf/tiago_pro_mock.ros2_control.xacro` | Mock hardware (`mock_components/GenericSystem`), initial pose = PAL's `home` |
| `config/controllers.yaml` | `joint_state_broadcaster`, 6 `JointTrajectoryController`s with the names from `tiago_pro_moveit_config` |
| `scripts/isaac/` | Isaac Script Editor: `setup_scene.py` (sets up the scene), `attach_scan_writer.py` (`/scan_raw`, `/scan_rear_raw`, once per session after Play) |
| `docker/` | ROS image, Fast DDS profile (UDP between containers), `ros_env.sh` |
| `config/nav2_params.yaml` | Jazzy's Nav2 reference with PAL's values (footprint, limits), MPPI with `Omni`, loopback simulator |
| `config/tiago_pro.rviz` | Map, costmaps, path, scan, robot, MotionPlanning, camera image (off) |
| `scripts/export_urdf.py` | Standalone URDF with meshes for Isaac's URDF importer |
| `scripts/home_pose.py` | Torso to 0.15 m and both arms to PAL's home pose (before driving) |
| `scripts/scan_fov_filter.py` | Raw scan from Isaac (360°) → scan without the robot's own body (±115°), one per lidar |
| `scripts/scan_merger.py` | `/scan_front` + `/scan_rear` → one 360° `/scan` in `virtual_base_laser_link` |
| `scripts/checks/` | Gripper and scan checks for Isaac |
| `scripts/virtual_base_driver.py` | `/cmd_vel` → joint velocities in the world frame, `/joint_states` → `/odom` and TF |
| `scripts/setup_workspace.sh` | Sets up the workspace |
| `tiago_pro_jazzy.repos` | All repos with their versions |

## Jazzy fixes compared to PAL's Humble packages
1. PAL repos that `rosdep` reports as missing are listed in `tiago_pro_jazzy.repos` and built from source.
2. The Gazebo and MuJoCo packages are excluded via `COLCON_IGNORE`.
3. `launch_pal` from apt is too old (`CommonArgs` without `mj_initial_pose`). Its `master` branch in the workspace overlays it.
4. PAL's `ompl_planning.yaml` is in Humble format. `move_group` is therefore started in `bringup.launch.py` with Jazzy's planning adapters.
5. PAL's `chomp_planning.yaml` has no `planning_plugins`, so only OMPL is loaded.
6. PAL's `joint_limits.yaml` has no acceleration limits, which makes Jazzy's time parameterization (TOTG) fail. We set 1.0 as a placeholder.

PAL's Nav2 configuration is in Humble format and not set up for holonomic driving (DWB, `max_vel_y: 0`). Only its values were adopted.

## Known quirks
- **RViz in the VS Code terminal (Snap):** crashes with `libpthread`. Run `unset GTK_PATH` first or use a regular terminal.
- **`move_group` on shutdown:** segfault (exit code -11) only while shutting down, harmless.
- **Loopback simulator:** it is a single Python node, so its scan is kept coarse (5 m, 3°, 5 Hz); otherwise the robot drives slower than commanded.

## License
Apache-2.0 (see `package.xml`). The PAL packages have their own licenses.
