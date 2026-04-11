# Autonomous Vacuum — TurtleBot3 ROS 2

A ROS 2 package that drives a simulated TurtleBot3 Waffle Pi through a house environment using Nav2. The robot can navigate to any named room or perform full boustrophedon (lawnmower) coverage cleaning of it. Cleaning performance is scored by the `evaluator_system` submodule, which measures area coverage (%) and time elapsed.

---

## Table of Contents

- [Prerequisites](#prerequisites)
- [Installation](#installation)
- [Running the Simulation](#running-the-simulation)
- [Commands](#commands)
  - [Clean a room](#clean-a-room)
  - [Go to a room](#go-to-a-room)
- [Available Rooms](#available-rooms)
- [Evaluator System](#evaluator-system)
- [Viewing Coverage in RViz](#viewing-coverage-in-rviz)
- [Mapping (Reference)](#mapping-reference)

---

## Prerequisites

- Ubuntu 22.04
- [ROS 2 Humble](https://docs.ros.org/en/humble/Installation.html)

---

## Installation

### 1. Install ROS 2 dependencies

```bash
sudo apt install ros-humble-desktop -y
sudo apt install ros-humble-navigation2 ros-humble-nav2-bringup -y
sudo apt install ros-humble-gazebo-ros-pkgs -y
sudo apt install ros-humble-turtlebot3 ros-humble-turtlebot3-msgs ros-humble-turtlebot3-simulations -y
```

### 2. Configure environment

Add the following to your `~/.bashrc`, then re-source it:

```bash
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
echo "export TURTLEBOT3_MODEL=waffle_pi" >> ~/.bashrc
echo "export GAZEBO_MODEL_PATH=/opt/ros/humble/share/turtlebot3_gazebo/models" >> ~/.bashrc
source ~/.bashrc
```

### 3. Clone this repository

```bash
git clone <repo-url> ~/mobile_robotics/tb3_ws
cd ~/mobile_robotics/tb3_ws
```

### 4. Initialise the evaluator submodule

```bash
git submodule update --init --recursive
```

### 5. Build the workspace

```bash
colcon build --symlink-install
source install/setup.bash
```

> Note: Re-run `source install/setup.bash` in every new terminal, or add it to your `~/.bashrc`.

---

## Running the Simulation

Launch Gazebo, Nav2, and the evaluator node together:

```bash
ros2 launch autonomous_vacuum nav2_launch.py
```

This single launch file starts:

- Gazebo with the TurtleBot3 house world
- Nav2 (localisation, planning, control)
- A keepout filter (obstacle mask)
- The evaluator node

Wait until the terminal shows Nav2 is active before running any commands below.

---

## Commands

### Clean a room

```bash
ros2 run autonomous_vacuum clean_room <room_name>
```

The robot navigates the room in a boustrophedon (lawnmower) pattern — parallel lanes, alternating direction each pass, automatically aligned to the longer room axis to minimise turns. Waypoints that overlap with obstacles are skipped; any missed waypoint is retried once before being abandoned.

The evaluator is notified automatically at the start and end of cleaning so coverage metrics are recorded.


Example:

```bash
ros2 run autonomous_vacuum clean_room kitchen
```

---

### Go to a room

```bash
ros2 run autonomous_vacuum goto_room <room_name>
```

Sends the robot to the predefined navigation goal for the named room and prints distance remaining until arrival. Useful for positioning the robot before a cleaning run, or as a standalone task.

Example:

```bash
ros2 run autonomous_vacuum goto_room bedroom
```

---

## Available Rooms

These room names are valid arguments for both commands:

- bedroom
- family_room
- kitchen
- hallway
- mini_room
- living_room
- office

Room boundaries and navigation goals are defined in [src/autonomous_vacuum/config/room_params.yaml](src/autonomous_vacuum/config/room_params.yaml).

An annotated map showing each room's boundary is at [src/autonomous_vacuum/maps/house_map_annotated.png](src/autonomous_vacuum/maps/house_map_annotated.png).

---

## Evaluator System

`src/evaluator_system` is a third-party submodule (not maintained in this repo). It provides a referee node that tracks:

- Area Coverage (%) — fraction of the room that the robot has passed over
- Simulation Time (s) — elapsed time from start to finish

The evaluator node is launched automatically by `nav2_launch.py`. When `clean_room` runs, it calls the `/start_eval` service (passing room boundary points) when the robot reaches its second waypoint, and `/stop_eval` when cleaning is complete.

The evaluator exposes the `/evaluator/cleaned_map` topic so coverage can be visualised live in RViz (see below).

---

## Viewing Coverage in RViz

To see the cleaning trail overlaid on the map while `clean_room` is running:

1. Click Add → By Topic.
2. Select `/evaluator/cleaned_map` (Map display).
3. Set Color Scheme to `costmap` or `rainbow` to see the green cleaning trail.

---

## Mapping

The map used by Nav2 (`src/autonomous_vacuum/maps/map.yaml`) was pre-generated with SLAM Toolbox. You only need to redo this if the environment changes.

Step 1 — Start the simulation:

```bash
ros2 launch turtlebot3_gazebo turtlebot3_house.launch.py
```

Step 2 — Start SLAM:

```bash
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=True
```

Step 3 — Open RViz and add visualisations:

```bash
ros2 run rviz2 rviz2 --ros-args -p use_sim_time:=True
```

Add: Robot Model (`/robot_description`), TF, and Map (`/map`).

Step 4 — Drive the robot:

PS5 controller:

```bash
ros2 run joy joy_node
ros2 run teleop_twist_joy teleop_node --ros-args --params-file src/autonomous_vacuum/config/ps5.yaml
```

Keyboard:

```bash
ros2 run turtlebot3_teleop teleop_keyboard
```

Drive through every room until the map is complete, then save it using the SlamToolboxPlugin in RViz.

---

## References

- Used for tuning parameters as well as undertsanding Nav2 API (general guide): https://docs.nav2.org/

  Some topics explored, non-exhaustive:
  - NavigateToPose: https://docs.nav2.org/behavior_trees/trees/nav_to_pose_recovery.html and https://docs.nav2.org/configuration/packages/bt-plugins/actions/NavigateToPose.html
  - NavigateThroughPoses: https://docs.nav2.org/behavior_trees/trees/nav_through_poses_recovery.html and https://docs.nav2.org/configuration/packages/bt-plugins/actions/NavigateThroughPoses.html
  - InitialPoseRecieved: https://docs.nav2.org/configuration/packages/bt-plugins/conditions/InitialPoseReceived.html
  - Waypoint Follower: https://docs.nav2.org/configuration/packages/configuring-waypoint-follower.html
  - Input at waypoint: https://docs.nav2.org/configuration/packages/nav2_waypoint_follower-plugins/input_at_waypoint.html
  - Velocity smoother: https://docs.nav2.org/configuration/packages/configuring-velocity-smoother.html

- Used for keepout filter setup: https://docs.nav2.org/tutorials/docs/navigation2_with_keepout_filter.html

- Used for tuning nav2 params:
  - https://automaticaddison.com/ros-2-navigation-tuning-guide-nav2/

  - https://arxiv.org/abs/1706.09068

- Used to setup footprint: https://docs.nav2.org/setup_guides/footprint/setup_footprint.html

- Gazebo and SLAM guides:
  - https://docs.nav2.org/tutorials/docs/navigation2_on_real_turtlebot3.html
  - https://docs.nav2.org/tutorials/docs/navigation2_with_slam.html

---
