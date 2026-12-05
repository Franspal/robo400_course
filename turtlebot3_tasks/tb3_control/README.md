# ROBO.400 Exercise 3 – TurtleBot3 (`tb3_control`)

ROS 2 Humble motion control package for TurtleBot3 Waffle Pi (`/odom` feedback and `/cmd_vel` control).

## 1. Overview & Results

This package implements motion control nodes for TurtleBot3 Waffle Pi in ROS 2 Humble:
* **Go-to-goal control (`goto_goal`)**: Drives the robot to `[x, y]` coordinates and optionally aligns to a target yaw `[x, y, theta]`, supporting online goal updates via terminal input during execution.
* **Waypoint following (`follow_waypoints`)**: Tracks a predefined sequence of waypoints using two selectable control loops (`control_loop_1` and `control_loop_2`) for performance comparison.
* **Baseline motion (`ros2_goforward`)**: Simple forward motion script from Task 2.1.

Error plots captured from `rqt_plot` during waypoint tracking are stored under `docs/`:

* `docs/control_1_error.png` – Control error evolution with `control_loop_1`
* `docs/control_2_error.png` – Control error evolution with `control_loop_2`

## 2. Installation

Place `tb3_control` into your ROS 2 workspace `src/` folder (e.g., `~/turtlebot3_ws/src/`):

```bash
cd ~/turtlebot3_ws/src
git clone https://github.com/Franspal/robo400_course.git
cd ~/turtlebot3_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select tb3_control --symlink-install
source install/setup.bash
```

* **Dependencies:** `rclpy`, `geometry_msgs`, `nav_msgs`, and TurtleBot3 simulation packages (`turtlebot3_gazebo`).
* **Repository hygiene:** Keep `build/`, `install/`, `log/`, and `rosbag2` recording directories excluded via `.gitignore`.

## 3. Running the Simulation

Export `TURTLEBOT3_MODEL` and source the workspace in each terminal before running nodes:

```bash
source /opt/ros/humble/setup.bash
cd ~/turtlebot3_ws
export TURTLEBOT3_MODEL=waffle_pi
source install/setup.bash

ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
```

## 4. Running the Control Nodes

### Go-to-Goal (`goto_goal`)
```bash
source /opt/ros/humble/setup.bash
cd ~/turtlebot3_ws
source install/setup.bash
ros2 run tb3_control goto_goal -1.0 -0.5 # optional theta (rad) as a third argument
```

While the node is running, enter a new goal in the same terminal (`<x> <y>` or `<x> <y> <theta>`) and press `Enter` to update the goal online without restarting the node.

### Follow Waypoints (`follow_waypoints`)
```bash
source /opt/ros/humble/setup.bash
cd ~/turtlebot3_ws
source install/setup.bash
ros2 run tb3_control follow_waypoints
```

* **Starting pose:** Default spawn position in `turtlebot3_world` is `(-2.0, -0.5)`. Waypoints in `follow_waypoints.py` are defined near that pose.
* **Switching control methods:** In `follow_waypoints.py`, select between `control_loop_1` and `control_loop_2` by commenting/uncommenting the active `self.create_timer(0.1, ...)` line and rebuilding if needed.

## 5. Monitoring Logs, Recording Rosbags, and Plotting Errors (Task 3)

### Optional: Monitor logs with `rqt_console`
```bash
source /opt/ros/humble/setup.bash
ros2 run rqt_console rqt_console
```

### Record topics with `ros2 bag`
Run recording in a dedicated terminal (do not mix with `stdin` goal input for `goto_goal`):

```bash
source /opt/ros/humble/setup.bash
cd ~/turtlebot3_ws
source install/setup.bash

mkdir -p path_recordings
cd path_recordings

ros2 bag record -o waypoints_run /control_error /odom /cmd_vel /rosout
```

Start Gazebo and the control node in separate terminals, let the run finish, and stop recording with `Ctrl+C`.

### Plot control errors with `rqt_plot`
`/control_error` (`geometry_msgs/msg/Point`) publishes:

* `/control_error/x`: Euclidean distance error to the active target or waypoint (`m`)
* `/control_error/y`: Heading angle error to the target or waypoint (`rad`)
* `/control_error/z`: Final orientation error (`theta_error` in `goto_goal` when `theta` is given, otherwise `0.0`)

Playback a bag and inspect the plots:

```bash
# Terminal 1: Play back recorded bag
source /opt/ros/humble/setup.bash
cd ~/turtlebot3_ws/path_recordings
ros2 bag play waypoints_run
```

```bash
# Terminal 2: Launch rqt_plot
source /opt/ros/humble/setup.bash
ros2 run rqt_plot rqt_plot
```

Enter `/control_error/x`, `/control_error/y` (and `/control_error/z` when applicable) into the topic box in `rqt_plot` and press `Enter`.

## 6. Implemented Features

* **`gotogoal.py`**:
  * Subscribes to `/odom` and publishes `geometry_msgs/msg/Twist` to `/cmd_vel` and `geometry_msgs/msg/Point` to `/control_error`.
  * Converts quaternion orientation to yaw (`euler_from_quaternion`) and normalizes angles to `[-pi, pi]`.
  * Supports `[x, y]` point goals (`state = 0`, tolerance `0.15 m`) and optional `[x, y, theta]` pose goals (`state = 1`, tolerance `0.05 rad`), plus online updates via `stdin`.
  * Logs state transitions and goal updates via `rclpy` logger (`get_logger().info(...)`).
* **`follow_waypoints.py`**:
  * Iterates through `self.waypoints` (`[x, y]`) and advances `current_wp_index` within `0.15 m` tolerance.
  * Offers two control loops (`control_loop_1` and `control_loop_2`) for comparison and publishes error metrics to `/control_error`.
* **`ros2_goforward.py`**:
  * Baseline forward motion script from Task 2.1.
