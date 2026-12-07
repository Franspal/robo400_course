# Exercise 4 — Object Detection and 3D Tracking

This folder contains the files for Exercise 4 (`exercise4_perception`), including the main exercise notebook, the 3D moving-object tracking node, and the RViz launch configuration.

## Included Files

* `detection_tracking.ipynb` — Main exercise notebook containing the core perception/tracking workflow, experiments, and results.
* `moving_object_tracker_node.py` — ROS 2 node subscribing to RGB, aligned depth, and `CameraInfo` topics; publishes 2D overlay (`~/overlay_image`), scene and object point clouds (`~/scene_cloud`, `~/masked_cloud`), and 3D bounding box, center, and trajectory markers (`~/markers`). Includes a fallback depth estimate when depth values on target objects are missing/saturated (`65535`).
* `moving_object_tracking_rviz.launch.py` — Launch file starting a static TF transform (`map` -> `camera_color_optical_frame`), bag playback, `moving_object_tracker`, and RViz2.

## Placement in Workspace

Copy or link the ROS 2 package files into `exercise4_perception` in your workspace before building:

* `moving_object_tracker_node.py` -> `exercise4_perception/exercise4_perception/moving_object_tracker_node.py`
* `moving_object_tracking_rviz.launch.py` -> `exercise4_perception/launch/moving_object_tracking_rviz.launch.py`

## Build and Run

```bash
colcon build --symlink-install --packages-select exercise4_perception
source install/setup.bash

ros2 launch exercise4_perception moving_object_tracking_rviz.launch.py \
  bag_path:=/path/to/moving_object_bag

### Optional Launch Arguments

* `algorithm_module` (default: `workspace.scan_algorithms`)
* `rate` (default: `1.0`)
* `track_distance` (default: `0.25`)
* `min_area` (default: `300`)

### Notes

* The Jupyter notebook is included in the repository for review.
