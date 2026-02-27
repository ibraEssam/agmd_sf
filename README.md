# agmd_sf Sensor fusion package

This package currently only support IMU-GPS fusion using factor graph backend.

## Build

### Import and install dependencies packages

`cd src && vcs import . < thirdparty.repos && cd ..`

`rosdep install --from-paths src --ignore-src -r -y`

### Install evo-ape tool

`python3 -m venv .venv && source .venv/bin/activate && pip install evo`

### Build the workspace

`colcon build`

## How to run

### Simulation:

`ros2 launch summit_simulator robot_gazebo.launch.py`

### Localization

`ros2 launch agmd_sf localization.launch.py map_frame:=odom_gt`

### Collect Pose/GT

`ros2 bag record --topics /ground_truth /pose`

### Evaluate error

`evo_ape bag2 rosbag2_2026_02_27-14_54_51/ /ground_truth /pose -p`
