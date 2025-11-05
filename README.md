# ScanNet `.sens` to ROS bag converter

This package wraps the ScanNet SensReader C++ utilities to export RGB frames,
poses, and IMU samples from `.sens` recordings into a ROS bag that can be played
back by the existing mono-hydra pipelines.

## Build

```bash
catkin build scannet_sens_rosbag
source devel/setup.bash
```

> **Note:** If `catkin build` fails with a `pty` allocation error in this
> environment, configure and build just this package manually:
> ```bash
> cmake -S src/scannet_sens_rosbag -B build/scannet_sens_rosbag_manual -DCMAKE_PREFIX_PATH=/opt/ros/noetic
> cmake --build build/scannet_sens_rosbag_manual
> ```
> The manual build still produces the `scannet_sens_to_rosbag` executable in
> `build/scannet_sens_rosbag_manual`.

## Usage

```bash
rosrun scannet_sens_rosbag scannet_sens_to_rosbag \
    /home/bavantha/hydra2_ws/data/SCANNET/scans/scene0000_00/scene0000_00.sens \
    /home/bavantha/hydra2_ws/data/SCANNET/scene0000_00.bag
```

Optional arguments:

- `--color_topic` (default `/camera/color/image_raw`)
- `--camera_info_topic` (default `/camera/color/camera_info`)
- `--imu_topic` (default `/imu/data`)
- `--pose_topic` (default `/camera/pose`)
- `--camera_frame` (default `scannet_camera`)
- `--world_frame` (default `scannet_world`)
- `--skip_pose` to omit the pose stream
- `--dump_dir` to additionally dump `color_XXXX.jpg`, `depth_XXXX.pgm`, and pose
  text files using the original SensReader helper

The exporter normalizes timestamps while preserving frame cadence even for
frames whose original color stamps were zero (common on ScanNet). It publishes
CameraInfo messages derived from the ScanNet intrinsics, writes both pose and
`/tf` transforms (world → camera) when the trajectory is finite, and includes an
optional pose link to any Visualization/TF tree consumers. IMU messages include
angular velocity, linear acceleration, and an orientation quaternion constructed
from the supplied roll/pitch/yaw estimates when they are finite.
