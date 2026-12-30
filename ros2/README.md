# ROS 2

ROS 2 Humble, running on the Jetson.

## kiesel_description

The robot model (`urdf/kiesel.urdf.xacro`) with the dimensions from the CAD. Wheel separation, wheel radius, lidar height and rotation (`laser_z`, `laser_yaw`), the camera (`camera:=mipi` or `zed2i`) and the mounting of the IMU (`imu_roll`) are launch arguments, so a robot built differently needs no code change.

## kiesel_base

- `base_node` turns drive commands into motor commands for the Pico (UART, see `firmware/`). It takes them on `/cmd_vel_checked`: every command carries the robot's newest `/base/beat` back, so the robot knows its age and brakes when it is older than 0.3 s, e.g. held up on Wi-Fi. Plain `/cmd_vel` is ignored unless `accept_cmd_vel` is set in `config/base.yaml`; use that only for programs on the robot itself, e.g. Nav2. It publishes the odometry on `/odom` (with the TF `odom` → `base_footprint`; distance from the wheels, heading from the IMU), the odometry from the wheels alone on `/odom/wheel` and the IMU on `/imu/data`. Speed limits, the anti-wheelie ramp and the encoder counts per wheel turn are in `config/base.yaml`.
- `scan_node` prepares the lidar for SLAM: `/scan` → `/scan_deskewed`. It removes the distortion from the robot's motion during one turn of the lidar and gives every scan the same number of points.
- `bringup.launch.py` starts everything on the robot: robot model, `base_node`, the controller (`teleop:=false` to skip), the lidar (`lidar:=false`) and with `camera:=zed2i` the ZED 2i.
- `teleop.launch.py` is the Xbox controller alone: hold LB and steer with the left stick, RB for full speed. It also works on a PC in the same network. Only one computer drives at a time: another one can take over after 1 s of silence.
- `slam.launch.py` builds a map with slam_toolbox while driving. Bringup starts it too with `slam:=true`.
- `view.launch.py` opens RViz with the lidar scan and the map (`rviz/kiesel.rviz`), also from a PC. With `frame:=map` the map stands still and the robot moves.

```
mkdir -p ~/kiesel_ws/src && cp -r ros2/kiesel_base ros2/kiesel_description ~/kiesel_ws/src/
vcs import ~/kiesel_ws/src < ros2/kiesel.repos
git -C ~/kiesel_ws/src/ldlidar_stl_ros2 apply "$PWD/ros2/patches/ldlidar_stl_ros2.patch"   # accurate scan time stamps, needed for scan_node
rosdep install --from-paths ~/kiesel_ws/src --ignore-src -y
cd ~/kiesel_ws && colcon build && source install/setup.bash
ros2 launch kiesel_base bringup.launch.py
```

To start it at boot, install `systemd/kiesel.service` (instructions inside). Launch arguments for your robot go into `~/kiesel.env`, e.g. `KIESEL_LAUNCH_ARGS="wheel_separation:=0.172 camera:=zed2i"`. `journalctl -u kiesel -f` shows the log.

ZED 2i (Jetson only): install the [ZED SDK 5.2](https://www.stereolabs.com/developers/release) for your JetPack, then `vcs import ~/kiesel_ws/src < ros2/zed.repos` before `rosdep install`. The first start downloads the camera calibration and optimizes the depth model (about 6 min).

Your user needs to be in the `dialout` and `input` groups. JetPack ships without the `xpad` driver, and its `cp210x` (lidar USB adapter) does not load, so on the Jetson both modules have to be built yourself.
