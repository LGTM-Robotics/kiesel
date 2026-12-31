# ROS 2

ROS 2 Humble, running on the Jetson.

How the nodes work together, and why: [docs/software.md](../docs/software.md).

## kiesel_description

The robot model (`urdf/kiesel.urdf.xacro`) with the dimensions from the CAD. Wheel separation, wheel radius, lidar height and rotation (`laser_z`, `laser_yaw`), the camera (`camera:=mipi` or `zed2i`) and the mounting of the IMU (`imu_roll`) are launch arguments, so a robot built differently needs no code change.

## kiesel_base

- `base_node` turns drive commands into motor commands for the Pico (UART, see `firmware/`). It takes them on `/cmd_vel_checked`: every command carries the robot's newest `/base/beat` back, so the robot knows its age and brakes when it is older than 0.3 s, e.g. held up on Wi-Fi. Plain commands without a beat are ignored, only with `nav:=true` it takes those of Nav2 on `/nav/cmd_vel`. It publishes the odometry on `/odom` (with the TF `odom` → `base_footprint`; distance from the wheels, heading from the IMU), the odometry from the wheels alone on `/odom/wheel` and the IMU on `/imu/data`. Speed limits, the anti-wheelie ramp and the encoder counts per wheel turn are in `config/base.yaml`.
- `scan_node` prepares the lidar for SLAM: `/scan` → `/scan_deskewed`. It removes the distortion from the robot's motion during one turn of the lidar and gives every scan the same number of points.
- `bringup.launch.py` starts everything on the robot: robot model, `base_node`, the controller (`teleop:=false` to skip), the lidar (`lidar:=false`) and with `camera:=zed2i` the ZED 2i.
- `teleop.launch.py` is the Xbox controller alone: hold LB and steer with the left stick, RB for full speed. With the controller on a PC in the same network, start bringup with `remote:=true` and on the PC `ros2 launch kiesel_base teleop.launch.py robot:=<name or address of the robot>`: the commands then go over a small UDP link (ports 8770 and 8771) instead of ROS, which is too chatty for Wi-Fi. There is no password: everybody in the network can drive. Only one computer drives at a time: another one can take over after 1 s of silence. With `keyboard:=true` a small window opens for the keyboard, with or without a controller: W A S D or the arrow keys drive while they are held and the window has the focus, Shift is faster. LB on the controller always takes over from the keyboard. Start the window on the computer you sit at, not over SSH.
- `slam.launch.py` builds a map with slam_toolbox, or uses a saved one (`map:=`). Bringup starts it too with `slam:=true`.
- `locate_node` finds the robot in a saved map by itself, also after somebody has put it down elsewhere, and then follows it (`/localized` says whether the pose can be trusted). It compares the lidar scan with the whole map. How that works: [docs/software.md](../docs/software.md#localization).
- `nav.launch.py` lets the robot drive to a goal by itself with Nav2, in a saved map (bringup: `nav:=true`). The path avoids obstacles that the lidar sees; it looks 12 cm above the floor, so lower things, cables and stairs stay invisible.
- `nav_guard` passes the commands of Nav2 on to the motors only while the pose is known, the sensors deliver, the robot is not stuck or lifted, and somebody is connected (controller, web page or Foxglove, 5 s without any of them stop it). `/nav/state` says what is going on.
- `web_node` is a web page for the phone or any other browser: map, goals, camera, driving by hand (joystick on a phone, W A S D or the arrow keys on a PC) and what works and what does not. Start bringup with `web:=true` and open `http://<robot>:8080`; for goals it needs `nav:=true` too. The pictures come from `web_video_node` on port 8081, for now only from the ZED 2i. There is no password: everybody in the network can see the camera and drive.
- `view.launch.py` opens RViz with the lidar scan and the map (`rviz/kiesel.rviz`), also from a PC. With `frame:=map` the map stands still and the robot moves.
- Foxglove works too, on any computer without ROS: start the bridge with `foxglove:=true`, open the connection `ws://<robot>:8765` and import `kiesel_base/config/kiesel.json` (map, lidar, camera, speed). With `nav:=true` you also set the goal there. There is no password: everybody in the network can see the camera and set goals.
- `record.sh` records a drive on the robot into `~/bags/kiesel_<date>_<time>/`: the topics as a rosbag and, with the ZED 2i, the left and right image as AV1 (compressed by the video chip of the Jetson) and the depth as PNG, together about 5 MB/s (`ros2 run kiesel_base record.sh`, Ctrl+C stops). `--svo` adds an SVO2 file for the ZED SDK.

```
mkdir -p ~/kiesel_ws/src && cp -r ros2/kiesel_base ros2/kiesel_description ~/kiesel_ws/src/
vcs import ~/kiesel_ws/src < ros2/kiesel.repos
git -C ~/kiesel_ws/src/ldlidar_stl_ros2 apply "$PWD/ros2/patches/ldlidar_stl_ros2.patch"   # accurate scan time stamps, needed for scan_node
rosdep install --from-paths ~/kiesel_ws/src --ignore-src -y
cd ~/kiesel_ws && colcon build && source install/setup.bash
ros2 launch kiesel_base bringup.launch.py
```

To start it at boot, install `systemd/kiesel.service` (instructions inside). Launch arguments for your robot go into `~/kiesel.env`, e.g. `KIESEL_LAUNCH_ARGS="wheel_separation:=0.172 camera:=zed2i"`. `journalctl -u kiesel -f` shows the log.

Save a map while SLAM is running (on the robot), and use it next time:

```
ros2 run kiesel_base save_map ~/maps/flat
ros2 launch kiesel_base bringup.launch.py slam:=true map:=$HOME/maps/flat
```

With a saved map the robot finds its place within a few seconds. Where several places look the same it needs to drive or turn a little first, or you show it the place: tap on the map of the web page and confirm with "Kiesel is here", or use "2D Pose Estimate" in RViz (`ros2 launch kiesel_base view.launch.py frame:=map`).

Drive to a goal in this map:

```
ros2 launch kiesel_base bringup.launch.py slam:=true map:=$HOME/maps/flat nav:=true web:=true
```

On the web page tap on the map, drag to turn the goal, and confirm with "Drive here". Or use Foxglove (`foxglove:=true`): choose "Publish 2D pose goal" in the map panel and click on the map. The robot never continues by itself after a pause.

| | Controller | Keyboard | Web page | Foxglove |
|---|---|---|---|---|
| pause, keep the goal | LB | Space | Pause | Pause |
| continue | A | Enter | Continue | Continue |
| cancel the goal | B | Esc | Cancel goal | |

Stay close by: it can still get caught on things that the lidar does not see.

ZED 2i (Jetson only): install the [ZED SDK 5.2](https://www.stereolabs.com/developers/release) for your JetPack, then `vcs import ~/kiesel_ws/src < ros2/zed.repos` before `rosdep install`. The camera recording and the picture on the web page also need `sudo apt install python3-gst-1.0 gir1.2-gst-plugins-base-1.0`. The first start downloads the camera calibration and optimizes the depth model (about 6 min). Over Wi-Fi, watch `/camera/left/video` (AV1, about 0.6 MB/s) in Foxglove; the raw images are too much for it.

Your user needs to be in the `dialout` and `input` groups. JetPack ships without the `xpad` driver, and its `cp210x` (lidar USB adapter) does not load, so on the Jetson both modules have to be built yourself.
