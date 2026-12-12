# ROS 2

ROS 2 Humble, running on the Jetson.

## kiesel_description

The robot model (`urdf/kiesel.urdf.xacro`) with the dimensions from the CAD. Wheel separation, wheel radius, lidar height (`laser_z`) and the camera (`camera:=mipi` or `zed2i`) are launch arguments, so a robot built differently needs no code change.

## kiesel_base

- `base_node` turns `/cmd_vel` into motor commands for the Pico (UART, see `firmware/`). Speed limits and the anti-wheelie ramp are in `config/base.yaml`.
- `bringup.launch.py` starts everything on the robot: robot model, `base_node`, the controller (`teleop:=false` to skip) and the lidar (`lidar:=false`).
- `teleop.launch.py` is the Xbox controller alone: hold LB and steer with the left stick, RB for full speed. It also works on a PC in the same network.
- `view.launch.py` opens RViz with the lidar scan (`rviz/kiesel.rviz`), also from a PC.

```
mkdir -p ~/kiesel_ws/src && cp -r ros2/kiesel_base ros2/kiesel_description ~/kiesel_ws/src/
vcs import ~/kiesel_ws/src < ros2/kiesel.repos
rosdep install --from-paths ~/kiesel_ws/src --ignore-src -y
cd ~/kiesel_ws && colcon build && source install/setup.bash
ros2 launch kiesel_base bringup.launch.py
```

To start it at boot, install `systemd/kiesel.service` (instructions inside). Launch arguments for your robot go into `~/kiesel.env`, e.g. `KIESEL_LAUNCH_ARGS="wheel_separation:=0.172 camera:=zed2i"`. `journalctl -u kiesel -f` shows the log.

Your user needs to be in the `dialout` and `input` groups. JetPack ships without the `xpad` driver, and its `cp210x` (lidar USB adapter) does not load, so on the Jetson both modules have to be built yourself.
