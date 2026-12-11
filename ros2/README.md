# ROS 2

ROS 2 Humble, running on the Jetson.

## kiesel_base

- `base_node` turns `/cmd_vel` into motor commands for the Pico (UART, see `firmware/`). Wheel separation and radius are in `config/base.yaml`.
- `bringup.launch.py` starts everything on the robot: `base_node`, the controller (`teleop:=false` to skip) and the lidar (`lidar:=false`).
- `teleop.launch.py` is the Xbox controller alone: hold LB and steer with the left stick, RB for full speed. It also works on a PC in the same network.
- `view.launch.py` opens RViz with the lidar scan (`rviz/kiesel.rviz`), also from a PC.

```
mkdir -p ~/kiesel_ws/src && cp -r ros2/kiesel_base ~/kiesel_ws/src/
vcs import ~/kiesel_ws/src < ros2/kiesel.repos
rosdep install --from-paths ~/kiesel_ws/src --ignore-src -y
cd ~/kiesel_ws && colcon build && source install/setup.bash
ros2 launch kiesel_base bringup.launch.py
```

To start it at boot, install `systemd/kiesel.service` (instructions inside). `journalctl -u kiesel -f` shows the log.

Your user needs to be in the `dialout` and `input` groups. JetPack ships without the `xpad` driver, and its `cp210x` (lidar USB adapter) does not load, so on the Jetson both modules have to be built yourself.
