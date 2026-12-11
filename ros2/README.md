# ROS 2

ROS 2 Humble, running on the Jetson.

## kiesel_base

- `base_node` turns `/cmd_vel` into motor commands for the Pico (UART, see `firmware/`). Wheel separation and radius are in `config/base.yaml`.
- `teleop.launch.py` adds an Xbox controller: hold LB and steer with the left stick, RB for full speed.

```
mkdir -p ~/kiesel_ws/src && cp -r ros2/kiesel_base ~/kiesel_ws/src/
cd ~/kiesel_ws && colcon build && source install/setup.bash
ros2 launch kiesel_base teleop.launch.py
```

Your user needs to be in the `dialout` and `input` groups. JetPack ships without the `xpad` driver, so on the Jetson the controller only works after building that module yourself.
