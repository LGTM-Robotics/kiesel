# Kiesel 🤖

Kiesel (German for "pebble") is a small robot for indoor use. It builds a map of the flat with its lidar, finds itself in that map and drives to a goal that you click on the map. It has a differential drive, runs ROS 2, and will get a shell in the shape of a pebble.

<p align="center">
  <img src="docs/kiesel.png" width="100%" alt="Kiesel with its shell, seen from the front">
  <img src="docs/kiesel_open.png" width="100%" alt="Kiesel without its shell">
</p>
<p align="center"><sub>Renderings of the CAD model. Without the shell: camera at the front with the battery behind it, lidar on its deck above the electronics, computer at the back.</sub></p>

## Status

Kiesel drives. The shell is not printed yet.

- [x] Motors, encoders and IMU on a Raspberry Pi Pico 2, hand-soldered board
- [x] ROS 2 on a Jetson Orin: odometry, lidar, stereo camera, recordings
- [x] Driving with an Xbox controller or the keyboard, also from a PC over Wi-Fi
- [x] Mapping with `slam_toolbox`
- [x] Global and continuous localization in a saved map
- [x] Driving to goals with Nav2
- [x] Web page for the phone: camera, map, goals, joystick
- [ ] Print the shell
- [ ] Extend the map while driving
- [ ] Commands in plain language, e.g. "drive to the kitchen"

## Design

The base plate carries everything. The shell is only a cover and can be lifted off. Both are designed in OpenSCAD.

## System overview

<p align="center"><img src="hardware/wiring/overview.svg" width="100%" alt="Kiesel system overview"></p>

Parts, power and wiring: [hardware overview](docs/hardware.md).

## Repository

| | |
|---|---|
| [`docs/software.md`](docs/software.md) | how the software works |
| [`docs/hardware.md`](docs/hardware.md) | parts, power, wiring |
| [`ros2/`](ros2/README.md) | ROS 2 packages, installation and start |
| [`firmware/`](firmware/README.md) | MicroPython firmware of the Pico, wiring, protocol |
| [`hardware/`](hardware) | CAD renders, drawings |

## License

Code is licensed under [Apache-2.0](LICENSE).
