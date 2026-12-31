# Hardware

## Parts

| | |
|---|---|
| Computer | NVIDIA Jetson Orin |
| Microcontroller | Raspberry Pi Pico 2 H |
| Motors | 2 × JGA25-370, 12 V, 170 rpm, with encoders |
| Motor driver | TB6612FNG |
| Wheels | 67 mm, 172 mm apart, swivel caster at the front |
| Lidar | LDROBOT D500, 360°, 10 Hz |
| Camera | Stereolabs ZED 2i |
| IMU | ST LSM6DSV16X |
| Battery | 3S LiPo |
| Fuse and switch | 10 A blade fuse, switch for at least 10 A at 12 V DC |

Another computer works too if it runs ROS 2 Humble. For a Raspberry Pi 5 that means Humble in a container, because there are no ready-made packages for its Ubuntu version, and a 5 V supply. We have not tried it. The ZED 2i and the video compression need a Jetson.

## Power

The fuse belongs directly behind the battery, then comes the switch. After that the battery voltage (9.0 to 12.6 V) goes to the motor driver and the Jetson without a converter; the carrier board of the Jetson accepts 9 to 20 V. The Pico gets 5 V from the Jetson, so the motors stay still when the Jetson is off. The Pico supplies the encoders and the IMU with 3.3 V.

The robot does not measure the battery voltage, so use a LiPo alarm on the balance connector.

## Wiring

Pico, motor driver and IMU sit in sockets on a 9 × 7 cm perfboard. The pins of the Pico are listed in [firmware/README.md](../firmware/README.md#wiring). Lidar and camera are plugged into the Jetson by USB.

<p align="center"><img src="../hardware/perfboard/connections.png" width="100%" alt="Perfboard with Pico, motor driver and IMU: all pins, and the cables to the motors, the battery and the Jetson"></p>

## Shell

Designed in OpenSCAD, not printed yet. It measures 232 × 232 mm and needs a printer bed of at least 235 × 235 mm.
