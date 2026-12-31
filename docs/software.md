# Software

Installation and start: [ros2/README.md](../ros2/README.md), [firmware/README.md](../firmware/README.md).

The Pico controls the motors and reads the encoders and the IMU. Everything else runs in ROS 2 Humble on the Jetson.

```mermaid
flowchart LR
  phone["Phone or any browser"]
  subgraph PC
    foxglove[Foxglove]
    teleop["teleop_node: controller, keyboard"]
  end
  subgraph Robot
    remote[remote_node] ---> base
    web[web_node] -- joystick --> base
    web -- "goal, pause, continue" --> guard
    lidar --> scan[scan_node]
    base[base_node] -- odometry --> scan
    scan --> locate["locate_node or slam_toolbox"]
    locate -- pose, map --> nav[Nav2]
    guard[nav_guard] -- goal --> nav
    nav -- commands --> guard
    guard ---> base
    base <-- UART --> pico["Pico: motors, encoders, IMU"]
  end
  teleop -- UDP --> remote
  phone -- WebSocket --> web
  foxglove -- "goal, pause, continue" --> guard
```

The controller (UDP), the web page and Foxglove (both WebSocket) use the Wi-Fi. ROS itself should stay on the robot: put `export ROS_LOCALHOST_ONLY=1` into `~/kiesel.env`, otherwise it is open to every ROS computer in the network. There is no password anywhere: everybody in the network can watch and drive.

## Odometry

`base_node` takes the distance from the wheel encoders and the heading from the IMU, 50 times per second. The error grows with the distance: 71 cm on a recorded drive of 34 m. The localization corrects it.

## Lidar deskewing

![A scan taken while the robot moves is straightened with the odometry](deskewing.gif)

*Simulated scans, real code. The second example shows the motion 5 times larger than it is.*

One turn of the lidar takes 0.1 s, and the robot moves meanwhile. `scan_node` looks up the odometry at the time of every single point and shifts the point accordingly.

## Localization

![The robot finds itself in a map, follows its pose, and finds itself again after it was carried away](localization.gif)

*Made-up flat, real code. The blue search window is drawn larger than it is.*

`locate_node` compares the lidar scan with a saved map (correlative scan matching on a likelihood field):

- Pose unknown: it searches the whole map and accepts a place only if it fits clearly better than all others. No start pose is needed. Where places look alike, the robot has to move a little first, or you tap on the map of the web page where it stands. About 1 m off is fine, and the direction does not matter.
- Pose known: it searches only close to where the odometry says the robot is, 10 times per second.
- Scans stop fitting, e.g. because somebody carried the robot away: it searches the whole map again.

On our recordings it followed the pose as accurately as a tuned AMCL (about 1 cm) and found a lost pose more reliably, so we use it instead.

New maps are built with `slam_toolbox` in a separate run. A saved map does not change or grow yet.

## Driving to a goal

You click a goal on the map, on the web page or in Foxglove. Nav2 plans the path and follows it at 0.25 m/s around everything the lidar sees. The lidar looks 12 cm above the floor: lower things and stairs are invisible to it.

`nav_guard` sits between Nav2 and the motors. It stops the robot when you press pause, nobody has been connected for 5 s, the pose is unknown, sensor data is missing, or the robot is tilted or stuck. It then waits until you press continue or set a new goal. If it was tilted or had lost its pose, the old goal is gone and it needs a new one. Only after a sensor gap of less than 1 s does it go on by itself.

## Control over Wi-Fi

`teleop_node` on the PC sends the commands of the controller or the keyboard by UDP to `remote_node` on the robot. Each packet goes out twice, on two ports with different Wi-Fi priority, so a lost or stuck one does not matter. "Pause" is repeated until the robot confirms it, for up to 6 s.

Wi-Fi can also deliver a command seconds late. Every driving command therefore carries a time stamp from the robot's own clock, and `base_node` ignores those older than 0.3 s. The Pico brakes too if it hears nothing for 0.3 s.

Only one sender can drive at a time.

## Web page

`web_node` serves a page with the camera, the map and a joystick (W A S D on a PC). It needs no app and no internet, only a browser in the same network.

The map shows what the lidar sees now: white dots for walls and things, green for free space. Where the dots do not match the walls, something has moved.

Commands that arrive too late do not count. When the connection is lost, driving by hand stops after 0.3 s and a drive to a goal after 5 s, unless somebody else is connected. The Xbox controller has priority over the page.

The video is sent as single JPEG pictures, the next one only when the last one has been shown. Slow Wi-Fi means fewer pictures, not old ones.

## Health

Motors, encoders, IMU, lidar, camera and navigation report on `/diagnostics`, the ROS standard for this. The web page shows them as a list when you tap on the status.

The robot has no sensor for the motor voltage. `base_node` reports the motors when the wheels should have rolled 15 cm and no encoder has moved, e.g. because the motor battery or an encoder cable is unplugged, or because both wheels are blocked. A drive to a goal pauses when the robot has not got away from the spot for 8 s. A single blocked wheel is not noticed.

## Camera and recordings

The Jetson compresses both camera images to AV1 (30 fps) and the depth to PNG (10 fps). `record.sh` saves them with all sensor data as a rosbag, about 5 MB/s, which plays in Foxglove.
