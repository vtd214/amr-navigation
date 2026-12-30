# Architecture

This document explains how the software of the TIV robot is divided into nodes, how data moves between them, and what is not finished yet. For installation and launch commands, see the [README](../README.md).

## 1. System overview

Three computers work together. The STM32 controls the wheels. The Raspberry Pi connects the STM32, IMU and LiDAR to ROS 2. The PC does the heavy work: localization, planning and display.

```mermaid
flowchart LR
    subgraph PC["PC (ROS 2)"]
        FILTER["scan_filter"]
        AMCL["AMCL"]
        NAV["Nav2 with<br/>tiv_nav_plugins"]
    end
    subgraph PI["Raspberry Pi (ROS 2)"]
        LIDAR["SICK TiM5xx driver"]
        EKF["EKF"]
        CTRL["pi_amr_controller"]
    end
    STM["STM32F401<br/>wheel control, IMU"]

    LIDAR -- "/scan" --> FILTER
    LIDAR -- "/scan" --> AMCL
    FILTER -- "/scan_filtered" --> NAV
    AMCL -- "robot pose" --> NAV
    NAV -- "/cmd_vel" --> CTRL
    CTRL <-- "UART, 115200 baud" --> STM
    CTRL -- "/odom, /imu/data" --> EKF
    EKF -- "/odometry/filtered" --> NAV
```

The PC and Pi talk over Wi-Fi with CycloneDDS on `ROS_DOMAIN_ID` 30.

### Wheel layout

The rollers form an O pattern seen from above. This is intentional, for research. In this layout the wheels cannot measure how much the robot turns, and driving sideways also turns the robot. Heading therefore comes from the IMU, and Nav2 does not drive sideways.

## 2. Responsibilities

| Component | Does | Does not |
| --- | --- | --- |
| STM32 firmware | Wheel speed control, IMU reading, stops when commands stop | Know the robot's position |
| `pi_amr_controller` | Sends velocity to the STM32, publishes wheel odometry and IMU data, holds the heading | Check for obstacles |
| `ekf_node` | Combines wheel speed and IMU yaw rate | Use sideways wheel speed or wheel yaw |
| `scan_filter` | Removes false LiDAR points, cancels goals when `/scan` stops | Change the scan used by AMCL |
| AMCL | Finds the robot in the saved map | Build maps |
| `BodyPlanner` | Plans a path that the whole 60 × 44 cm body can follow | Drive the robot |
| `SectionController` | Drives the path | Choose the route |
| `MemoryLayer` | Remembers obstacles the LiDAR no longer sees | See objects above or below the scan plane |
| `turn_room` | Moves the robot out of a spot that is too narrow to turn in | Move more than 0.5 m |

The firmware is in [stm32-mecanum-controller](https://github.com/vtd214/stm32-mecanum-controller).

## 3. ROS interfaces

### Topics

| Topic | Type | Publisher | Subscriber |
| --- | --- | --- | --- |
| `/cmd_vel` | `geometry_msgs/Twist` | Nav2 or teleop | `pi_amr_controller` |
| `/odom` | `nav_msgs/Odometry` | `pi_amr_controller`, 50 Hz | EKF |
| `/imu/data` | `sensor_msgs/Imu` | `pi_amr_controller`, about 25 Hz | EKF |
| `/odometry/filtered` | `nav_msgs/Odometry` | EKF, 30 Hz | Nav2 |
| `/scan` | `sensor_msgs/LaserScan` | SICK driver, 15 Hz | AMCL, `scan_filter`, Cartographer |
| `/scan_filtered` | `sensor_msgs/LaserScan` | `scan_filter` | `MemoryLayer` in both costmaps |
| `/map` | `nav_msgs/OccupancyGrid` | Map server or Cartographer | Nav2, RViz |
| `/wheel_telemetry` | `amr_common/WheelTelemetry` | `pi_amr_controller` | `amr_gui` |
| `/set_wheel_pid` | `amr_common/WheelTelemetry` | `amr_gui` | `pi_amr_controller` |
| `/imu/gyro_z_feedback` | `std_msgs/Float64MultiArray` | `pi_amr_controller` | None (diagnostics) |
| `/yaw_rate_loop/debug` | `std_msgs/Float64MultiArray` | `pi_amr_controller` | None (diagnostics) |

`/imu/data` contains only the yaw rate. Its orientation and acceleration are marked as not available.

### Actions

`/turn_room` (`nav2_msgs/BackUp`) is called by the behavior tree when the robot is stuck.

### Coordinate frames

```mermaid
flowchart LR
    MAP["map"] -- "AMCL, or Cartographer<br/>while mapping" --> ODOM["odom"]
    ODOM -- "EKF" --> FP["base_footprint"]
    FP -- "URDF, fixed" --> BASE["base_link"]
    BASE -- "URDF, fixed" --> LASER["laser_frame"]
    BASE -- "URDF, fixed" --> IMU["imu_link"]
```

Each transform must have one publisher. `tiv_bringup` therefore sets `publish_tf` to false in `pi_amr_controller`, and Cartographer runs with `provide_odom_frame = false`. Do not run Nav2 and Cartographer at the same time.

## 4. Motion control

```mermaid
sequenceDiagram
    participant N as Nav2 or teleop
    participant P as pi_amr_controller
    participant M as STM32

    N->>P: /cmd_vel
    loop At 50 Hz, up to 0.5 s after the last /cmd_vel
        P->>P: Heading control with the IMU
        P->>M: Velocity frame (0x01)
    end
    M->>P: Wheel speeds (0x01) and yaw rate (0x04)
```

- When turning, `pi_amr_controller` compares the requested yaw rate with the IMU and corrects it.
- When driving without a turn command, it holds the heading measured at the start.
- If no `/cmd_vel` arrives for 0.5 s, it sends a stop. The STM32 also stops by itself when valid velocity frames stop arriving.
- If the robot is told to turn but hardly moves for 3 s, the rotation is stopped until a new turn command.
- Each wheel is limited to 0.4 m/s.

### Serial protocol

Every frame starts with `0xAA`, a format byte and a command ID. Multi-byte values are big-endian. All values are `int16`, except the IMU timestamp, which is `uint32`.

| Format byte | Checksum |
| --- | --- |
| `0x55` | XOR of all previous bytes, 1 byte |
| `0x56` | CRC-16/CCITT-FALSE, 2 bytes |

The Pi sends the format set by `uart_checksum` and accepts both. TIV uses `crc16`.

| Direction | ID | Size (XOR / CRC-16) | Content |
| --- | --- | --- | --- |
| Pi → STM32 | `0x01` | 10 / 11 bytes | `vx`, `vy`, `wz` × 1000 |
| Pi → STM32 | `0x02` | 28 / 29 bytes | `kp`, `ki`, `kd` × 1000 for four wheels |
| STM32 → Pi | `0x01` | 12 / 13 bytes | Four wheel speeds, RPM × 10 |
| STM32 → Pi | `0x03` | 10 / 11 bytes | `kp`, `ki`, `kd` × 1000, first wheel only |
| STM32 → Pi | `0x04` | 10 / 11 bytes | Timestamp in ms, yaw rate × 1000 |

Wheels are ordered front left, front right, rear left, rear right.

The link is two-wire RS485, so both sides cannot send at once. With `uart_half_duplex: true`, the Pi sends only in the quiet gap 3 to 9 ms after data from the STM32. If nothing arrives for more than 60 ms, it sends anyway so that a stop still gets through.

## 5. Navigation

### Obstacle detection

`scan_filter` removes small groups of points closer than 0.8 m, because this LiDAR reports objects there that do not exist. `MemoryLayer` then gives every map cell a score. Repeated hits mark an obstacle, and beams that pass through remove it again. One false point is not enough to mark a cell, and a thin chair leg missed by a few scans is not forgotten. Unseen obstacles are kept for 90 s.

The LiDAR covers ±115°, so the area behind the robot is only known from this memory.

### Planning

`BodyPlanner` searches position and heading with the real rectangle of the robot.

1. It uses forward arcs and turns in place, with a 3 cm margin around the body, then 2 cm.
2. If that fails, it allows reverse pieces of up to 0.5 m.
3. If that fails too, it ignores remembered objects that have not been seen for a while, and as a last try uses a 1.5 cm margin.

If the body does not fit at the goal, the path ends at the nearest pose where it fits, within 0.3 m. The current path is kept while it is free, so the robot does not keep changing its route.

### Driving

`SectionController` splits the path into forward, turning and reverse sections. Nav2's MPPI controller drives the forward sections. The plugin drives the turns and reverses itself and checks the body against the local costmap first.

| Limit | Value |
| --- | --- |
| Forward speed | 0.15 m/s |
| Reverse speed | 0.05 m/s |
| Turning speed | 0.3 rad/s |
| Goal tolerance | 0.15 m, 0.2 rad |

### Recovery

When the robot is stuck, the behavior tree calls `turn_room`. It looks for the nearest place, at most 0.5 m forward or back, where the robot can turn. The local costmap is never cleared, because it holds the obstacles behind the robot.

## 6. Mapping

`tiv_cartographer` builds a map from `/scan`. Wheel odometry is not used (`use_odometry = false`). Maps are saved with `map_saver_cli` as `.pgm` and `.yaml` files and loaded by Nav2. The current map is `deploy/maps/tiv_room2.yaml`, with 5 cm cells.

## 7. Configuration

| File | Used for |
| --- | --- |
| `tiv_bringup/config/pi_amr_controller.yaml` | Robot size, serial link, heading control |
| `deploy/pi/pi_amr_controller_byid.yaml` | The same, with the fixed USB port name of the Pi |
| `tiv_bringup/config/ekf.yaml` | EKF inputs |
| `tiv_bringup/config/sick_tim_5xx.yaml` | LiDAR address and angle range |
| `tiv_bringup/urdf/tiv.urdf` | Sensor positions |
| `tiv_navigation2/param/tiv.yaml` | All Nav2 settings |
| `tiv_navigation2/param/tiv_dwb.yaml` | Older settings with the DWB controller, not used |

The older `amr_*` packages read their settings from `/var/amr/config`. The `tiv_*` packages do not.

## 8. Known limitations

**Safety**

- The LiDAR sees one plane, 11 cm above the floor. Lower objects and overhanging parts are not detected.
- The area behind the robot is not measured while it reverses.
- Nav2 runs on the PC, so navigation stops if Wi-Fi fails.
- There is no emergency stop in software.

**Motion**

- Sideways driving is not accurate, because of the wheel layout.
- The robot may stop at a different heading when the goal is too narrow for its body.
- The serial port is opened once at startup and is not reopened after a disconnect.
- The SICK driver does not reconnect after the LiDAR loses power.

**Older packages**

- `pi_amr_controller/config/config.yaml`, installed to `/var/amr/config`, uses parameter names the node does not read. Use the file in `tiv_bringup` instead.
- `amr_gui` expects `amr_mapping.lua` and `amr_localization.lua`, which are not in the repository.
- `amr_bringup` expects `amr_1lidar.urdf` or `amr_2lidar.urdf`, and by default the `old_office` world. None of them is in the repository.
- `amr_simulation` does not build from a fresh clone, because the `rviz` folder is missing.
- `scan_safety` reports obstacles but no node acts on it.
- `amr_app_manager`, `amr_safety`, `mission_handler` and `navigation2` contain no code.
