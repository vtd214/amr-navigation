# Architecture

This document explains how the AMR software is divided into nodes, how data moves between them, and what is not finished yet. For installation and launch commands, see the [README](../README.md).

## 1. System overview

The robot has two controllers. The Raspberry Pi runs ROS 2 and handles odometry, LiDAR, mapping and the operator interface. The STM32 runs the wheel speed loops and stops the motors if commands stop arriving.

```mermaid
flowchart LR
    SRC["Velocity source<br/>(teleop or planner)"]
    subgraph PI["Raspberry Pi (ROS 2)"]
        CTRL["pi_amr_controller"]
        LIDAR["LiDAR driver"]
        SAFE["scan_safety"]
        SLAM["Cartographer"]
        GUI["amr_gui"]
    end
    STM["STM32F401<br/>wheel control"]

    SRC -- "/cmd_vel" --> CTRL
    CTRL <-- "UART, 115200 baud" --> STM
    CTRL -- "/odom" --> SLAM
    LIDAR -- "/scan" --> SLAM
    LIDAR -- "/scan" --> SAFE
    LIDAR -- "/scan" --> GUI
    SLAM -- "/map" --> GUI
    CTRL -- "/wheel_telemetry" --> GUI
    GUI -- "/set_wheel_pid" --> CTRL
    SAFE -- "/scan_safety/diagnostics" --> DIAG["Monitoring"]
```

The workspace does not include a velocity source. `/cmd_vel` has to come from another node, such as a teleop tool.

## 2. Responsibilities

| Component | Does | Does not |
| --- | --- | --- |
| `pi_amr_controller` | Sends velocity and PID commands to the STM32, computes odometry | Check for obstacles or limit speed |
| STM32 firmware | Inverse kinematics, acceleration ramp, wheel speed control, command watchdog | Know the robot's position |
| `amr_lidar_bringup` | Starts the driver selected by `LIDAR_TYPE` | Process scans |
| `scan_safety` | Reports obstacles in the warning and error zones | Stop the robot |
| Cartographer | Builds the map and localizes the robot | Plan paths |
| `amr_gui` | Shows wheel data, map and scan, sets PID gains, switches SLAM mode | Send `/cmd_vel` |

Only `pi_amr_controller` communicates with the STM32. The firmware is in [stm32-mecanum-controller](https://github.com/vtd214/stm32-mecanum-controller).

## 3. ROS interfaces

### Topics

| Topic | Type | Publisher | Subscriber |
| --- | --- | --- | --- |
| `/cmd_vel` | `geometry_msgs/Twist` | External | `pi_amr_controller` |
| `/odom` | `nav_msgs/Odometry` | `pi_amr_controller` | Cartographer, when odometry is enabled |
| `/wheel_telemetry` | `amr_common/WheelTelemetry` | `pi_amr_controller` | `amr_gui` |
| `/set_wheel_pid` | `amr_common/WheelTelemetry` | `amr_gui` | `pi_amr_controller` |
| `/imu/gyro_z_feedback` | `std_msgs/Float64MultiArray` | `pi_amr_controller` | None yet |
| `/scan` | `sensor_msgs/LaserScan` | LiDAR driver | `scan_safety`, Cartographer, `amr_gui` |
| `/map` | `nav_msgs/OccupancyGrid` | Cartographer | `amr_gui` |
| `/scan_safety/diagnostics` | `diagnostic_msgs/DiagnosticArray` | `scan_safety` | None yet |

`/imu/gyro_z_feedback` contains two values: the STM32 timestamp in ms and the yaw rate in rad/s.

### Services

`amr_gui` controls Cartographer through `/start_trajectory`, `/finish_trajectory` and `/write_state`.

### Coordinate frames

```mermaid
flowchart LR
    MAP["map"] -- "Cartographer" --> ODOM["odom"]
    ODOM -- "pi_amr_controller, 50 Hz" --> FP["base_footprint"]
    FP -- "URDF, fixed" --> BASE["base_link"]
    BASE -- "URDF, fixed" --> LASER["laser_frame"]
```

Each transform must have one publisher. Because `pi_amr_controller` publishes `odom` → `base_footprint`, Cartographer has to run with `provide_odom_frame = false`.

## 4. Motion control

```mermaid
sequenceDiagram
    participant S as Velocity source
    participant P as pi_amr_controller
    participant M as STM32

    S->>P: /cmd_vel
    P->>M: Velocity frame (0x01)
    loop Every 10 ms
        M->>M: Ramp, feedforward and PID
    end
    loop Every 20 ms
        M->>P: Wheel speed frame (0x01)
        P->>P: Forward kinematics, odometry
    end
```

- A velocity frame is sent once for each `/cmd_vel` message. The Pi does not repeat it.
- If the STM32 gets no valid velocity frame for more than 500 ms, it stops the motors. The velocity source therefore has to publish continuously.
- The Pi integrates wheel speeds into odometry at 50 Hz. Wheel slip is not corrected here.

### Serial protocol

Every frame starts with `0xAA 0x55` and a command ID, and ends with the XOR of all previous bytes. Multi-byte values are big-endian. All values are `int16`, except the IMU timestamp, which is `uint32`.

| Direction | ID | Size | Content |
| --- | --- | --- | --- |
| Pi → STM32 | `0x01` | 10 bytes | `vx`, `vy`, `wz` × 1000 |
| Pi → STM32 | `0x02` | 28 bytes | `kp`, `ki`, `kd` × 1000 for four wheels |
| STM32 → Pi | `0x01` | 12 bytes | Four wheel speeds, RPM × 10 |
| STM32 → Pi | `0x03` | 10 bytes | `kp`, `ki`, `kd` × 1000, first wheel only |
| STM32 → Pi | `0x04` | 10 bytes | Timestamp in ms, yaw rate × 1000 |

Wheels are ordered front left, front right, rear left, rear right.

## 5. Obstacle zones

`scan_safety` transforms each scan into `base_footprint` and counts the points inside two rectangles.

| Level | Condition |
| --- | --- |
| `OK` | Both zones are clear |
| `WARN` | An obstacle is in the warning zone |
| `ERROR` | An obstacle is in the error zone, or scan or transform data is missing |

The node reports `ERROR` until the first usable scan, and when scans stop for more than 0.5 s. **It does not stop the robot.** See its [README](../scan_safety/README.md) for the settings.

## 6. Mapping and localization

The operator changes mode in `amr_gui`. The GUI finishes the trajectory it started earlier, if there is one, then starts a new one with the matching configuration:

| Mode | Configuration file |
| --- | --- |
| Mapping | `amr_mapping.lua` |
| Localization | `amr_localization.lua` |

Maps are saved as `.pbstream` files through `/write_state`. Cartographer is started separately, not by `amr_bringup`.

## 7. Startup and configuration

`amr_bringup.launch.py` starts one of two groups:

| Mode | Starts |
| --- | --- |
| Robot (default) | LiDAR driver, robot state publisher |
| `simulation_mode:=true` | Gazebo, robot state publisher, simulated robot |

`pi_amr_controller`, `scan_safety`, Cartographer and `amr_gui` are started separately.

Settings are read from `/var/amr/config`, or from the folder in `CONFIG_FOLDER`. The build installs the package defaults there, so check your robot-specific changes after each build.

| File | Used by |
| --- | --- |
| `amr_config.sh` | Environment variables, including `LIDAR_TYPE` |
| `amr_lidars.yaml` | LiDAR driver selection |
| `pi_amr_controller.yaml` | Serial port and robot geometry |
| `scan_safety.yaml` | Zone corners and timeouts |

## 8. Known limitations

**Safety**

- No node acts on `scan_safety` results, so obstacles do not stop the robot.

**Motion**

- Parameter names in `pi_amr_controller.yaml` do not match the node. It reads `port_name`, `base_x` and `base_y`, but the file sets `serial_port`, `wheel_base_x` and `wheel_base_y`. The built-in defaults are used instead.
- `cmd_vel_timeout`, `max_wheel_speed_mps` and the gain settings in the same file are not implemented.
- `linear.y` is inverted when a command is sent, but not when odometry is computed. Lateral odometry therefore has the opposite sign to the command. This comes from reading the code and has not been checked on the robot.
- The serial port is opened once at startup and is not reopened after a disconnect.
- IMU data is not used in odometry, and the IMU is disabled in the current firmware.

**Files missing from the repository**

- `amr_mapping.lua` and `amr_localization.lua`, needed by the GUI.
- `amr_1lidar.urdf` and `amr_2lidar.urdf`, needed by `amr_bringup`. The repository provides `amr.urdf`.
- The `old_office` world, which `amr_bringup` selects by default. The repository provides `warehouse`.

**Not implemented**

- Localization mode ignores the selected `.pbstream` file.
- `amr_app_manager`, `amr_safety`, `mission_handler` and `navigation2` contain no code.
