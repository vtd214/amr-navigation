# AMR Navigation

ROS 2 Humble software for TIV, a mecanum-wheel mobile robot (60 × 44 cm). A Raspberry Pi on the robot runs the motor link, IMU, LiDAR and odometry. A PC on the same Wi-Fi network runs mapping, Nav2 and RViz.

For the system design, data flow and serial protocol, see [Architecture](docs/ARCHITECTURE.md).

## Packages

### Used on the robot

| Package | Runs on | Purpose |
| --- | --- | --- |
| `tiv_bringup` | Pi | Starts the motor controller, EKF, SICK LiDAR and robot model |
| `pi_amr_controller` | Pi | Serial link to the STM32, odometry, IMU, heading control |
| `sick_scan2` | Pi | SICK TiM5xx driver (third-party) |
| `amr_common` | Pi | Shared messages (`WheelTelemetry`, `HookUp`) |
| `tiv_navigation2` | PC | Nav2 launch file, parameters, behavior trees and helper scripts |
| `tiv_nav_plugins` | PC | Nav2 plugins: `BodyPlanner`, `SectionController`, `MemoryLayer` |
| `tiv_cartographer` | PC | Mapping with Cartographer |
| `deploy` | both | Not a package: maps, network settings and the Pi's controller config ([details](deploy/README.md)) |

### Earlier workspace

These packages come from the first version of the workspace. The `tiv_*` packages do not use them.

| Package | Purpose |
| --- | --- |
| `amr_bringup` | Older launch file, for the robot or simulation |
| `amr_description` | Older robot URDF |
| `amr_lidars` | Starts one LiDAR driver, chosen by `LIDAR_TYPE` ([details](amr_lidars/README.md)) |
| `amr_simulation` | Gazebo launch files, models and warehouse world |
| `amr_gui` | Operator interface (Qt 6) |
| `scan_safety` | Warning and error zones for laser scans ([details](scan_safety/README.md)) |

`cartographer`, `cartographer_ros`, `mecanum_drive_controller` and `sick_scan2` are third-party and keep their own licenses. `workspace_data` holds an old map and wheel measurements.

## Installation

### Raspberry Pi

```bash
mkdir -p ~/amr_nav_test/src && cd ~/amr_nav_test
git clone https://github.com/vtd214/amr-navigation.git src/amr-navigation
source /opt/ros/humble/setup.bash
rosdep install --from-paths src/amr-navigation/{tiv_bringup,pi_amr_controller,amr_common,sick_scan2} --ignore-src -r -y --skip-keys sick_scan2
colcon build --packages-up-to tiv_bringup
```

> **Warning:** building `pi_amr_controller` overwrites `/var/amr/config/pi_amr_controller.yaml`, and building `amr_description` overwrites `/var/amr/config/amr.urdf`. Back up these files first if you changed them. `tiv_bringup` does not read them.

### PC

The behavior tree paths in `tiv_navigation2/param/tiv.yaml` point to `/home/tiv/tiv_nav_ws/install`. Change `default_nav_to_pose_bt_xml` and `default_nav_through_poses_bt_xml` if your user name or workspace is different.

```bash
git clone https://github.com/vtd214/amr-navigation.git ~/amr-navigation-src
mkdir -p ~/tiv_nav_ws/src && cd ~/tiv_nav_ws
cp -r ~/amr-navigation-src/tiv_{nav_plugins,navigation2,cartographer} src/
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build
```

Then copy the files in [`deploy`](deploy/README.md) to the places listed there, on both machines. Both machines must use CycloneDDS and `ROS_DOMAIN_ID=30`, which `deploy/cyclonedds/env.sh` sets.

## Running the robot

Keep the robot still while the bringup starts. Start it only once.

**1. On the Pi**, start the robot:

```bash
source ~/amr_nav_test/install/setup.bash && source ~/tiv_ws/cyclonedds/env.sh
ros2 launch tiv_bringup robot.launch.py controller_params:=$HOME/tiv_ws/validation/pi_amr_controller_byid.yaml
```

**2. On the PC**, check that the LiDAR sends about 15 scans per second:

```bash
source ~/tiv_nav_ws/install/setup.bash && source ~/tiv_ws/cyclonedds/env.sh
ros2 topic hz /scan
```

**3. On the PC**, start Nav2:

```bash
ros2 launch tiv_navigation2 navigation2.launch.py map:=$HOME/maps/tiv_room2.yaml
```

**4. In RViz**, set **2D Pose Estimate** at the robot's real position, check that the laser points lie on the walls, then send a **Nav2 Goal**.

> **Warning:** the LiDAR does not see behind the robot, and the robot can reverse slowly for up to 0.5 m. Do not stand behind it. No emergency stop is included in this software, so keep the motor power switch within reach.

### Driving by hand

Only when no goal is running:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.15 -p turn:=0.3
```

### Making a new map

With the bringup running and Nav2 closed, start Cartographer on the PC, drive slowly through the room, then save the map:

```bash
ros2 launch tiv_cartographer cartographer.launch.py
ros2 run nav2_map_server map_saver_cli -f ~/maps/my_room
```

## Troubleshooting

| Problem | Solution |
| --- | --- |
| No `/scan` after the LiDAR lost power | Restart the bringup, then Nav2. The driver does not reconnect |
| All goals are cancelled | `scan_filter` cancels goals when `/scan` stops. Check the LiDAR and Wi-Fi |
| PC does not see the Pi's topics | Source `env.sh` on both machines and check the interface name in `cyclonedds.xml` |
| Laser points do not match the map | Set 2D Pose Estimate again |
| "No path" to a goal | Check that every gap is wide enough for the 44 cm body plus a margin on each side |

## Current limitations

- `amr_simulation` does not build from a fresh clone: its `CMakeLists.txt` installs an `rviz` folder that is not in the repository.
- `amr_app_manager`, `amr_safety`, `mission_handler` and `navigation2` are placeholders with no code yet.
- See [Known limitations](docs/ARCHITECTURE.md#8-known-limitations) for the rest.

## Related repositories

- [stm32-mecanum-controller](https://github.com/vtd214/stm32-mecanum-controller): motor control firmware. The robot uses the `feature/uart-crc16` branch
- [TIV-AMR-Status-Display](https://github.com/vtd214/TIV-AMR-Status-Display): ESP32 status display
- [IMU_Calibration_BMI088](https://github.com/vtd214/IMU_Calibration_BMI088): IMU calibration tool
