# AMR Navigation

ROS 2 workspace for a mecanum-wheel autonomous mobile robot running on a Raspberry Pi. It covers bringup, LiDAR selection, SLAM, laser-scan safety zones and Gazebo simulation.

> **Status:** in development. This is a snapshot of the robot's workspace. See [Current limitations](#current-limitations).

For the system design, data flow and serial protocol, see [Architecture](docs/ARCHITECTURE.md).

## Packages

### Robot packages

| Package | Purpose |
| --- | --- |
| `amr_bringup` | Main launch file, for the real robot or simulation |
| `amr_common` | Shared messages and services (`WheelTelemetry`, `HookUp`) |
| `amr_description` | Robot URDF and state publisher |
| `amr_lidars` | Starts one LiDAR driver, chosen by `LIDAR_TYPE` ([details](amr_lidars/README.md)) |
| `amr_simulation` | Gazebo launch files, models and warehouse world |
| `amr_gui` | Operator interface |
| `pi_amr_controller` | Serial link between the Raspberry Pi and the STM32 controller |
| `scan_safety` | Rectangular warning and error zones for laser scans ([details](scan_safety/README.md)) |

### Third-party packages

`cartographer`, `cartographer_ros`, `mecanum_drive_controller` and `sick_scan2` are included in this workspace and keep their own licenses.

## Getting started

Clone the repository into the `src` folder of a ROS 2 workspace, then build from the workspace root:

```bash
mkdir -p ~/amr_ws/src && cd ~/amr_ws
git clone https://github.com/vtd214/amr-navigation.git src/amr-navigation
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

Runtime configuration is read from `/var/amr/config`. Set the LiDAR model in `amr_config.sh`, then launch:

```bash
source /var/amr/config/amr_config.sh
ros2 launch amr_bringup amr_bringup.launch.py
```

LiDAR drivers are not included. Install the one that matches your `LIDAR_TYPE`.

### Launch arguments

| Argument | Default | Description |
| --- | --- | --- |
| `simulation_mode` | `false` | Start Gazebo instead of the robot hardware |
| `run_gazebo_client` | `false` | Not used yet: Gazebo always runs without a window |
| `run_rviz` | `false` | Open RViz (requires `nav2_bringup`) |
| `use_sim_time` | `false` | Use the simulation clock |
| `params_file` | `/var/amr/config/amr_bringup_params.yaml` | Parameter file |

## Current limitations

- `amr_bringup` does not start the motor controller. Launch `pi_amr_controller` separately.
- `amr_app_manager`, `amr_safety`, `mission_handler` and `navigation2` are placeholders with no code yet.

## Related repositories

- [stm32-mecanum-controller](https://github.com/vtd214/stm32-mecanum-controller): motor control firmware
- [TIV-AMR-Status-Display](https://github.com/vtd214/TIV-AMR-Status-Display): ESP32 status display
- [IMU_Calibration_BMI088](https://github.com/vtd214/IMU_Calibration_BMI088): IMU calibration tool
