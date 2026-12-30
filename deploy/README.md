# Machine-specific files

These files live outside the ROS packages on the PC and on the Raspberry Pi. Copy them back after a reinstall.

| File here | Goes to | Used for |
| --- | --- | --- |
| `maps/tiv_room2.*` | PC `~/maps/` | Room map, default of `tiv_navigation2` |
| `maps/tiv_room.*`, `tiv_room4.*`, `tiv_room5.*` | PC `~/maps/` | Other maps, not in use (`tiv_room4` has doubled walls) |
| `cyclonedds/env.sh` | PC and Pi `~/tiv_ws/cyclonedds/` | Source after `install/setup.bash` on both machines |
| `cyclonedds/pc/cyclonedds.xml` | PC `~/tiv_ws/cyclonedds/` | CycloneDDS over Wi-Fi, interface `wlp0s20f3` |
| `cyclonedds/pi/cyclonedds.xml` | Pi `~/tiv_ws/cyclonedds/` | CycloneDDS over Wi-Fi, interface `wlan0` |
| `pi/pi_amr_controller_byid.yaml` | Pi `~/tiv_ws/validation/` | `controller_params:=` of `tiv_bringup`, fixed USB port name |

The network interface name and the USB id belong to these machines. Change them on other hardware.
