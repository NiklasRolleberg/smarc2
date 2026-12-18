# fake_lolo

A fake lolo AUV for simple CI tests.

## Launch

```bash
ros2 launch fake_lolo fake_lolo_launch.py mode:=sim
ros2 launch fake_lolo fake_lolo_launch.py mode:=hardware robot_name:=lolo
```

| Argument | Default | Meaning |
|---|---|---|
| `mode` | `sim` | `sim`: publish the ROS messages the drivers would publish, so no drivers are needed. `hardware`: act as the physical devices so the real drivers can run against it (UDP/TCP, or raw `String` topics for serial sensors). |
| `robot_name` | `lolo` | Namespace, and prefix of the frame ids (`lolo/odom`, `lolo/base_link`). |
| `use_sim_time` | `false` | Use `/clock`. |

Every parameter has a default in the code; there is no parameter file. Override single values with `--ros-args -p <name>:=<value>`.

## Sensors and actuators

✅ works · ⚠️ placeholder (runs, but the data is not real yet) · — not available

| Name | `sim` | `hardware` |
|---|---|---|
| actuators | ✅ Reads the `hardware/*` setpoints, publishes `Float32` feedback on every `*_FB` topic | ⚠️ Talks only to `lolo_interface`, over UDP: setpoints in, feedback out (lolo_interface does the ROS side). Protocol not implemented |
| ins | ✅ Same topics and TF as the INS driver plus lolo_dr's `ins_map_odom_initializer` and `ins_2_odom_complete` (see below) | ⚠️ UDP to the INS driver, protocol not implemented |
| mbes | ✅ `PointCloud2`: a straight line of points across track at the altitude | ⚠️ TCP server for the MBES driver, protocol not implemented |
| gps | ✅ `NavSatFix`; no fix deeper than 0.3 m | ⚠️ Placeholder `String` on `GPS_RAW_TOPIC` |
| ctd | ✅ `smarc_msgs/CTD`, depth only | ⚠️ Placeholder `String` on `CTD_RAW_TOPIC` |
| svs, turbidity, fluorescence | — | ⚠️ Placeholder `String` on their `*_RAW_TOPIC` |
| do | — | ⚠️ Placeholder `String` on `DO_RAW_TOPIC`, sent in reply to each `DO_RAW_REQUEST_TOPIC` message |

The default ports for HARDWARE mode are made up.

**SIM INS outputs:**
- `sensor_msgs/Imu` on `standard/imu`.
- `nav_msgs/Odometry` on `smarc/odom`.
- `smarc/latlon`, `smarc/depth`, `smarc/heading`, `smarc/course` and `smarc/speed`.
- TF `utm_<zone>_<band>` → `utm` → `<robot_name>/odom` → `<robot_name>/base_link`. The first two transforms are static, with odom placed where the vehicle starts.

## Vehicle model

Deliberately simple: good enough to drive, not accurate.

- **Thrusters:** 800 RPM on both horizontal thrusters = 1 m/s. Different RPM on the two thrusters turns the vehicle.
- **Rudder:** positive turns the vehicle to starboard.
- **Elevator:** positive pitches the nose up.
- **Not yet checked:** the elevon and vertical thruster signs.
- **Pitch and roll:** limited to ±30°, and they drift back to level within a minute.
- **Buoyancy:** the vehicle rises 2 m per minute when nothing pushes it down.
- **Seafloor:** flat, at 50 m.

The world frame is ENU and the body frame is FLU (REP 103).

## Adding a sensor or actuator

Write `components/sim/sim_<name>.py` and/or `components/hardware/hardware_<name>.py` with a subclass of `Component`, then add it to `SIM` / `HARDWARE` in `main.py`. The vehicle state is in `simulator.py` (`get_*` / `set_*`).
