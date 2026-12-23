# spiderx_firmware

Real-hardware layer. **Never included by a simulation launch.**

| File | Status |
|---|---|
| `launch/lidar.launch.py` | RPLidar A1 driver → `/scan` in `lidar_link` (configured; needs the real sensor) |
| `src/`, `include/`: `spiderx_firmware/ServoSystem` | ros2_control servo system with safety limits. **VIRTUAL servos only** |
| `launch/servo_bench.launch.py`, `urdf/`, `config/servo_bench_controllers.yaml` | Bench without robot or simulator, under `/servo_bench` |
| `config/servo_map_virtual.yaml` | Invented calibration for the bench. Never use it on a robot |
| `scripts/servo_gait_report` | Offline: plays the validated gaits into virtual servos |
| `config/actuator_interface_template.yaml` | **TEMPLATE**: 12-joint servo map, all values placeholders |
| `config/imu_template.yaml` | **TEMPLATE**: IMU driver, topic and mount; no `imu_link` in the URDF yet |

This package contains no microcontroller firmware and no physical servo driver yet. See
`docs/SPIDERX_SERVO_BRIDGE.md` and `docs/SPIDERX_HARDWARE_INTERFACE.md`.
