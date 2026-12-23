# SpiderX Servo Bridge (M10 preparation)

**Status: works with VIRTUAL servos only. No physical servo driver exists, no device is opened, and
nothing here has run on hardware.**

The bridge is the part between the walking software and the leg servos. The controllers see the
same interfaces as in Gazebo (12 position commands; position and velocity states), so a real robot
needs a driver for its servo bus and a measured calibration, **if every servo turns its joint
directly**. In SpiderX's CAD model the knee servos do not (next section).

```
leg_trajectory_controller ──► ServoSystem ──► ServoBridge ──► ServoBus ──► servos
 (unchanged)                  ros2_control    limits, faults   5 functions  VIRTUAL today
```

## The knee drive is open

The bridge converts each joint on its own: servo angle = zero offset ± joint angle. That fits the
hip and thigh joints, whose servo shafts lie on the joint axis. It does **not** fit the knee as drawn
in the CAD model. In all four legs:

- each `*_holder_1` holds two servos; the upper shaft is on the thigh axis, the lower one is 113 mm
  from the knee (`*_foot_joint`);
- the foot has a second hole 30 mm from the knee, which looks made for a rod;
- the model contains no rod or lower horn, and Gazebo drives the knee joint directly.

**Owner decision (2026-12-23): no servo at the knee.** The CAD model is unchanged. For the knees of a
real SpiderX, two things are missing: the rod from the lower servo to the foot, and its conversion
in the bridge. With a rod, the servo's angle also depends on the thigh angle, and the relation is
not linear. The simulation is not affected.

## Files

All files are in `src/spiderx_firmware`.

| Part | File |
|---|---|
| ros2_control plugin `spiderx_firmware/ServoSystem` | `src/servo_system.cpp` |
| Safety core, no ROS dependency | `src/servo_bridge.cpp` |
| Driver interface | `include/spiderx_firmware/servo_bus.hpp` |
| Virtual servos: delay, top speed, resolution; **no load** | `src/virtual_servo_bus.cpp` |
| Calibration layout / virtual example | `config/actuator_interface_template.yaml` / `config/servo_map_virtual.yaml` |

## What the bridge does

| Situation | Behaviour |
|---|---|
| A calibration value is still null, or `controller_type` has no driver | Refuses to start and names the value |
| Activation | Holds the measured posture; the target is sent before the torque is switched on |
| Start reading more than 0.10 rad outside a soft limit | Refuses to switch the torque on |
| Command outside a soft limit (`spiderx_legs.yaml`) | Cut at the limit and counted |
| Command faster than `max_joint_velocity_rad_s` (0.5 rad/s) | Target slowed to that speed and counted |
| Control loop stalls | One step never covers more than 50 ms of motion |
| Fault: 3 failed reads or writes in a row, a command that is not a number, an implausible reading, or a joint more than 0.15 rad off its target for 0.25 s | Torque off; stays off until the hardware is activated again |
| The torque-off order itself fails | Reports "cut the servo power" |
| Hardware activated again after a fault | Holds. The old motion does **not** resume; the trajectory controller must be stopped and started first |

The last row is needed because ros2_control (Humble) leaves the trajectory controller running when
the hardware faults. Without it the joint carried on with the old trajectory (checked by switching
the rule off: the test then failed).

## What it does not protect against

- **Falling.** Torque off lets a standing robot drop. Do the first tests with the robot on a stand.
- **A wrong `direction_sign` or `zero_offset_rad`.** Commands and readings use the same values, so
  they agree with each other even when both are wrong. Only a start reading far outside the limits
  is noticed. Measure these values by hand.
- **A rod-driven knee.** The bridge would command wrong knee angles (see above). Do not build the
  leg as the CAD draws it today.
- **Weak servos.** Torque, load, heat, supply voltage and gear play are not modelled.
- **Loss of the computer or the cable.** The servos then do whatever their own firmware does. A
  physical emergency stop that cuts the servo power is required.

The limits in the table are design values, not tuned on a robot.

## Try it (no robot, no simulator)

```bash
ros2 launch spiderx_firmware servo_bench.launch.py                            # holds still
ros2 topic echo --once /servo_bench/joint_states
ros2 launch spiderx_firmware servo_bench.launch.py virtual_fail_after_s:=8.0  # fault test
ros2 run spiderx_firmware servo_gait_report                                   # offline, 1-2 min
```

The bench runs under `/servo_bench`. Its joint states are virtual and must never appear on
`/joint_states`.

## How good must the servos be?

`servo_gait_report` plays all 12 validated gait cycles (3 walking and 3 turning levels, both
directions) through the bridge into virtual servos. The walking monitor stops the robot when a
joint is 0.05 rad off.

| Assumed servo | Largest lag | Within 0.05 rad |
|---|---|---|
| Response time constant 0.05 s, 5 rad/s, 4096 steps per turn | 0.011 rad | yes |
| 1024 steps per turn | 0.013 rad | yes |
| Response 0.10 s | 0.022 rad | yes |
| Response 0.15 s | 0.033 rad | yes |
| Response 0.20 s | 0.043 rad | yes, barely |
| Response 0.30 s | 0.063 rad | **no** |
| Top speed 0.30 rad/s | 0.011 rad | yes |
| Top speed 0.20 rad/s | 0.021 rad | yes, but slower than the fastest joint motion |

No command was cut or slowed in any row ([evidence](evidence/m10/README.md)). So look for a servo that reports its position and responds
in about 0.15 s or less. **Torque is not covered:** it needs the weighed robot and the datasheet.

## Steps to the real robot

1. **Name the parts:** servo model, controller board and bus, onboard computer. Draw the missing
   knee rod and add its conversion to the bridge ([above](#the-knee-drive-is-open)).
2. **Write the driver:** one class implementing `ServoBus` (open, close, torque, read, write), and
   its `controller_type` in `servo_system.cpp`. Keep it behind its own gate that is `False` in every
   pushed build, like the simulation gates.
3. **Calibrate:** copy `actuator_interface_template.yaml` and measure `servo_id`, `direction_sign`
   and `zero_offset_rad` joint by joint. Do not copy the virtual map; its values are invented.
4. **First power:** one servo on the table, then the robot on a stand, with the safety list in
   [SPIDERX_HARDWARE_INTERFACE.md](SPIDERX_HARDWARE_INTERFACE.md) (current limit, physical
   emergency stop, one joint at a time).
5. **Only then** connect the bridge to `real_robot.launch.py`, which does not use it today.
