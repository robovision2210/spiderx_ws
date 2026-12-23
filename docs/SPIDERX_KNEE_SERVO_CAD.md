# Knee Servo: CAD Change

**Status: decided, not drawn, not printed, not tested.** The numbers come from the robot model and
from a public 3D model of the servo. The simulation still uses the old CAD export.

Decision (owner, 2026-12-23): each knee gets its own servo, with the shaft on the knee axis. The
reason is in [SPIDERX_SERVO_BRIDGE.md](SPIDERX_SERVO_BRIDGE.md#the-knee-drive-one-servo-on-each-knee).
Planned servo: ST3215, 12 V (not bought yet).

![Knee servo dimensions](images/knee_servo_dimensions.png)

## What to change

| Part | Change |
|---|---|
| Thigh, lower end | Servo on the **outer** side, body pointing up the thigh. Outer wall stays 6 mm, with a 21 mm hole on the knee axis and 4 case screw holes. Widen the end to about 28 mm |
| Foot | Raised disc on the outer face (3.2 mm high, 19.5 mm wide) with 4 holes for M3 screws in a 9.9 mm square, and a recess for the horn's centre screw. The arm with the spare hole can go |
| Holder | One servo pocket instead of two |
| Servo pockets (hip, thigh) | Drawn 20 x 40.4 mm; the servo is 24.8 x 45.4 mm, plus printing clearance |

Keep these, or the walk must be planned again from the start: the hip, thigh and knee axes, 110 mm
from thigh joint to knee, 104 mm from knee to foot tip.

The drawn thigh already has the horn's 9.9 mm hole square at its upper end.

## Why the outer side

Smallest distance from the servo (1 mm added all round) to other parts:

| Servo side | Walking and turning | All hip and thigh angles inside the soft limits |
|---|---|---|
| Inner | **hits the body** | **hits the body** (front legs) |
| Outer | 36 mm to the body, 40 mm to its own holder, 41 mm to the other legs | 22 mm to the body |

While walking and turning, the outer servo stays 20 mm above the ground.

Not checked: cables, screw heads on other parts, the strength of the printed parts, and distances
between two legs at the ends of their range.

## What follows from it

- **Width:** 187 mm becomes about 258 mm. The Nav2 footprint in `nav2_sim.yaml` must grow with it.
- **Balance:** with estimated masses, the centre of mass stays at least 14.5 mm inside the support
  triangle for a 1.85 kg robot (18.3 mm at 2.84 kg). The walk was accepted with a 15 mm limit, so it
  must be planned again with the real masses. The CAD masses are for steel; set the printed
  material before the export.
- **Order:** change one leg, print it, fit one real servo, then do the other three legs.

## Servo sizes

Measured from `STEP/SO100/STS3215_03a.step` in the public
[SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100) project (Apache-2.0, commit `141aea7`). The
case is 45.4 x 24.8 x 31.8 mm; the shaft is 10.2 mm from one end; the front horn stands 2.8 mm and the
rear horn 1.8 mm out of the case. The seller lists 45.2 x 24.7 x 35 mm. **Measure the real servo
before printing.**
