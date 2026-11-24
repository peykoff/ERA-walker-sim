# era/model: the world

What exists and how it is made: the arm, the module of the station and the cargo boxes.
No control here, only geometry and kinematics.

| File | Content |
|---|---|
| `arm.py` | `EraArm`: the kinematic chain (elementary transforms), inverse kinematics, change of base, points along the arm; `SCALE`; `mesh()` for the 3D parts |
| `station.py` | `Module`: the cylinder, the frames of its fixtures, the signed distance of points from it; `grasp()` |
| `payload.py` | `Payload`: a cargo box, where the gripper holds it, its points for the clearance |

## The arm

7 joints, symmetric, a gripper at both ends (lengths in real meters):

```
base = fixture
  tz(a=0.3)  J0 Rz roll   -+
  tz(b=0.5)  J1 Ry yaw     | wrist 1
  tz(c=0.5)  J2 Rx pitch  -+
  tz(L=4.3)  J3 Rx elbow      limb 1 / limb 2
  tz(L=4.3)  J4 Rx pitch  -+
  tz(c)      J5 Ry yaw     | wrist 2 (mirror of wrist 1)
  tz(b)      J6 Rz roll   -+
  tz(a)      tip = free gripper            total length 2(a+b+c+L) = 11.2 m
```

- `wrist = a + b`: from the face of a gripper to its yaw joint. `span = 2c + 2L = 9.6 m`: the
  longest distance between the two yaw joints (used for the reachability test).
- Change of base (`swap_base`): the gripper that has just latched becomes the base. The arm
  is the same read from both ends, so only the joints are read backwards:
  `q_new = [q6, -q5, q4, q3, q2, -q1, q0]` (only the yaws change sign).
- `posture()`: numerical inverse kinematics (Levenberg-Marquardt), no joint limits. The arm
  is redundant (7 joints for a 6D pose): different seeds give different solutions.

## The module

- Cylinder along x, 13 m long, radius 2.1 m.
- A fixture is written `(s, angle)`: s meters along the axis, angle degrees around it
  (0 = top). Its frame has z pointing out of the module.
- 25 fixtures: rings at s = -6, -3, 0, 3, 6 m, angles -90, -45, 0, 45, 90 deg.
- `clearance()`: signed distance, positive outside, negative inside.

## Scale

Swift shows nothing at full size, so everything is drawn at 1:10 (`SCALE = 0.1`). Inside
the code lengths are in Swift units; divide by `SCALE` for real meters. `Module.height`
(0.6) is where the module is placed in the scene, already in Swift units.

## Course concepts used here
forward kinematics with elementary transforms, Jacobian (from the toolbox), numerical
inverse kinematics, redundancy.

## Open points
- no joint limits in the model (`qlim`, section C of TODO.md)
- the clearance uses points on the axis of the arm: the thickness of the links is ignored
- `REVIEW(cleanup)` flags in `station.py`
