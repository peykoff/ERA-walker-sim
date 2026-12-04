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
- Joint limits `qlim` (`LOWER_LIMITS`, `UPPER_LIMITS`): rolls ±270°, yaws ±150°, pitches
  ±180°, elbow 20° to 150° (30° to 160° between the two limbs: it bends one way only and never
  gets straight), our assumption. `elbow_up(q)` turns a posture with the elbow bent the other
  way into the same pose of the gripper with the elbow positive (rolls + 180°, the other joints
  with the opposite sign). The same for both halves and symmetric about 0, so they still hold after
  `swap_base`. `within_limits(q)`; `closest_within_limits(q, reference)` turns the joints by
  whole turns to put them inside the limits, as close as possible to `reference`.
- `posture()`: numerical inverse kinematics (Levenberg-Marquardt), solution taken inside the
  joint limits. The arm is redundant (7 joints for a 6D pose): different seeds give different
  solutions.

## The module

- Cylinder 13 m long, radius 2.1 m: along x in its own frame, "top" = +z.
- `Module.frame` places that frame in Swift: the axis points down (the Earth is below, as for
  Nauka), so s = -6 is at the top. `local()` takes points back to the frame of the module.
- A fixture is written `(s, angle)`: s meters along the axis, angle degrees around it
  (0 = top of the module frame). Its frame has z pointing out of the module.
- `fixtures(seed)`: 6 to 10 fixtures at random all around, at least 1.5 m apart (the same seed
  gives the same fixtures).
- `clearance()`: signed distance, positive outside, negative inside. `above()`: height of a
  point above the side of the module.

## Scale

Swift shows nothing at full size, so everything is drawn at 1:10 (`SCALE = 0.1`). Inside
the code lengths are in Swift units; divide by `SCALE` for real meters. The center of the
module is 12 units above the floor of Swift (`Module.frame`), so the floor is out of sight.

## Course concepts used here
forward kinematics with elementary transforms, Jacobian (from the toolbox), numerical
inverse kinematics, redundancy.

## Open points
- the joint limits are an assumption, not the values of the real ERA
- the distance from the module uses boxes around the parts of the arm; the distance from the
  parked cargo uses points on the axis of the arm minus `link_radius` (0.66 m, the farthest
  corner of a box from the axis), so it is on the safe side
