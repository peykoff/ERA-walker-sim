# era/control: control of the free gripper

The "Think" part of the course (Sense-Think-Act): from the reference and the state of the
arm, compute the joint speeds.

| File | Content |
|---|---|
| `trajectory.py` | `smooth()`: quintic time scaling; `Phase`: a reference that moves in time (lift, approach) |
| `controller.py` | `Controller`: resolved-rate control, damped pseudo-inverse, feedforward, joint speed limit |
| `monitor.py` | minimum hull clearance, manipulability, joint margins, higher waypoints and error progress |

## Control law

```
q_dot = J_dls^+ ( x_dot* + lambda e ) + (I - J^+ J) q_dot0

J_dls^+ = J^T (J J^T + k^2 I)^-1      k^2 > 0 only near a singularity
                                      (manipulability w = sqrt(det(J J^T)) < w_damp)
```

- `q_dot0` (`away_from_limits`): zero in the middle of the range; when a joint is closer than
  `limit_buffer` (30 deg) to a limit, `null_gain * (limit_buffer - distance)` away from it.
  Projected in the null space, it does not move the gripper (the arm has 7 joints, the task 6)

- `e`: position and orientation error of the free gripper (`rtb.p_servo`)
- `x_dot*`: feedforward, the speed of the reference (`Phase`)
- joint speed limit: if a joint is faster than `qd_max`, all joints are slowed by the same
  factor, so the direction of the motion does not change (the course clips every joint)

## The three motions of an action

| Method | Phase | Space |
|---|---|---|
| `follow(phase)` | lift, approach | Cartesian, moving reference + feedforward |
| `follow_joints(goal)` | transfer | joint space, quintic profile + proportional correction |
| `move_to(goal)` | latch | Cartesian, fixed goal, until the error is below the threshold |

## Course concepts used here
resolved-rate control, feedforward, gain and stability, damped pseudo-inverse,
singularities, joint speed limits, redundancy and null space projection.

## Open points
- the loops (`env.step`) are inside the controller; in the course the controller only
  returns the joint speeds and the loop is in the script
- `REVIEW(cleanup)` flags in `trajectory.py` and `controller.py`
