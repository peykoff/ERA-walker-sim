# era/task: the job

Walking on the module and moving the cargo box, on top of the control.

| File | Content |
|---|---|
| `walker.py` | `Walker`: the actions step, pick and place, the clearance checks during the motion |
| `planner.py` | `Planner`: which fixtures and pads can be reached from every fixture; `bfs()`; `State` |
| `mission.py` | `plan_mission()`: plan and check a mission; `play_mission()`: play it in Swift |
| `scenario.py` | cargo missions at random (the seed chooses the box and its goal), the route written as text |

## One action

Step, pick and place are the same motion of the free gripper (`Walker.reach`):

```
1. lift       0.5 m up along the normal of the fixture        (Cartesian)
2. transfer   to the posture above the target, chosen with
              inverse kinematics: clear of the module, small
              joint motion                                     (joint space)
3. approach   0.5 m down onto the target                       (Cartesian)
4. latch      until the error is below 1 mm
then  step:  change of base   |   pick: the box follows the gripper   |   place: release
```

At every control step `observe()` moves the held box, records the smallest clearance and
stops the motion if the arm touches the module or the parked box.

One cargo box: the box to pick is not an obstacle during the pick, the carried box is checked
against the module (it may touch the pad within the latch tolerance when it is placed), and
the parked box is an obstacle for the arm during the steps.

## A mission

```
State = (base fixture, free gripper, pad of the box or HELD)
plan_mission:
    route = BFS on the states (step, pick, place)
    play the route in a headless simulation
    an action fails  -> block it, search again
    all actions ok   -> return the route
play_mission: the same route in Swift
```

The arm cannot walk while it holds a box (it needs both grippers): a long transport is a
relay (place it on a pad in between, step, pick it again), found by the BFS.

## Open points
- `latch_threshold` is used for three things (latch accuracy, contact tolerance, check of
  the place)
- every candidate route is simulated: planning is slow (about 50 s for the README example)
