# ERA Walker

A simulated arm inspired by the European Robotic Arm (ERA) of the International Space Station:
7 joints, symmetric, a gripper at both ends. It walks on a cylindrical module by latching its
free gripper onto a fixture and then using it as its new base, and it moves cargo boxes between
pads. Group project of the course Robot Control Applications (SUPSI, fall 2026).

Install with `python -m pip install -r requirements.txt`.

## Run

```powershell
python main.py walk                       # walk from fixture 2 to fixture 20, then show it in Swift
python main.py walk --start 2 --goal 20 --headless
python main.py cargo --random             # two or three random cargo boxes
python main.py cargo --manual mission.json
```

`walk` options: `--start` and `--goal` are fixture indices (0-24, see below), `--tip` is the
fixture of the free gripper at the start (by default the first fixture of the path),
`--headless` plans and checks the walk without opening Swift.

Fixtures are numbered ring by ring: index = 5 * r + k, with r = 0..4 the ring at
s = -6, -3, 0, 3, 6 m and k = 0..4 the angle -90, -45, 0, 45, 90 deg (0 = top of the module).
The defaults are fixture 2 (s = -6 m, top) and fixture 20 (s = 6 m, -90 deg).

Both `cargo` modes save the walker and cargo maps to `results/routing.png`.
Save the example below as `mission.json` in the project directory for manual mode.
`cargo` holds two or three `[start, goal]` pairs. Each point is `[s, angle]` in meters and degrees.
`start` sets the two starting sockets. You can also supply `sockets` and `pads` as coordinate lists.
Cargo starts and goals are added to the pads automatically.

```json
{
  "start": [[3, -90], [3, 0]],
  "cargo": [
    [[5.5, -45], [3.5, -45]],
    [[-3, 45], [0.5, -45]],
    [[-2.5, -45], [-6, -45]]
  ]
}
```

## Project structure

Files marked *(placeholder)* are only a **base structure**: they hold a short description of
what they will contain and are not implemented yet. Names and contents can still change.
Every folder has a `README.md` with more details.

```
ERA-walker-sim/
  main.py                entry point: walk and cargo
  era/                   the library (imported, never run directly)
    model/               the world
      arm.py             EraArm: kinematic chain, inverse kinematics, change of base, SCALE
      station.py         Module: the cylinder, its fixtures, clearance
      payload.py         Payload: the cargo boxes
    control/             control of the free gripper (course concepts)
      trajectory.py      Phase: references that move in time (quintic time scaling)
      controller.py      Controller: resolved-rate control, damped pseudo-inverse, feedforward
      monitor.py         (placeholder) safety monitor: manipulability, joint limits, clearance
    task/                the job
      walker.py          Walker: step, pick and place (lift, transfer, approach, latch)
      planner.py         Planner: graph of the fixtures, breadth-first search
      mission.py         plan a mission, check it in a headless simulation, play it in Swift
      scenario.py        missions from a JSON file or at random
    viz/                 visual output
      scene.py           Scene: the Swift window
      plots.py           maps of the route and of the cargo (matplotlib)
    sim/                 (placeholder) simulation without Swift, for the experiments
      env.py             (placeholder) environment: q = q + qd * dt
      log.py             (placeholder) time series of a run
  experiments/           (placeholder) comparisons of two strategies, E1-E9
  results/               output of the runs, one folder per experiment
  report/                report, slides and video
  meshes/, blender/      3D parts of the arm and the module, and the Blender script that makes them
  WORKLOG.md             what was done on the code, why, and what is open
  TODO.md                list of the tasks of the project
```

## How it works

```
main.py walk / cargo
   |
   v
task/mission ---- plan:  task/planner (graph of the fixtures, breadth-first search)
   |              check: plays the route in a headless simulation, blocks the failing steps
   v
task/walker ----- every action: lift -> transfer -> approach -> latch
   |
   v
control/ -------- trajectory (moving reference) -> controller (q_dot = J^+ (x_dot* + lambda e))
   |
   v
model/ ---------- arm (kinematics), station (module, clearance), payload

viz/ draws it (Swift, matplotlib)    sim/ will run it without Swift (experiments)
```

In the terms of the course (Sense-Think-Act): `control/` is the "Think" part, it turns the
reference and the state of the arm into joint speeds; `model/` is the robot and its world;
`main.py`, `experiments/` and `viz/` run the simulation and show the results.

## Conventions

- Run every command from this folder: the imports are absolute (`from era.model.arm import EraArm`).
- Lengths: real meters in the interface (command line, JSON, printed results), Swift units
  inside the code (real meters * `SCALE`, with `SCALE = 0.1`).
- `# REVIEW(cleanup):` marks code to check again: `grep -rn "REVIEW(cleanup)" .`
- `WORKLOG.md` is updated at every working session.
- Branches: `main` = v1 (first version, with experiments and report), `first-version` = v2
  (this code), `cleanup` = restructure of v2.
