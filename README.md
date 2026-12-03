# ERA Walker

A simulated arm inspired by the European Robotic Arm (ERA) of the International Space Station:
7 joints, symmetric, a gripper at both ends. It walks on a cylindrical module by latching its
free gripper onto a fixture and then using it as its new base, and it moves cargo boxes between
pads. Group project of the course Robot Control Applications (SUPSI, fall 2026).

## Install

```bash
python -m venv .venv
source .venv/bin/activate              # Windows: .venv\Scripts\activate
python -m pip install -r requirements.txt
```

Run every command below from the project folder, with that environment active.

## Run

Two commands, `walk` and `cargo`. `python main.py -h`, `python main.py walk -h` and
`python main.py cargo -h` list the options.

### `walk`: the arm walks from one fixture to another

```bash
python main.py walk                              # 25 fixtures on rings, from the first to the last one
python main.py walk --start 2 --goal 20          # between two chosen fixtures
python main.py walk --start 2 --tip 5 --goal 20  # also where the free gripper is latched at the start
python main.py walk --scattered                  # 6 to 10 fixtures at random, a new case each time
python main.py walk --scattered --seed 5         # the same random case again
python main.py walk --scattered --seed 5 --headless   # plan and check only, no Swift
```

| Option | What it does | Default |
|---|---|---|
| `--start I` | fixture of the base (index) | the first fixture |
| `--goal K` | fixture to reach (index) | the last fixture |
| `--tip J` | fixture of the free gripper at the start (index) | the first one that works, from the next fixture of the path |
| `--scattered` | fixtures at random all around the module instead of on rings | off |
| `--seed N` | seed of the scattered fixtures (with `--scattered`) | random, printed |
| `--headless` | plan the walk and check it in a simulation without Swift | off |

It prints the path (the fixtures the base goes through), the number of steps, the time and the
largest error at the latches, then shows the walk in Swift. If no path exists, it says so.

### `cargo`: the arm moves two or three cargo boxes to their goals

```bash
python main.py cargo --random                  # two or three cargo boxes at random
python main.py cargo --manual mission.json     # cargo positions and goals from a file (below)
```

One of the two options is required. Both print the route and save the maps of the walker and
of the cargo to `results/routing.png`; `cargo` does not open Swift.

### Nauka layout

```bash
python main.py walk --nauka --headless
python main.py cargo --nauka --random
```

`--nauka` uses the four fixture estimates and the full Nauka mesh in `meshes/iss_nauka.glb`.
The planner checks four obstacle boxes for the two solar wings, the airlock and the radiator.
Nauka cargo maps are saved to `results/nauka-routing.png`.

Both layouts check boxes around the arm links against the module hull at each control step.
The first 30 mm of each gripper are excluded from the hull check to allow latching.
Each mission reports minimum hull clearance, manipulability, and joint-limit margin when
limits are configured. The monitor records the initial, final and peak tracking error per phase.

### Experiments

```bash
python -m experiments                     # the four of them, about 40 s, without Swift
python -m experiments gain noise          # some of them: gain, feedforward, damping, noise
```

Each prints a table (simulation vs prediction of the theory) and saves it with its figure in
`results/<name>/`. See `experiments/README.md`.

### The ISS model (only to rebuild `meshes/iss.glb`)

```bash
/Applications/Blender.app/Contents/MacOS/Blender -b --python blender/build_iss_igoal.py -- path/to/model.glb
```

With Blender (not the Python of the project) and the NASA model downloaded; add
`--preview some/folder` at the end to also render two pictures. See the script for the steps.

## The module and the station

`walk` and `cargo` use the plain module: a cylinder 13 m long and 4.2 m wide. In Swift it stands
up, with the Earth below as for Nauka on the real station, so the arm walks downwards from the
first fixtures to the last ones.

Without `--scattered` the module has 25 fixtures, numbered ring by ring: index = 5 * r + k, with
r = 0..4 the ring at s = -6, -3, 0, 3, 6 m (s = -6 at the top) and k = 0..4 the angle -90, -45, 0,
45, 90 deg around it (0 = the side towards the camera). `--scattered` puts 6 to 10 fixtures at
random all around it, at least 1.5 m apart: the first one (the start) in the first 1.5 m, the last
one (the goal) in the last 1.5 m.

The module is on the International Space Station in the place of Nauka (`meshes/iss.glb`, from
the NASA model "International Space Station (ISS) (D) (IGOAL)", made lighter by
`blender/build_iss_igoal.py`, which also takes away Nauka and what was mounted on it): from the
nadir port of Zvezda at the top to Prichal at the bottom, with the rest of the station behind it
and the truss across. The module floats high above the floor of Swift (12 units, 120 m at 1:10),
so the floor is out of sight.

The station is only drawn: the planner and the controller check only the module, so the arm can
pass through the rest of the station, above all near the top (the ring at s = -6 m is 0.5 m from
Zvezda). Avoiding it is the next step (item 35b of TODO.md).

### Manual cargo missions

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
      station.py         Module: the cylinder, its fixtures (on rings or scattered), clearance
      payload.py         Payload: the cargo boxes
    control/             control of the free gripper (course concepts)
      trajectory.py      Phase: references that move in time (quintic time scaling)
      controller.py      Controller: resolved-rate control, damped pseudo-inverse, feedforward
      monitor.py         per-step safety metrics and tracking-error progress
    task/                the job
      walker.py          Walker: step, pick and place (lift, transfer, approach, latch)
      planner.py         Planner: graph of the fixtures, breadth-first search
      mission.py         plan a mission, check it in a headless simulation, play it in Swift
      scenario.py        missions from a JSON file or at random
    viz/                 visual output
      scene.py           Scene: the Swift window
      plots.py           maps of the route and of the cargo (matplotlib)
    sim/                 simulation without Swift, for the experiments
      env.py             Env: q = q + qd * dt (+ noise on the joints), same interface as Swift
      log.py             LoggedController: the controller, plus a log of every step
  experiments/           four comparisons of two strategies (gain, feedforward, damping, noise)
  results/               output of the runs, one folder per experiment
  report/                report, slides and video
  meshes/, blender/      3D parts of the arm, the module and the ISS, and the Blender scripts that make them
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

viz/ draws it (Swift, matplotlib)    sim/ runs it without Swift (experiments)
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
