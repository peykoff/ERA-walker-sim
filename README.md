# ERA Walker

A simulated arm inspired by the European Robotic Arm (ERA) of the International Space Station:
7 joints, symmetric, a gripper at both ends. It walks on a cylindrical module by latching its
free gripper onto a fixture and then using it as its new base, and it moves a cargo box between
pads. Group project of the course Robot Control Applications (SUPSI, fall 2026).

![The arm moves the cargo box on the module, in the place of Nauka on the ISS](report/figures/demo.gif)

Cargo mission, seed 1: 4 actions, 50.4 s of simulated time, every latch below 1 mm (video sped
up; full quality in [`report/demo.mp4`](report/demo.mp4)).

| Route of the base and of the box | Gain: lag and stability | Noise: open vs closed loop |
|---|---|---|
| ![routing](results/routing.png) | ![gain](results/gain/gain.png) | ![noise](results/noise/noise.png) |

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

### `walk`: the arm walks from one end of the module to the other

```bash
python main.py walk                     # 6 to 10 fixtures at random, a new case each time
python main.py walk --seed 5            # the same random case again
python main.py walk --seed 5 --headless # plan and check only, no Swift
```

| Option | What it does | Default |
|---|---|---|
| `--seed N` | seed of the random fixtures | random, printed (new seeds until one has a path) |
| `--headless` | plan the walk and check it in a simulation without Swift | off |

The base starts on the first fixture (top end of the module) and walks to the last one (bottom
end); the free gripper starts on the first fixture that works, beginning with the next one on the
path. It prints the path (the fixtures the base goes through), the number of steps, the time and
the largest error at the latches, then shows the walk in Swift. If no path exists, it says so.

### `cargo`: the arm moves a cargo box from a pad to another

```bash
python main.py cargo                     # a new mission each time, its seed printed
python main.py cargo --seed 1            # the same mission again (the one of the report)
python main.py cargo --seed 1 --headless # plan and save the map only, no Swift
```

The seed chooses the pad of the box, its goal pad and the two fixtures where the arm starts. The
fixtures are always the same (the random ones of `CARGO_SEED = 1` in `era/task/scenario.py`) and
the pads are `PADS`. It prints the route, saves the maps of the walker and of the cargo to
`results/routing.png` and then shows the mission in Swift (not with `--headless`); the box is
drawn with `meshes/payload.glb`.

The walk checks boxes around the arm links against the module hull at each control step.
The first 30 mm of each gripper are excluded from the hull check to allow latching.
Each mission reports minimum hull clearance, manipulability, joint-limit margin and how many
higher waypoints it took. The monitor records the initial, final and peak tracking error per phase.

Unsuitable postures: the joints have limits (rolls ±270°, yaws ±150°, pitches ±180°; the elbow
bends one way only, 30° to 160° between the two limbs, so it never gets straight; our
assumption: the real ones of ERA are not public). The inverse kinematics takes its
solution inside them, the null space of the Jacobian moves the joints away from a limit closer
than 30°, a joint out of its limits stops the motion (safe stop), and if no transfer posture is
clear the arm lifts to a waypoint twice as high and tries again.

### Experiments

```bash
python -m experiments                     # both of them, about 25 s, without Swift
python -m experiments gain                # one of them: gain, noise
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

The module has 6 to 10 fixtures at random all around it, at least 1.5 m apart: the first one
(the start) in the first 1.5 m, the last one (the goal) in the last 1.5 m.

The module is on the International Space Station in the place of Nauka (`meshes/iss.glb`, from
the NASA model "International Space Station (ISS) (D) (IGOAL)", made lighter by
`blender/build_iss_igoal.py`, which also takes away Nauka and what was mounted on it): from the
nadir port of Zvezda at the top to Prichal at the bottom, with the rest of the station behind it
and the truss across. The module floats high above the floor of Swift (12 units, 120 m at 1:10),
so the floor is out of sight.

The station is only drawn: the planner and the controller check only the module, so the arm can
pass through the rest of the station, above all near the top (s = -6 m is 0.5 m from
Zvezda). Avoiding it is one of the next steps (see below).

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
      station.py         Module: the cylinder, its random fixtures, clearance
      payload.py         Payload: the cargo box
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
  experiments/           two comparisons of two strategies (gain, noise)
  results/               output of the runs, one folder per experiment
  report/                report, slides and video
  meshes/, blender/      3D parts of the arm, the module and the ISS, and the Blender scripts that make them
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

## Next steps

- **More cargo boxes at once**: the code moves one box; more boxes need the position of every box
  in the state of the planner and a check of the arm against every parked box.
- **The real Nauka**: the walk and the cargo on the shape of Nauka and its real fixtures, instead
  of a plain cylinder with fixtures at random.
- **Collisions with the whole station**: today only the module is checked; the rest of the ISS is
  only drawn (simplified shapes from `meshes/iss.glb` in the clearance checks, the graph and the
  transfer check).
- **Beyond kinematics**: masses and inertia of the arm and of the box, motor torques, flexible
  limbs, and the real joint limits of ERA instead of our assumption.
- **A planner with costs**: Dijkstra or A* on the time of each action instead of the fewest
  actions of the BFS.

## Conventions

- Run every command from this folder: the imports are absolute (`from era.model.arm import EraArm`).
- Lengths: real meters in the interface (command line, JSON, printed results), Swift units
  inside the code (real meters * `SCALE`, with `SCALE = 0.1`).
- Code written with AI that is not a topic of the course is marked
  `# region AI-generated, outside the course: <what>` ... `# endregion` (whole files: scene,
  walker, monitor, trajectory, log, payload, `main.py`, Blender scripts; parts of `arm.py`,
  `station.py`, `controller.py`). The routing (planner, missions, scenario, maps) is outside the
  course too, but it was written by Artem, so it is not marked. List them with
  `grep -rn "region AI-generated" --include=*.py .`
- Branches: `main` = v1 (first version, with experiments and report), `first-version` = v2
  (this code), `cleanup` = restructure of v2.
