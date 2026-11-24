# ERA Walker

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

## Code

```
main.py              entry point: walk and cargo
era/
  model/             the world
    arm.py           EraArm: the 7-joint model (elementary transforms), inverse kinematics, change of base
    station.py       Module: the cylinder, its fixtures, the distance of points from it
    payload.py       Payload: the cargo boxes
  control/           control of the free gripper
    trajectory.py    Phase: references that move in time (quintic time scaling)
    controller.py    Controller: resolved-rate control, damped pseudo-inverse, feedforward, joint speed limit
  task/              the job
    walker.py        Walker: step, pick and place (lift, transfer, approach, latch)
    planner.py       Planner: graph of the fixtures, breadth-first search
    mission.py       plan a mission, check it in a headless simulation, play it in Swift
    scenario.py      missions from a JSON file or at random, the route as text
  viz/               visual output
    scene.py         Scene: the Swift window
    plots.py         maps of the route and of the cargo (matplotlib)
meshes/, blender/    3D parts of the arm and the module, and the Blender script that makes them
```

Run the commands from this folder: the modules are imported as `era.model.arm`, `era.task.mission`, ...
