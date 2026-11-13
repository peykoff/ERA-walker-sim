# ERA walker

A simulated arm inspired by the European Robotic Arm (ERA, on the ISS module Nauka): 7 joints,
symmetric, a gripper at both ends. It walks on a cylindrical module by latching its free
gripper onto a fixture and then using that gripper as its new base. It can also move a
payload along the module, relaying it between fixtures. Seven experiments analyse the
controller, and the report and the summary are in `report/`.

Group project for the course Robot Control Applications (SUPSI, fall 2026).

## Run

Python 3.12 with the course environment, or:

```bash
pip install -r requirements.txt
```

```bash
python main.py                            # walk only, figures in results/
python main.py --carry --out results/carry   # payload relay demo
python main.py --carry --swift            # same, replayed in the browser (20x real time)
python main.py --carry --swift --iss      # same, with the module in its place on the space station
python main.py --carry --swift --simple   # replay with plain cylinders instead of the 3D models
python main.py --route "2,90 4,45 5,0"    # your own walk
python experiments.py                     # the 7 experiments of the report (about 5 minutes)
python experiments.py gain drift          # only some of them
```

A fixture is written `s,phi`: meters along the module axis, degrees around it.
The route is a list of actions:

| Token | Action |
|---|---|
| `s,phi` | step: latch the free gripper on that fixture and swap base |
| `pick` | take the payload with the free gripper |
| `place:s,phi` | put the payload on that fixture and release it |

`--payload "s,phi"` puts a payload on a fixture at the start, `--start "s,phi s,phi"` sets the
fixtures of the base and of the free gripper. `--carry` is a shortcut for
`--payload=-2.5,45 --route "pick place:0.5,45 -1,90 pick place:3.5,45 2,90 pick place:5.5,0"`.
A value that starts with `-` must be written with `=` (`--payload=-2.5,45`, `--start="-4,90 -1,90"`),
otherwise it is read as an option.

Other options: `--gain`, `--no-feedforward`, `--damping`, `--qd-limit`, `--noise`, `--dt`,
`--speedup`, `--simple`, `--iss`, `--show`, `--out`.

## Code

| File | Content |
|---|---|
| `era/arm.py` | `EraArm`: the model (elementary transforms), Jacobian in the world frame, `swap()` of base and tip, points along the arm, `link_frames()` (the frame of each of the 8 bodies) |
| `era/station.py` | `Station`: the cylinder, the fixture frames, the distance of a point from the module |
| `era/controller.py` | `PoseController`: closed-loop resolved-rate control of position and orientation, feedforward, damped pseudo-inverse, joint speed limit |
| `era/payload.py` | `Payload`: the box, where the gripper holds it, its pose while it is held |
| `era/walker.py` | `Walker`: `start()`, `step_to()`, `pick()`, `place()`, `run(mission)`, the motions `line()` and `joint_move()`; `WalkConfig` (speeds, noise, latch); `WalkLog` |
| `era/plotting.py` | `WalkPlotter`: the scene and the time plots |
| `era/viewer.py` | `SwiftWalkReplay`: the replay in Swift, with the 3D models of `meshes/` or with plain cylinders |
| `experiments.py` | `ExperimentSuite`: one method per experiment, prints a table, saves figures and `summary.txt` in `results/experiments/` |
| `blender/build_meshes.py` | Blender script that models the arm, the module, the fixture and the payload and exports them to `meshes/` |
| `blender/build_iss.py` | Blender script that converts a 3D model of the ISS into `meshes/iss.glb`, at real size and in the frame of our module |
| `report/` | `report.typ` (report), `summary.typ` (two-page summary), and their PDFs |

## How an action works

Step, pick and place are the same motion of the free gripper towards a pose:

1. **Lift**: straight line of 0.5 m along the normal of the fixture at 3 cm/s (Cartesian,
   closed loop).
2. **Transfer**: straight line in joint space to the posture above the target, the fastest
   joint at 0.04 rad/s. Several inverse-kinematics solutions are computed on the target; we
   keep those whose path stays 0.3 m clear of the module (payload included when it is carried)
   and that are far from a singularity, and take the one that moves the joints the least.
3. **Approach**: straight line onto the target at 3 cm/s (Cartesian, closed loop), 3 s hold.
4. Then, depending on the action:
   - **step**: the latched gripper becomes the base. The joints are read in reverse order and
     the three pitch joints change sign.
   - **pick**: the payload is attached to the gripper.
   - **place**: the payload is released on the fixture.

All references move at constant speed. The arm cannot walk while it holds the payload (it
needs both grippers to walk), so a long transport is a relay: pick, place further on, step,
pick again.

The simulation keeps what is true apart from what the controller knows: `WalkConfig` can add
noise on the joint speeds (`joint_noise_std`) and on the encoders (`sensor_noise_std`), and
choose whether the latch pulls the gripper exactly onto the fixture (`latch_aligns`). The
controller always takes its new base from the map of the station.

## Results

| | Walk (5 steps) | Payload relay (8 actions) |
|---|---|---|
| Final error of every action | 0.001 mm, 0.000° | 0.001 mm, 0.000° |
| Tracking error during the motion | below 0.8 mm | below 0.9 mm |
| Minimum clearance arm - module | 0.33 m | 0.35 m |
| Max cond(J) in the Cartesian phases | 27 | 27 |
| Fastest joint / speed limit | 0.8 | 0.8 |
| Total time | 8.0 min | 9.0 min |
| Payload displacement | - | 8.2 m |

## Experiments

`python experiments.py` runs them all; the numbers are in `results/experiments/summary.txt`
and discussed in the report.

| # | Name | What it shows |
|---|---|---|
| 1 | `gain` | the lag is v/λ without feedforward (within 2 %); the loop diverges for λ·dt > 2 |
| 2 | `feedforward` | without feedforward a step latches with 1.27 mm of error (the 3 s hold is too short), with it 0.000 mm |
| 3 | `damping` | stretching the arm: pinv asks 4747 rad/s at the elbow singularity, damping bounds the speeds; the joint limit fails first |
| 4 | `noise` | noisy joints: closed loop 3.0 mm RMS (predicted 3.1), open loop tens of mm, growing like √t |
| 5 | `drift` | over 16 steps the error grows like N^0.69 only if the latch does not align the gripper on the fixture |
| 6 | `reach` | map of the fixtures the free gripper can hold from one base: good up to 8.5 m along the module |
| 7 | `transfer` | a Cartesian straight-line transfer is 22 % shorter but 75 % slower and passes 7 cm from the module |

## Report

```bash
brew install typst                                # once
typst compile --root . report/report.typ          # -> report/report.pdf
typst compile --root . report/summary.typ         # -> report/summary.pdf
```

Run from this folder: the report reads the figures from `results/`. The names of the group
members and the contributions table are still to fill in (in red in the PDFs).

### Course concepts

Used: forward kinematics with elementary transforms, geometric Jacobian, closed-loop
resolved-rate control, feedforward, gain and lag v/λ, discrete-time stability λ·dt < 2,
pseudo-inverse and damped pseudo-inverse, singularities and condition number, joint speed
limit, open vs closed loop with noisy joints, numerical inverse kinematics (Levenberg-Marquardt),
redundancy (choice among inverse-kinematics solutions), Swift.

Not used: the null-space secondary task (a first version had it, it changed nothing useful and
was removed), position-only control (latching needs the orientation).

Outside the course, because the problem needs them: the orientation error (6D task), the base
swap, the clearance from the module and the choice of the transfer posture, the noise and latch
models of experiments 4-5, `SE3.interp` for the Cartesian transfer of experiment 7. The Blender
models and the ISS are visualization only.

## Swift replay

The scene is drawn small: at full size (13 m module) the Swift camera shows only an empty
gray view. The side panel shows time, action, phase, error and clearance (from our module).
There are two layouts (`Scene` in `era/viewer.py`):

- **Module alone** (default): 1:10, 0.75 m above the floor, camera on the +y side of the
  module, where the default routes go.
- **On the station** (`--iss`): 1:40, with the ISS around the module. See below.

### 3D models

The arm, the module, the fixtures and the payload are modelled in Blender and loaded in Swift
as `.glb` files (`sg.Mesh`). This is only for the look: the kinematics and the control do not
use the meshes.

- `blender/build_meshes.py` builds everything from the same dimensions as `era/arm.py` and
  `era/station.py`. If you change a dimension there, change it in the script too and rebuild.
- `meshes/` has one file per part: `gripper`, `wrist_roll`, `wrist_yaw`, `limb`, `module`,
  `fixture`, `payload`. The arm has 8 bodies and is symmetric, so 4 parts are enough: the
  second half reuses them turned around.
- `blender/era_arm.blend` is the same model assembled in a bent pose, to open and render in
  Blender.

Rebuild the meshes (tested with Blender 5.3, no window opens):

```bash
/Applications/Blender.app/Contents/MacOS/Blender -b --python blender/build_meshes.py
```

Add `-- --preview some_folder` to also render three preview pictures.

Each mesh is placed on the frame of its body, given by `EraArm.link_frames(q, base)`. After a
base swap the frames of the bodies are turned by half a turn around their axis (the swap is a
rotation around x, the model is symmetric around y), so the viewer turns the parts back and
the drawing does not jump.

It is a stylised model with the ERA layout (two limbs side by side, three joints at each
wrist, gold foil, white covers), not a copy of the real arm. Swift shows the shapes and the
materials with its own lights, so it does not look like a Blender render.
If `meshes/` is missing, or with `--simple`, the replay uses plain cylinders.

### The module on the ISS (`--iss`)

`meshes/iss.glb` is a 3D model of the station, shown behind our module. It is only a
backdrop: the walker and the controller do not know that it is there.

- **Where the module is.** The real ERA lives on Nauka, which is docked to the port of Zvezda
  that looks at the Earth. The ISS model is from 2019, before Nauka: that port is still taken
  by the small module Pirs. The script removes Pirs (it was removed in orbit in 2021 for the
  same reason) and our module goes in its place, hanging towards the Earth as Nauka does.
- **Proportions.** The model comes in its own units. The scale is taken from the truss
  (108.5 m from tip to tip = 3.0 units). With it Zarya comes out 12.8 m long and 4.1 m wide
  (real: 12.6 m and 4.1 m); the other modules agree within about 5 %. Our module (13 m long,
  4.2 m wide) and the arm (11.2 m) are drawn at the same scale: Nauka is 13 m long and 4.25 m
  wide, ERA is 11.3 m long.
- **Docking collar.** A cylinder of 0.6 m joins the port and our module. Without it the wide
  end of our module would enter the hull of Zvezda.
- **Distance from the station.** Checked after the fact on the default missions (points along
  the arm every 0.25 m against the vertices of the model, so the numbers are approximate):
  the arm stays 2.3 m from the station in the walk and 1.0 m in the payload relay (first
  pick, near Zvezda). A different route can hit the station: nothing prevents it.
- **Axes.** In this view the module x axis points to the Earth (down on the screen), `phi = 90`
  is the aft side and `phi = 0` the starboard side.
- The scene is drawn 12 m above the floor of Swift. The Swift camera does not draw what is
  farther than 10 m, so the floor disappears and the station floats. The background stays
  gray: Swift has no option for it.

The source model (`ISS_stationary.usdz`, 250 000 triangles) is not in this folder. To rebuild
`meshes/iss.glb` (18 MB):

```bash
/Applications/Blender.app/Contents/MacOS/Blender -b --python blender/build_iss.py -- path/to/ISS_stationary.usdz
```

If `meshes/iss.glb` is missing, `--iss` shows the module alone.

## Assumptions and limits

- Dimensions and speed limits are approximate (total length 11.2 m, limbs 4.3 m).
- Kinematics only: joints are integrators, the station does not move, no latch mechanics,
  the payload has no mass.
- No joint limits and no self-collision check.
- The clearance ignores the last 0.6 m at both ends of the arm (the grippers touch the
  module by design), so its value never exceeds 0.6 m.
- The Jacobian gets close to singular for an instant during some transfers. It does not
  matter there because the transfer is in joint space (experiment 7).
- The transfer posture is chosen among a few random inverse-kinematics solutions, so a better
  one can be missed.
