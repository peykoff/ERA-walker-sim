# ERA Walker: work log

What we did on the code, why, and what is still open. Newest session at the bottom.
Convention: open questions in the code are marked `# REVIEW(cleanup):`, find them with
`grep -rn "REVIEW(cleanup)" .`

---

## 2026-11-24: analysis and restructure (branch `cleanup`)

### Context

Course requirements (`context/project_specs/00_project_rules.md` on `main`):

| Requirement | Weight |
|---|---|
| Technical implementation: code runs, uses course concepts, organized and documented | 35% |
| Analysis & interpretation: meaningful analysis, discussion of results and limits | 20% |
| Visualization: clear, labeled plots that support the conclusions | 20% |
| Presentation | 15% |
| Teamwork: equal participation, clear split of tasks | 10% |

- Minimum: task + comparison of two strategies + analysis. More is needed for a high grade.
- Report and presentation: Introduction, Method, Demo/video, Plot analysis, Conclusion.
- Dates: intermediate presentation 27 Nov (mandatory, not graded), final presentation and
  delivery of report, code and slides 11 Dec.

### State of the repository

| Branch | Commit | Content |
|---|---|---|
| `main` | `a884c18` | v1: package `era/`, 7 experiments with predictions, `results/`, report almost done (names and contributions missing), proposal `proposal/final_idea.typ` |
| `first-version` | `ab542e9` | v2: rewrite from scratch (orphan branch, no common history with `main`), online control in Swift, automatic planning (BFS), 2-3 cargo boxes |
| `routing` | `ab542e9` | same commit as `first-version` |
| `cleanup` | from `ab542e9` | this work |

v2 compared with v1:

| | v1 (`main`) | v2 (`first-version`) |
|---|---|---|
| Control in Swift | offline, then replay | online, as in the proposal |
| Route | written by hand | BFS + check in simulation |
| Payload | 1 | 2-3 boxes |
| Experiments | 7 done | none |
| Report | almost done | none |
| Noise models, logging, time plots | yes | no |

Experiments 21-27 of `TODO.md` are the same 7 experiments of v1; only 28 (whole task) is new.

### Decisions

- We work on v2, in the branch `cleanup` created from `first-version` (`ab542e9`).
- Experiments and report will be ported from v1 (`main`), not rewritten from scratch.
- `core.autocrlf true` in the repository config: the 17 files that looked modified only had
  Windows line endings. Added `.gitattributes` (`* text=auto`) so it does not come back.
- Commits are made by Mattia from Windows (git cannot delete its lock files from the shell
  used by Claude).
- Library in a package `era/`, one entry point `main.py` with `walk` and `cargo`, a folder
  `experiments/` for the comparisons (to be created with the first experiment).

### Changes

1. `era_arm.py`, `station.py` (commit `71c734b`):
   - `EraArm`: dimensions `a, b, c, L` as attributes, `wrist = a + b`, `reach = 2c + 2L`,
     docstrings of `posture()` and `body_points()`.
   - `Module`: `half_length` instead of the hard-coded `6.5`, docstring of `clearance()`.
   - `REVIEW(cleanup)` flags on the comment of `grasp()` and on the unused `distance()`.
2. Bug found while checking: `rtb.Robot` already has a read-only property `reach`, so
   `self.reach = ...` stopped `EraArm()`. Renamed to `span` (in `era/arm.py`).
3. Restructure (to commit):

   | Before | After |
   |---|---|
   | `era_arm.py` | `era/arm.py` (`MESH_DIR` one folder up) |
   | `station.py`, `payload.py`, `trajectory.py`, `controller.py`, `walker.py`, `planner.py`, `mission.py`, `scene.py` | same name in `era/` |
   | `routing_plot.py` | `era/plots.py` |
   | `routing.py` (logic) | `era/scenario.py` |
   | `routing.py` (command line) | `main.py cargo` |
   | `main.py` | `main.py walk` |
   | - | `era/__init__.py`, `.gitattributes` |

   Imports inside `era/` are relative (`from .arm import SCALE`). `README.md` rewritten
   (commands, fixture numbering, table of the files). `REVIEW(cleanup)` flag on the `6.5`
   in `scenario.read_layout`.

   New commands:

   ```
   python main.py walk  [--start I] [--tip J] [--goal K] [--headless]
   python main.py cargo (--random | --manual mission.json)
   ```

4. Check, old code (`ab542e9`) against new code, same results:

   | Command | Result |
   |---|---|
   | `walk --headless` | path [2, 5, 20], 2 steps, 27.8 s, max latch error 0.571 mm |
   | `cargo --manual` (example of the README) | 3/3 delivered, 7 actions, 97.8 s, identical `routing.png` |

5. Sub-folders in `era/`, named after the sections of the proposal (Robot model, Control,
   Task, Visualization):

   | Folder | Files |
   |---|---|
   | `era/model/` | `arm.py`, `station.py`, `payload.py` |
   | `era/control/` | `trajectory.py`, `controller.py` |
   | `era/task/` | `walker.py`, `planner.py`, `mission.py`, `scenario.py` |
   | `era/viz/` | `scene.py`, `plots.py` |

   Absolute imports (`from era.model.arm import EraArm`), `MESH_DIR` three folders up, one
   `__init__.py` with a docstring per folder. `SCALE` stays in `era/model/arm.py`: an
   `era/units.py` for it alone was tried and removed (one file more for one constant). Checked again: same results as before
   (walk 27.8 s, 0.571 mm; cargo 3/3, 7 actions, 97.8 s, identical `routing.png`).

   Is it coherent with the course? The course does not ask for a folder layout, only for
   organized and documented code. Its exercises (lesson 8) split the *script* (world,
   simulation loop, logging, plots) from the *module* (the controller, the "Think" of
   Sense-Think-Act). The folders follow this split. One difference is left in the code:
   our `Controller.move_to` and `follow` run the loop themselves (`env.step`), while in the
   course the controller only returns the joint speeds (`compute_qdot`) and the loop is in
   the script. To fix when we clean `controller.py`.

6. `era/control/trajectory.py` (approved, flagged to check again): `smooth_rate()` (derivative
   of `smooth`, checked against the numerical derivative: difference 1e-9) and `PEAK = 1.875`,
   not used yet; docstring of `Phase` (average vs peak speed, straight path only when s and
   angle stay the same); comment on `Phase.name`. Walk unchanged (27.8 s, 0.571 mm).

7. `era/control/controller.py` (approved, flagged to check again): docstring of the class
   (parameters) and of `follow_joints`; `follow_joints` uses `PEAK` and `smooth_rate()`
   instead of `1.875` and `30 * u**2 * (1 - u)**2`; `follow_joints` checks that `observe` is
   not None before calling it (it crashed without it). Left for later, with a flag: loop
   outside the controller as in the course, uniform return values. Walk and cargo unchanged.

8. Base structure and documentation (approved):
   - `results/routing.png` deleted: it was committed by mistake in `46a4c51` (output of a
     check). Decided: `results/` is not added to `.gitignore`.
   - Placeholder files, with only a docstring of what they will contain ("not implemented
     yet: part of the base structure"): `era/control/monitor.py`, `era/sim/` (`env.py`,
     `log.py`), `experiments/` (`__main__.py` and E1-E9: `gain`, `feedforward`, `damping`,
     `noise`, `drift`, `reach`, `transfer`, `planning`, `whole_task`). E8 `planning` (greedy
     of the proposal vs BFS) is new, not in TODO.md. They import without errors and do nothing.
   - A `README.md` in `era/model`, `era/control`, `era/task`, `era/viz`, `era/sim`,
     `experiments`, `results`, `report`: what the folder is for, its files, the key idea,
     the open points. The one of `experiments/` says that it is only a base structure.
   - Root `README.md`: short description, project structure (with the placeholders), how it
     works (from `main.py` down to `model/`), conventions. `era/__init__.py` lists `sim/` and
     `monitor`.
   - Checked: walk 27.8 s, 0.571 mm; cargo 3/3, 7 actions, 97.8 s, identical `routing.png`.

### Open review flags

| File | Flag |
|---|---|
| `era/model/station.py` | misleading comment in `grasp()` (pi is the half turn, not an angle of approach) |
| `era/model/station.py` | `distance()` not used: keep or remove? |
| `era/task/scenario.py` | `6.5` hard-coded in `read_layout`: use `Module.half_length` |
| `era/control/trajectory.py` | `smooth_rate()` added in the cleanup, check it |
| `era/control/trajectory.py` | `PEAK` added in the cleanup, check it |
| `era/control/trajectory.py` | docstring of `Phase` written in the cleanup, check it |
| `era/control/trajectory.py` | comment on `Phase.name` added in the cleanup, check it |
| `era/control/controller.py` | docstring of the class written in the cleanup, check it |
| `era/control/controller.py` | later: loop outside the controller (as in the course), uniform return values |
| `era/control/controller.py` | `follow_joints`: docstring, `PEAK`, `smooth_rate`, check of `observe` changed in the cleanup, check them |

### Proposed, not applied yet

- Nothing for now.

### Known issues (not fixed)

- Clearance is computed on points along the axis of the arm: the thickness of the links is
  ignored, so "the arm never touches the module" is not really checked.
- `rtb.p_servo` uses one threshold on the sum of position and orientation errors.
- Planning simulates every candidate route in headless Swift: slow (about 50 s for the cargo
  example), the time should be measured and reported.

### Next steps

1. Go on with the cleanup file by file: `walker`, `planner`
   (use `arm.wrist` and `arm.span` instead of `0.8` and `9.6`), `mission`, `scenario`.
2. Update `TODO.md` (items 30 and 31 are partly done).
3. Implement `era/sim/env.py` and `era/sim/log.py` (placeholders exist).
4. Implement the experiments in `experiments/` (placeholders E1-E9 exist), porting E1-E7 from v1.
5. Section C of `TODO.md`: joint limits, monitor, recovery.
6. Report (from the one of v1), video, slides.

## 2026-12-03: Nauka obstacle port

- Ported the four-socket Nauka layout and four obstacle boxes to the current first-version.
- The Nauka mode uses the full mesh from the previous demo. Verified both walk modes and cargo delivery.

## 2026-12-03: Phase monitoring and module clearance

- Checked link volumes against the module hull and tracked minimum clearance and manipulability.
- The monitor tracks configured joint margins and tracking error by phase.
- Checked both walking layouts and cargo delivery in headless simulation.

## 2026-12-04: Simpler commands

- Removed the grid of 25 fixtures and the `--start`, `--tip`, `--goal` options: `walk` uses random
  fixtures by default (new seeds until one has a path, `--seed` to repeat a case).
- Removed the Nauka layout (`era/model/nauka.py`, `meshes/iss_nauka.glb`, `--nauka`): the plain
  cylinder stays in the place of Nauka on the ISS.
- `cargo` uses the random fixtures of seed 1 and shows the mission in Swift (`--headless` to skip).
- Experiments use explicit fixtures (s = -6, -3, 0 m on top): same geometry, same numbers.

## 2026-12-04: Unsuitable postures (items 12-14)

- Joint limits (assumed: rolls ±270°, yaws ±150°, pitches ±180°, elbow ±165°), symmetric for
  `swap_base`. Before them the missions took the rolls to ±280° and a pitch to 390°.
- Inverse kinematics and transfer postures inside the limits (whole turns of the joints).
- Null space `(I - J+ J) qd0` moving the joints away from a limit closer than 30°.
- Safe stop on a joint out of its limits; higher waypoint (twice the lift) when no transfer is clear.
- Checked: walks of seeds 7, 971, 408, random and manual cargo, experiments (same numbers),
  and the higher waypoint forced on every step (mission still complete). Without the null space
  the manual mission is almost the same (joint margin 18.76 vs 18.79 deg).

## 2026-12-04: Elbow limits, one cargo box

- The elbow bends one way only, 30° to 160° between the limbs (q3 from 20° to 150°): the straight
  arm is out of the limits. Inverse kinematics solutions with the elbow the other way are turned
  into the same pose with the elbow positive (`EraArm.elbow_up`, checked on 200 random postures).
- With these limits the higher waypoint happens by itself (seed 8: 3 times, 5 steps).
- E3 runs without the null space, to isolate the damping (same numbers as before).
- `cargo` moves one box, drawn with `meshes/payload.glb` from v1 instead of a plain cuboid.

## 2026-12-04: Code review (simplicity, readability)

- Parked cargo: the distance from the axis of the arm now subtracts `EraArm.link_radius`
  (0.66 m, from LINK_BOUNDS), so a link cannot pass through the box unseen.
- Removed the Nauka leftovers (obstacle stubs, hull of variable radius), dead code
  (`Planner.route`, `Walker.clearance`, `Walker.min_gap`), stale REVIEW comments.
- One latch error (the monitor), `manipulability()` in one place, `arm.wrist`/`arm.span` in the
  planner, `EraArm.seeds()` instead of `Module.posture_seeds`, messages for a bad mission file.
- Style rules: 0 list comprehensions, lambdas, inline ternaries, star-unpacking or `:=` left
  (there were 100). The loops are longer than the one-liners: the code grew.
- Same numbers as before: walks of seeds 1, 3, 5, 8, the manual cargo mission, experiments E1-E4.

## 2026-12-04: AI-generated code marked

- Every part written with AI that is not a topic of the course (checked against the lecture notes
  2-8) is inside `# region AI-generated, outside the course: <what>` ... `# endregion`.
- Course (not marked): homogeneous transforms, forward kinematics, numerical inverse kinematics
  (`ikine_LM`), Jacobian, resolved-rate control (open and closed loop, feedforward), damped
  inverse, pseudo-inverse with the null space projector, joint limits, `Env` with noise.
- Outside the course (marked): 3D meshes and Swift scene, ISS and Blender, maps, planner (graph,
  BFS), missions and JSON files, walker, change of base, clearance checks, random fixtures,
  safety monitor and manipulability, damping scheduled on the manipulability, quintic profile,
  cargo box, logs, command line.

## 2026-12-04: Cargo by seed

- Removed the JSON mission files (`--manual`, `read_layout` and its checks): `cargo [--seed N]`
  draws the box pad, the goal pad and the start of the arm; the same seed gives the same mission.
- Seed 1 (report and demo): 2 steps, pick, place, 50.4 s, latch 0.21 mm, 1 higher waypoint.
- The routing (`planner.py`, `mission.py`, `scenario.py`, `plots.py`) is no longer marked: it is
  outside the course, but Artem wrote it.

## 2026-12-10: Two experiments

- Kept E1 gain (which also compares feedback only with feedback + feedforward) and the noise
  experiment (open vs closed loop), now E2. Removed the feedforward experiment on a whole step
  (`experiments/feedforward.py`, `results/feedforward/`), the singularity experiment
  (`experiments/damping.py`, `results/damping/`) and the log fields only it read (`qd_asked`,
  `manipulability` in `LoggedController`). The controller is the same: feedforward and damping
  only near a singularity are still in `Controller`.

## 2026-12-10: One cargo box

- The code now handles one box only, as the report and the slides: `State.box` is the pad of the
  box, `HELD` or `None` (a walk); the walker has `box`, `held` and `obstacle` instead of lists;
  actions are `('step', socket)`, `('pick',)`, `('place', pad)`; one `COLOR`. Removed the checks
  that only mattered with several boxes (boxes overlapping at the start, carried box against
  other boxes). 28 lines of code less (665 -> 637 in the files touched).
- Same routes, times and errors as before for walk seeds 1, 3, 5, 8 and cargo seeds 1, 7, 42,
  25837. The route text is now `pick` and `place:pad` (was `pick:1`, `place:1:pad`).
