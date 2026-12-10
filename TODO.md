# ERA Walker: to-do list

What is left to complete the project, following the final idea (`proposal/final_idea.typ` on `main`)
and the handling of unsuitable postures during the walk.

## A. Locomotion

- [x] 1. Control loop in a function (`move_to`)
- [x] 2. One step: lift, transfer, approach, with the damped pseudo-inverse (DLS)
- [x] 3. Base swap (`EraArm.swap_base`)
- [x] 4. Walk of N steps: repeat step + base swap along a row of fixtures
- [x] 5. Fixtures also on the sides of the module, not only on top (to walk around the cylinder)
- [x] 6. Choice of the next fixture: breadth-first search on the graph of the reachable fixtures
  (reachability test with inverse kinematics), see section H

## B. Control (as promised in the final idea)

- [x] 7. Feedforward `ẋ*`: a reference that moves in time, not only `p_servo` straight to the goal
- [x] 8. Joint speed limit
- [x] 9. Transfer in joint space towards a posture found with inverse kinematics
- [x] 10. Latch accuracy below 1 mm (0.07-0.58 mm in the missions of the report)

## C. Unsuitable postures

- [x] 11. Monitor at every control step: manipulability, margin from the joint limits, distance
  from the module and error of each phase
- [x] 12. Joint limits in the model (`qlim`, assumed values; the elbow bends one way, 30-160 deg
  between the limbs), inverse kinematics inside them
- [x] 13. Null space away from the joint limits (use of the redundancy)
- [x] 14. Reactions and recovery: higher waypoint when no transfer posture is clear, recovery in
  the null space, safe stop on contact or on a joint out of its limits
- [x] 15. Check arm volumes against the module hull at each control step, allowing gripper contact
  at the mating faces

## D. Manipulation: the whole task

- [x] 16. Cargo box in the scene, on a pad (`meshes/payload.glb`)
- [x] 17. Grasp: the box follows the gripper (`payload.T = fkine * offset` at every step)
- [x] 18. Release on the goal pad
- [x] 19. Relay: if the goal is too far, put the box down, take a step, pick it up again (found by
  the search, which may place the box on a pad on the way)
- [x] 20. Whole task: walk, pick, (relay), place, with sampled clearance and placement checks

## E. Experiments (table of the final idea)

- [x] 21. Gain: error and stability for different gains and time steps
- [x] 24. Noise on the joints: open loop vs closed loop
- [x] 29. Plots with matplotlib, and the table of every experiment, in `results/<name>/`
- 22 (feedforward on a whole step: E1 already compares with and without it), 23 (singularities:
  pseudo-inverse vs damped inverse) and 25-28 (latch drift over many steps, reach, transfer, whole
  task) left out: only the two experiments closest to the course are kept

## F. Code

- [x] 30. Object-oriented structure: `EraArm`, `Module`, `Controller`, `SafetyMonitor`, `Walker`,
  `Planner`, `Scene`, `Env`
- [x] 31. Command-line options: `walk`/`cargo` with `--seed` and `--headless`, `python -m experiments
  <name>`; the experiments run without Swift (`era/sim/Env`)
- [x] 32. README: how to install and run
- [x] 32a. Code review: course style rules (no comprehensions, lambdas, inline ternaries,
  star-unpacking), dead code and Nauka leftovers removed
- [x] 32b. Code written with AI and outside the course marked with
  `# region AI-generated, outside the course: <what>`

## G. Delivery

- [x] 33. Answer of the professor about the AI-made 3D model (if not accepted, remove the
  "3D meshes" regions and go back to simple cylinders)
- [x] 34. Report (max 2 pages): `report/report.typ`, compiles to 2 pages, with a new screenshot
  of the Swift scene (`report/figures/iss_swift.jpg`)
- [ ] 35. Presentation (max 10 min): prompt for Claude in PowerPoint in
  `report/presentation_prompt.md`. Left: run it on `report/Era_Walker.pptx`, insert the images,
  record the video (`python main.py cargo --seed 1`), rehearse the timing
- [x] 35a. ISS 3D model around the module in Swift; fixtures scattered at random (now the default of `walk`)
- [x] 35c. NASA IGOAL model of the ISS in place of the first one
- [x] 35d. The ERA-like arm of the model, folded on the narrow part of Nauka, removed in blender/build_iss_igoal.py
- [x] 35f. For Friday: the walk back on the plain cylinder (scattered fixtures too), with the ISS
  drawn behind it, apart (Nauka is too detailed for now)
- [x] 35g. Put the module on the station in place of Nauka: blender/build_iss_igoal.py removes
  Nauka and what was mounted on it, the scene draws the station in the frame of the module
- [x] 35h. Simpler commands: random fixtures are the default walk (the grid of 25 fixtures and
  `--start`, `--tip`, `--goal` removed); `cargo` also shows the mission in Swift (`--headless` to skip)
- [x] 35i. One cargo box, chosen by `--seed` (the JSON mission files removed); the Nauka layout removed
- [x] 35j. The code handles one cargo box only, as the report and the slides say (the state
  keeps the pad of the box or HELD, no lists of boxes)
- 35b (collisions with the rest of the ISS) left out: only the module is checked, said in the report
  as a limit
- [x] 36. iCorsi forum, if the professor asks for updates there
- [ ] 37. 11 Dec: commit and push `main` (second-version merged into it), upload code, report and slides on iCorsi


## H. Algorithm to find the shortest path

- [x] BFS on a fixture graph built with inverse kinematics. `Planner.path(start, goal)` returns
  fixture indices or `None`. The mission planner simulates candidate routes before returning them.
