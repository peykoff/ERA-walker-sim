# ERA Walker: to-do list

What is left to complete the project, following the final idea (`proposal/final_idea.typ` on `main`)
and the handling of unsuitable postures during the walk.

## A. Locomotion

- [x] 1. Control loop in a function (`move_to`)
- [x] 2. One step: lift, transfer, approach, with the damped pseudo-inverse (DLS)
- [x] 3. Base swap (`EraArm.swap_base`)
- [x] 4. Walk of N steps: repeat step + base swap along a row of fixtures
- [x] 5. Fixtures also on the sides of the module, not only on top (to walk around the cylinder)
- [x] 6. Choice of the next fixture: among the reachable ones, the one that brings the arm closest
  to the payload or to the goal (needs a reachability test)

## B. Control (as promised in the final idea)

- [x] 7. Feedforward `ẋ*`: a reference that moves in time, not only `p_servo` straight to the goal
- [x] 8. Joint speed limit
- [x] 9. Transfer in joint space towards a posture found with inverse kinematics
- [x] 10. Latch accuracy: the idea says about 1 mm, now the threshold gives about 1 cm (tighter
  threshold in the approach phase)

## C. Unsuitable postures

- [x] 11. Monitor at every control step: manipulability, margin when joint limits are configured,
  distance from the module and error progress per phase
- [x] 12. Joint limits in the model (`qlim`, assumed values), inverse kinematics inside them
- [x] 13. Null space away from the joint limits (use of the redundancy)
- [x] 14. Reactions and recovery: higher waypoint when no transfer posture is clear, recovery in
  the null space, safe stop on contact or on a joint out of its limits
- [x] 15. Check arm volumes against the module hull at each control step, allowing gripper contact
  at the mating faces

## D. Manipulation: the whole task

- [x] 16. Payload in the scene, on a fixture
- [x] 17. Grasp: the payload follows the gripper (`payload.T = fkine * offset` at every step)
- [x] 18. Release on the goal fixture
- [x] 19. Relay: if the goal is too far, put the payload down, take a step, pick it up again
- [x] 20. Whole task: walk, pick, (relay), place, with sampled clearance and placement checks

## E. Experiments (table of the final idea)

- [x] 21. Gain: error and stability for different gains and time steps
- [x] 22. Feedforward: error at the latch with and without it
- [x] 23. Singularities: pseudo-inverse vs damped pseudo-inverse, stretching the arm
- [x] 24. Noise on the joints: open loop vs closed loop
- [x] 29. Plots with matplotlib, and the table of every experiment, in `results/<name>/`
- 25-28 (latch drift over many steps, reach, transfer, whole task) left out: only the four
  experiments closest to the course are kept

## F. Code

- [ ] 30. Object-oriented structure when `main.py` grows: `Controller`, `SafetyMonitor`, `Walker`,
  `Scene`
- [ ] 31. Command-line options (which experiment, payload position, without Swift); the experiments
  must also run without Swift
- [x] 32. README: how to install and run

## G. Delivery

- [ ] 33. Answer of the professor about the AI-made 3D model (if not accepted, remove the
  "vibe-coded" regions and go back to simple cylinders)
- [ ] 34. Report: model, control, experiments, results
- [ ] 35. Video or live demo in Swift, and presentation
- [x] 35a. ISS 3D model around the module in Swift; fixtures scattered at random (now the default of `walk`)
- [x] 35c. NASA IGOAL model of the ISS in place of the first one
- [x] 35d. The ERA-like arm of the model, folded on the narrow part of Nauka, removed in blender/build_iss_igoal.py
- [x] 35f. For Friday: the walk back on the plain cylinder (scattered fixtures too), with the ISS
  drawn behind it, apart (Nauka is too detailed for now)
- [x] 35g. Put the module on the station in place of Nauka: blender/build_iss_igoal.py removes
  Nauka and what was mounted on it, the scene draws the station in the frame of the module
- [x] 35h. Simpler commands: random fixtures are the default walk (the grid of 25 fixtures and
  `--start`, `--tip`, `--goal` removed); `cargo` also shows the mission in Swift (`--headless` to skip)
- [ ] 35b. Collisions of the arm with the rest of the ISS (only the module is checked): at least
  the big parts near Nauka (solar panels, radiator, fairings, docked modules), as obstacles both
  for the planner and for the controller
- [ ] 36. iCorsi forum, if the professor asks for updates there


## H. Algorithm to find the shortest path

- [x] BFS on a fixture graph built with inverse kinematics. `Planner.path(start, goal)` returns
  fixture indices or `None`. The mission planner simulates candidate routes before returning them.
