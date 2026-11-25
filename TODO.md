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

- [ ] 11. Monitor at every control step: manipulability, margin from the joint limits, distance
  from the module, progress of the error
- [ ] 12. Joint limits in the model (`qlim`)
- [ ] 13. Null space towards a preferred posture (use of the redundancy)
- [ ] 14. Reactions and recovery: higher waypoint, recovery in the null space, safe stop
- [ ] 15. Check that the arm never touches the module (success criterion of the idea)

## D. Manipulation: the whole task

- [x] 16. Payload in the scene, on a fixture
- [x] 17. Grasp: the payload follows the gripper (`payload.T = fkine * offset` at every step)
- [x] 18. Release on the goal fixture
- [x] 19. Relay: if the goal is too far, put the payload down, take a step, pick it up again
- [x] 20. Whole task: walk, pick, (relay), place, with sampled clearance and placement checks

## E. Experiments (table of the final idea)

- [ ] 21. Gain: error and stability for different gains and time steps
- [ ] 22. Feedforward: error at the latch with and without it
- [ ] 23. Singularities: pseudo-inverse vs damped pseudo-inverse, stretching the arm
- [ ] 24. Noise on the joints: open loop vs closed loop
- [ ] 25. Many steps: does the latching error grow while the arm walks?
- [ ] 26. Reach: which fixtures can be reached from one base
- [ ] 27. Transfer: joint space vs straight line
- [ ] 28. Whole task: number of steps, time and final error for payloads at different distances
- [ ] 29. Plots with matplotlib and saved data of every run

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
- [x] 35a. ISS 3D model around the module in Swift; fixtures scattered at random (`walk --scattered`)
- [x] 35c. NASA IGOAL model of the ISS in place of the first one
- [x] 35d. The ERA-like arm of the model, folded on the narrow part of Nauka, removed in blender/build_iss_igoal.py
- [x] 35f. For Friday: the walk back on the plain cylinder (scattered fixtures too), with the ISS
  drawn behind it, apart (Nauka is too detailed for now)
- [ ] 35g. Put the module on the station in place of Nauka (the walk on Nauka itself, with its real
  shape and fixtures only where the hull is bare, is being discussed)
- [ ] 35b. Collisions of the arm with the rest of the ISS (only the module is checked): at least
  the big parts near Nauka (solar panels, radiator, fairings, docked modules), as obstacles both
  for the planner and for the controller
- [ ] 36. iCorsi forum, if the professor asks for updates there


## H. Algorithm to find the shortest path

- [x] BFS on a fixture graph built with inverse kinematics. `Planner.path(start, goal)` returns
  fixture indices or `None`. The mission planner simulates candidate routes before returning them.
