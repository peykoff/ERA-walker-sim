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
- [ ] 9. Transfer in joint space towards a posture found with inverse kinematics (now it is a
  straight line of the gripper: change it or compare the two, see experiment 27)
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

- [ ] 16. Payload in the scene, on a fixture
- [ ] 17. Grasp: the payload follows the gripper (`payload.T = fkine * offset` at every step)
- [ ] 18. Release on the goal fixture
- [ ] 19. Relay: if the goal is too far, put the payload down, take a step, pick it up again
- [ ] 20. Whole task: walk, pick, (relay), place, with a check of the success criteria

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
- [ ] 32. README: how to install and run

## G. Delivery

- [ ] 33. Answer of the professor about the AI-made 3D model (if not accepted, remove the
  "vibe-coded" regions and go back to simple cylinders)
- [ ] 34. Report: model, control, experiments, results
- [ ] 35. Video or live demo in Swift, and presentation
- [ ] 36. iCorsi forum, if the professor asks for updates there


## H. Algorithm to find the shortest path

- [ ] Algorithm that chooses the fixtures of the walk (Artem). For now `shortest_path` in `main.py`
  is a placeholder (Dijkstra on distance). Interface: `shortest_path(fixtures, start, goal)`
  returns the list of fixture indices from `start` to `goal`, or None