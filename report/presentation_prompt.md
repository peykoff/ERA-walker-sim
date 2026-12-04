# Prompt for Claude in PowerPoint: final presentation (11 Dec 2026)

Open `report/Era Walker.pptx` in PowerPoint, open Claude in the side panel and paste everything
below the line. Images cannot be inserted by Claude from your disk: the prompt leaves a labelled
placeholder for each one; insert them yourself afterwards (paths are in the project folder).

---

Update this deck (the intermediate presentation of 27/11/2026) into the final presentation of our
project. Keep the existing theme, layouts, fonts, colours, footer ("ERA Walker · SUPSI") and slide
numbers. Change every date to 11/12/2026. The talk must last at most 10 minutes: 12 slides, target
times are given below; put the speaker notes of each slide in its notes, not on the slide.
Keep slide text short (at most 5 bullets, one line each); numbers exactly as written here.
Where I write [IMAGE: ...], keep the existing picture if the slide has one that fits, otherwise
add an empty placeholder box with that label so that I can insert the image myself.

The talk follows the structure asked by the course: introduction, method, demo, plot analysis,
conclusion.

## Slide 1 — Title (keep the current slide 1) · 0:15
- Title: ERA Walker
- Subtitle: A walking 7-DoF arm from the ISS
- Robot Control Applications, SUPSI · Petar Neykov · Mattia Loi · Artem Starodubtsev
- Notes: "We simulated a robotic arm that walks on the space station, using the control methods
  of the course."

## Slide 2 — The real ERA and our goal (merge current slides 2 and 4) · 0:45
Left column, "The real ERA":
- European Robotic Arm, on the Russian module Nauka since 2021
- 11 m, 7 joints, symmetric: a gripper at both ends
- No fixed base: it walks by latching its free end on a fixture, which becomes its new base
Right column, "Our goal":
- Walk between fixtures on a 13 m cylindrical module
- Move a cargo box from pad to pad
- Never touch the module, latch within 1 mm
- Recognise and handle unsuitable postures
Keep the ERA picture of the current slide 2.
- Notes: "ERA is the arm of Nauka. Its special feature is that it has no fixed base: it walks.
  Our goal: walk, move a cargo box, never touch the module, latch within one millimetre, and handle
  postures that are not suitable."

## Slide 3 — Arm model (keep the current slide 3, update the bullets) · 0:40
- 7 revolute joints: roll–yaw–pitch | elbow | pitch–yaw–roll, ETS chain (Robotics Toolbox)
- Gripper 0.3 m, wrist 0.5 + 0.5 m, limbs 2 × 4.3 m → 11.2 m; drawn at 1:10 in Swift
- Inverse kinematics: numerical (Levenberg–Marquardt); redundant: 7 joints for a 6D pose
- Joint limits (our assumption): rolls ±270°, yaws ±150°, pitches ±180°; elbow bends one way, 30°–160° between the limbs
Keep the 3D model / picture of the current slide 3.
- Notes: "The model is an elementary transform chain. The arm is redundant, so inverse
  kinematics has many solutions. The real joint limits of ERA are not public: these are ours.
  The elbow bends one way only and never gets straight, which also keeps the arm away from its
  singularity; a solution with the elbow the other way is turned into the same pose with the
  elbow positive."

## Slide 4 — One action and the base swap (from current slides 4 and 5) · 0:50
Four numbered steps in a row (process flow):
1. Lift: 0.5 m straight up
2. Transfer: in joint space, to an IK posture above the target, checked for clearance
3. Approach: straight down
4. Latch: error below 1 mm, then base swap
Box below, "Base swap": the chain is read backwards, the robot does not move:
q' = [q6, −q5, q4, q3, q2, −q1, q0]
- Notes: "Every step, pick or place is the same four phases. Cartesian control only near the
  fixtures, joint space for the big motion. At the base swap only the base frame changes; the
  joints are read from the other end and the yaws change sign."

## Slide 5 — Control (from the "Control" column of current slide 5) · 0:50
Big equation in the centre:
q̇ = J⁺_dls (ẋ* + λ e) + (I − J⁺ J) q̇₀
Three short labels under it:
- ẋ*: feedforward, quintic reference
- J⁺_dls: damped least squares, only near a singularity
- (I − J⁺ J) q̇₀: null space, moves the joints away from their limits
Footer line: resolved-rate control every 5 ms · joint speed limit 0.5 rad/s, same factor on all joints
- Notes: "Resolved-rate control of the full pose of the free gripper. Feedforward of the moving
  reference, plus feedback on the error. Damping only when the manipulability is low. The new
  term uses the redundancy: a motion in the null space of the Jacobian does not move the gripper,
  so we use it to keep the joints away from their limits."

## Slide 6 — Planning (keep the current slide 6, update the bullets) · 0:40
- 6–10 fixtures at random around the module (same seed, same case)
- Graph: an edge A → B if, standing on A, the arm reaches B with IK without touching the module
- Cargo: states (base, free gripper, box position), breadth-first search → fewest actions
- Every route is first run in a headless simulation; a failing action is blocked, search again
[IMAGE: results/routing.png — route of the base and of the box on the unrolled module]
- Notes: "The planner works on a graph. BFS gives the route with fewest actions, but the graph
  only says that the end posture exists, so every route is first simulated without Swift: if an
  action fails, that edge is blocked and BFS searches again."

## Slide 7 — Unsuitable postures (new slide) · 1:00
Title: Unsuitable postures: monitor, prevent, react
Three columns:
- Monitor (every step): clearance of boxes around the links from the module · manipulability ·
  joint margins · error of each phase
- Prevent: IK solutions inside the joint limits · null space away from limits closer than 30° ·
  transfer path checked for clearance before moving
- React: safe stop on contact or on a joint out of its limits · higher waypoint (twice the lift)
  if no transfer is clear · the planner blocks the action and replans
Highlighted line at the bottom: Before the limits the rolls reached ±280° and a pitch 390° —
now every joint stays inside its range; seed 8 needs the higher waypoint 3 times.
- Notes: "This was the last part of the proposal. We monitor, we prevent, we react. The number
  at the bottom is why we needed it: without limits the solver happily turned a joint more than
  a full turn. With the elbow limit some postures disappear, and the higher waypoint finds
  another way."

## Slide 8 — Demo (keep the video of the current deck, or replace it with the new recording) · 1:15
Title: Demo: a walk and a cargo mission in Swift
[IMAGE/VIDEO: new screen recording of `python main.py cargo --seed 1`]
One caption line: the module in the place of Nauka on a NASA model of the ISS; 1 box, 4 actions
(2 steps, pick, place), 50.4 s of simulated time
- Notes: "Here the arm walks to the box, picks it up and places it on its goal pad. Watch the four phases of every action and the base
  swaps." (Talk over the video; cut it to about one minute.)

## Slide 9 — Results of the missions (replace the table of current slide 7) · 0:40
Table:
| Mission | Actions | Time | Latch error | Min. clearance | Joint margin | Higher waypoints |
|---|---|---|---|---|---|---|
| Walk, seed 1 | 2 | 24.3 s | 0.07 mm | 28 mm | 3.3° | 0 |
| Walk, seed 3 | 2 | 21.7 s | 0.18 mm | 30 mm | 19.7° | 0 |
| Walk, seed 5 | 3 | 44.7 s | 0.21 mm | 30 mm | 28.3° | 1 |
| Walk, seed 8 | 5 | 88.9 s | 0.58 mm | 30 mm | 11.1° | 3 |
| Cargo, seed 1 | 4 | 50.4 s | 0.21 mm | 30 mm | 2.4° | 1 |
Callout: every latch below 1 mm · never touches the module · always inside the joint limits
Small note: times are simulated time
- Notes: "All latches are below the one-millimetre target, the arm never touches the module,
  and the joints stay inside their limits. The cargo mission is the closest to a limit: 2.4 degrees, but
  still inside."

## Slide 10 — Plot analysis: gain and feedforward · 0:50
Two images side by side, one takeaway each:
[IMAGE: results/gain/gain.png] — "Lag = v/λ without feedforward; stable only if λ·Δt < 2"
[IMAGE: results/feedforward/feedforward.png] — "Feedforward: lag 215 mm → 0.05 mm, step 14.0 s → 9.1 s"
- Notes: "The discrete-time model of the course, e(k+1) = (1 − λΔt) e(k), predicts the lag and
  the stability limit almost exactly: at λΔt = 2.1 the error diverges. Feedforward removes the
  lag: without it the gripper arrives 215 mm late and needs almost five seconds to latch."

## Slide 11 — Plot analysis: singularities and noise · 0:50
Two images side by side, one takeaway each:
[IMAGE: results/damping/damping.png] — "Near the straight elbow the pseudo-inverse asks 8289 rad/s; damping only near it stays below 0.5 rad/s with the same accuracy"
[IMAGE: results/noise/noise.png] — "Noisy joints: open loop drifts (RMS 43 mm), closed loop stays at 8 mm (predicted 7.3)"
- Notes: "Damping always on costs accuracy everywhere, up to 79 mm; damping only near the
  singularity keeps both. With noise on the joints only the closed loop can latch."

## Slide 12 — Conclusion (replace the current slide 8 "Next steps") · 0:40
Left, "Results":
- Walks and cargo missions, every latch 0.07–0.58 mm
- Never touches the module, joints always inside their limits
- Course model predicts lag, stability and noise almost exactly
Right, "Limits":
- Joint limits assumed (real ones not public)
- Null space changes little here: the IK choice already keeps the joints away from limits
- Collisions only with the module, not the rest of the station; kinematic simulation only
Closing line: Thank you — questions?
- Notes: "To sum up: the arm walks and moves cargo with sub-millimetre latches, safely. The
  limits are honest: assumed joint limits, and only the module is an obstacle. Thank you."

Total: about 9 min 15 s, leaving time for the switch to the video.
Delete any slide of the old deck that is not listed above.
