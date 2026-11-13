// Two-page summary of the ERA walker project.
// Compile from the folder era_walker:   typst compile --root . report/summary.typ

#set document(title: "ERA walker: summary", author: "Group project, Robot Control Applications")
#set page(paper: "a4", margin: (x: 1.8cm, y: 1.6cm))
#set text(size: 10pt, lang: "en")
#set par(justify: true)
#show figure.caption: set text(size: 8.5pt)
#show table.cell.where(y: 0): strong
#set table(stroke: (x, y) => if y == 0 { (bottom: 0.7pt) } else { (bottom: 0.3pt + luma(200)) }, inset: 4.5pt)
#let todo(body) = text(fill: rgb("#d03b3b"))[[#body]]

#grid(columns: (1fr, auto), align: (left + bottom, right + bottom),
  [#text(size: 17pt, weight: "bold")[ERA walker] #h(0.4em) #text(size: 11pt)[project summary]],
  [Robot Control Applications, SUPSI, fall 2026 \ #todo[group members]])
#line(length: 100%, stroke: 0.5pt)

*The problem.* The European Robotic Arm (ERA) lives on the ISS module Nauka: 11.3 m, 7 joints, a
gripper at both ends. It moves by _walking_: it latches its free gripper on a fixture of the
station, then uses that gripper as its new base. We built a kinematic simulation of an ERA-like
arm walking on a 13 m module and relaying a payload, controlled with the methods of the course,
and analysed the controller with seven experiments, each compared with a prediction.

#grid(columns: (1fr, 1.25fr), gutter: 10pt,
  figure(image("figures/iss_swift.jpg", width: 100%),
    caption: [Swift replay: the module docked where Nauka is, at real proportions.]),
  figure(image("/results/walk_scene.png", width: 100%),
    caption: [The default walk: five steps around the module (darker = later).]))

*How it works.* The arm is a chain of elementary transforms (roll--yaw--pitch, elbow,
pitch--yaw--roll). Every action (step, pick, place) is *lift* 0.5 m straight up, *transfer* in
joint space to a posture chosen among several inverse-kinematics solutions (clear of the module,
well conditioned, smallest motion), *approach* straight down, hold, latch. Lift and approach use
closed-loop resolved-rate control of the full pose,
$dot(q) = "clip"(J^\# (dot(x)^* + lambda e))$, with feedforward, optional damping and a joint
speed limit. At a step the joints are read in reverse order and the pitch joints change sign.

*Missions.* Walk of 5 steps in 8.0 min, payload moved 8.2 m by a relay of 8 actions in 9.0 min.
Every latch within 0.001 mm and $0.000 degree$; the arm stays at least 0.33 m from the module.

#figure(
  table(columns: (auto, 1.25fr, 1.5fr, 1.7fr), align: (center, left, left, left),
    table.header[\#][Question][Prediction][Result],
    [1], [Effect of the gain $lambda$], [lag $v slash lambda$ without feedforward; stable only if $lambda Delta t < 2$],
      [lag $= v slash lambda$ within 2 %; decay $(1 - lambda Delta t)^k$ to 4 digits; diverges at $lambda Delta t = 2.1$],
    [2], [Feedforward on a full step], [30 mm lag; 1.27 mm left at the latch after a 3 s hold],
      [29.9 mm and 1.269 mm; with feedforward 0.05 mm and 0.000 mm],
    [3], [Stretching the arm: pinv vs damped], [elbow singular at $2L = 8.6$ m; damped speeds $<= norm(dot(x)) slash 2 sigma$],
      [elbow straight at 8.63 m; pinv asks 4747 rad/s, damped stays below the bound; the joint limit fails first (at 8.2 m)],
    [4], [Noisy joints: open vs closed loop], [closed: RMS 3.14 mm; open: grows like $sqrt(t)$, 33--43 mm],
      [closed 3.00 mm; open 27--64 mm at the latches (9 runs): only the closed loop can latch],
    [5], [Do errors pile up over 16 steps?], [yes with dead reckoning (wrong: the loop is closed on the estimate); yes if the latch does not align],
      [aligning latch: flat 0.16--0.19 mm; non-aligning: 0.22 $->$ 0.80 mm, like $N^(0.69)$],
    [6], [Which fixtures can be held from one base?], [reach $2c + 2L = 9.6$ m (real ERA 9.7 m), good up to 8.6 m],
      [good up to 8.5 m along the module; 580 of 984 fixtures good, the far side needs the arm through the module],
    [7], [Joint-space vs Cartesian transfer], [straight line shorter but blind to the rest of the arm],
      [22 % shorter path, 75 % slower (speeds clipped), arm 7 cm from the module vs 0.33 m]),
  caption: [The seven experiments (`python experiments.py`, about 5 minutes).],
)

#pagebreak()
*What we learned.*
- The simple discrete-time model $e_(k+1) = (1 - lambda Delta t) e_k + dots$ predicts the lag, the
  stability limit, the effect of the hold and the effect of joint noise almost exactly.
- Without feedforward a 3 s hold is not enough to latch within 1 mm: the lag must be removed by
  feedforward, or paid in time at every step.
- Near a singularity the joint speed limit is reached before the inverse itself becomes the
  problem; damping bounds the speeds but cannot follow a path the posture cannot follow.
- Our first idea for experiment 5 was wrong. A controller that closes the loop on its own
  estimate drives that estimate onto the target, so dead reckoning is not the problem: the error
  piles up only if the latch does not pull the gripper onto the fixture. The base points of the
  station are part of the control loop.
- Cartesian control is worth it only where the path of the gripper matters (near the fixtures);
  large motions are better planned in joint space.

*Course concepts used:* forward kinematics (ETS), geometric Jacobian, closed-loop resolved-rate
control, feedforward, gain and lag, discrete-time stability, pseudo-inverse and damped
pseudo-inverse, singularities and condition number, joint speed limit, open vs closed loop with
noise, numerical inverse kinematics, redundancy (choice among IK solutions), Swift. *Not used:*
null-space secondary task (tried, removed: no benefit here), position-only control.
*Outside the course, needed:* orientation error (6D task), base swap, clearance checks, Blender
models and the ISS model (visualization only).

*Run:* `python main.py --carry --swift --iss` (replay on the ISS), `python experiments.py` (all
figures in `results/experiments/`). Full details in the report.
