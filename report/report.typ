// Two-page report of the ERA walker project (second version).
// Compile from the project folder (the figures are read from results/):
//     typst compile --root . report/report.typ

#set document(title: "ERA walker", author: ("Petar Neykov", "Mattia Loi", "Artem Starodubtsev"))
#set page(paper: "a4", margin: (x: 1.7cm, y: 1.5cm))
#set text(size: 9.5pt, lang: "en")
#set par(justify: true, leading: 0.55em, spacing: 0.75em)
#show heading: set text(size: 10.5pt)
#show heading: set block(above: 0.9em, below: 0.5em)
#show figure.caption: set text(size: 8pt)
#show table.cell.where(y: 0): strong
#set table(stroke: (x, y) => if y == 0 { (bottom: 0.7pt) } else { (bottom: 0.3pt + luma(200)) },
  inset: (x: 4pt, y: 3pt))

#grid(columns: (1fr, auto), align: (left + bottom, right + bottom),
  [#text(size: 17pt, weight: "bold")[ERA walker] \
   #text(size: 10.5pt)[Resolved-rate control of a space arm that walks on the station]],
  [Robot Control Applications, SUPSI, fall 2026 \ Petar Neykov · Mattia Loi · Artem Starodubtsev])
#line(length: 100%, stroke: 0.5pt)

= 1. Introduction
The European Robotic Arm (ERA) works on the Russian module Nauka of the ISS: 11.3 m long,
7 joints, a gripper at both ends. It has no fixed base: it moves by _walking_, latching its free
gripper on a fixture of the station and then using that gripper as its new base. We built a
kinematic simulation of an ERA-like arm that walks on a 13 m cylindrical module, carries a cargo
box between pads, never touches the module, latches within 1 mm and handles unsuitable
postures, all with the control methods of the course.

= 2. Method
*Model.* A chain of elementary transforms with the Robotics Toolbox: roll--yaw--pitch, elbow,
pitch--yaw--roll (gripper 0.3 m, wrist 0.5 + 0.5 m, limbs 2 × 4.3 m), drawn at 1:10 in Swift.
At a base swap the chain is read backwards, so the robot does not move and only the joints
change: $q' = [q_6, -q_5, q_4, q_3, q_2, -q_1, q_0]$. Inverse kinematics is numerical
(Levenberg--Marquardt); the arm is redundant (7 joints for a 6D pose).

*Control.* Every action (step, pick, place) is *lift* 0.5 m straight up, *transfer* in joint space
(quintic profile) to a posture above the target found with inverse kinematics and checked for
clearance along the way, *approach* straight down and *latch*. Lift, approach and latch use
resolved-rate control of the full pose of the free gripper, every 5 ms:
$ dot(q) = J^+_"dls" (dot(x)^* + lambda e) + (I - J^+ J) dot(q)_0 $
with feedforward $dot(x)^*$ of a quintic reference, damped least squares only near a
singularity (manipulability below 0.04), and a joint speed limit of 0.5 rad/s that slows all
joints by the same factor, so the direction of the motion does not change.

*Unsuitable postures.* The joints have limits (our assumption, the real ones are not public):
rolls ±270°, yaws ±150°, pitches ±180°, and an elbow that bends one way only, from 30° to 160°
between the limbs, so the arm is never straight (its singularity). They still hold after a base
swap. Inverse kinematics takes its solutions inside them (a solution with the elbow bent the
other way becomes the same pose with rolls $+180°$ and the other joints negated); $dot(q)_0$ pushes a joint away
from a limit closer than 30°, in the null space, so the gripper does not move. A monitor checks
at every step the distance of boxes around the links from the module, the manipulability, the
joint margins and the error of each phase. Contact or a joint out of its limits stops the motion
(safe stop); if no transfer posture is clear, the arm lifts to a waypoint twice as high and
tries again.

*Planning.* A graph of the fixtures (an edge if the arm, standing on one, reaches the other
without touching the module) and of the cargo states; breadth-first search gives the route with
fewest actions. Every route is first run in a headless simulation: a failing action is blocked
and the search starts again.

= 3. Demo
`python main.py walk` draws 6--10 fixtures at random around the module and walks from one end to
the other; `python main.py cargo --random` moves a box between two pads; both play in Swift, on a NASA
model of the ISS with the module in the place of Nauka (@scene).

#grid(columns: (0.62fr, 1.38fr), gutter: 8pt,
  [#figure(image("figures/iss_swift.jpg", width: 100%),
    caption: [Swift: the module in the place of Nauka.]) <scene>],
  [#figure(image("/results/routing.png", width: 100%),
    caption: [Cargo mission (`report/mission.json`): route of the base (left) and of the box
    (right) on the unrolled module.]) <map>])

#figure(
  table(columns: (1.6fr, 0.7fr, 0.8fr, 1fr, 1fr, 1fr, 0.9fr),
    align: (left, center, right, right, right, right, center),
    table.header[Mission][Actions][Time][Latch error][Min. clearance][Joint margin][Higher wp.],
    [Walk, seed 1 (8 fixtures)], [2], [24.3 s], [0.07 mm], [28 mm], [3.3°], [0],
    [Walk, seed 3 (10 fixtures)], [2], [21.7 s], [0.18 mm], [30 mm], [19.7°], [0],
    [Walk, seed 5 (9 fixtures)], [3], [44.7 s], [0.21 mm], [30 mm], [28.3°], [1],
    [Walk, seed 8 (9 fixtures)], [5], [88.9 s], [0.58 mm], [30 mm], [11.1°], [3],
    [Cargo, 1 box (@map)], [4], [57.1 s], [0.56 mm], [20 mm], [12.0°], [1]),
  caption: [Missions (simulated time). Latch error: largest final position error of the latches.
  Clearance: boxes around the links from the module (the faces of the grippers are excluded).
  Higher wp.: higher waypoints taken because no transfer posture was clear.],
) <missions>

= 4. Plot analysis
#grid(columns: (1fr, 1fr), gutter: 8pt,
  figure(image("/results/gain/gain.png", width: 100%),
    caption: [E1. Left: lag $v slash lambda$ without feedforward, almost none with it.
    Right: error of a still reference decays as $|1 - lambda Delta t|^k$, diverges at
    $lambda Delta t = 2.1$.]),
  figure(image("/results/feedforward/feedforward.png", width: 100%),
    caption: [E2. One step with $lambda = 1$: feedforward cuts the lag of lift and approach from
    215 mm to 0.05 mm and the step from 14.0 s to 9.1 s.]),
  figure(image("/results/damping/damping.png", width: 100%),
    caption: [E3. Stretching the arm (null space off): near the straight elbow the pseudo-inverse asks
    8289 rad/s; our damping (only near the singularity) stays below 0.5 rad/s and keeps the
    0.06 mm accuracy of the pseudo-inverse elsewhere.]),
  figure(image("/results/noise/noise.png", width: 100%),
    caption: [E4. Noisy joints: open loop drifts (RMS 42.8 mm), closed loop stays at RMS
    8.2 mm (predicted 7.3 mm): only the closed loop can latch.]),
)

- *Gain and stability (E1).* Without feedforward the gripper lags $v slash lambda$ behind the
  reference (within 2 % for $lambda >= 2$); the discrete loop is stable only for
  $lambda Delta t < 2$, exactly as $e_(k+1) = (1 - lambda Delta t) e_k$ predicts.
- *Feedforward (E2).* Feedback alone reaches the latch 215 mm behind and needs 4.9 s to close
  it; with feedforward the latch is immediate (0.07 mm).
- *Singularities (E3).* Damping always on costs accuracy everywhere (up to 79 mm); damping only
  below a manipulability threshold keeps both bounded speeds and accuracy. Past the straight
  elbow no method can follow the path: the target is out of reach.
- *Unsuitable postures.* Without limits the missions took the rolls to ±280° and a pitch to 390°;
  now every joint stays inside its range (largest pitch 135°, elbow 20°--141°). The elbow limit
  removes postures, so the higher waypoint is needed: seed 8 takes it 3 times and walks in 5 steps.
  Past the straight elbow (E3) the real arm would already be stopped by its limit.

= 5. Conclusion
The arm walks and moves cargo on the module with every latch below 1 mm (0.07--0.58 mm), never
closer than 20 mm to the module and always inside its joint limits. The discrete-time model of
the course predicts lag, stability and noise almost exactly; feedforward is what makes 1 mm
latches fast. *Limits:* the joint limits are assumed; the null space changes little in our
missions (seed 8: joint margin 11.04° without it, 11.06° with it), since the choice of the inverse kinematics
solution already keeps the joints away from their limits; collisions are checked only with the
module, not with the rest of the station; the simulation is kinematic (no dynamics, no
flexibility of the 11 m arm).
