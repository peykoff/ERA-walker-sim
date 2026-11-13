// Report of the ERA walker project.
// Compile from the folder era_walker (the figures are read from results/):
//     typst compile --root . report/report.typ

#set document(title: "ERA walker", author: "Group project, Robot Control Applications")
#set page(paper: "a4", margin: (x: 2.2cm, y: 2.2cm), numbering: "1")
#set text(size: 10.5pt, lang: "en")
#set par(justify: true)
#set heading(numbering: "1.1")
#set math.equation(numbering: "(1)")
#show heading.where(level: 1): set block(above: 1.4em, below: 0.8em)
#show figure.caption: set text(size: 9pt)
#show table.cell.where(y: 0): strong
#set table(stroke: (x, y) => if y == 0 { (bottom: 0.7pt) } else { (bottom: 0.3pt + luma(200)) }, inset: 5pt)

#let fig(path, caption, width: 100%) = figure(image(path, width: width), caption: caption)
#let todo(body) = text(fill: rgb("#d03b3b"))[[#body]]

#align(center)[
  #text(size: 18pt, weight: "bold")[ERA walker]
  #v(0.2em)
  #text(size: 12pt)[Resolved-rate control of a space arm that walks on the station]
  #v(0.6em)
  Robot Control Applications --- SUPSI, fall semester 2026 --- Prof. Antonio Paolillo \
  #todo[names of the group members]
]

#v(1em)
*Abstract.* We simulate a 7-joint arm inspired by the European Robotic Arm (ERA) of the
International Space Station. The arm has a gripper at both ends and walks on a cylindrical
module: it latches its free gripper on a fixture and then uses it as its new base. It also moves
a payload by relaying it between fixtures. The free gripper is controlled with closed-loop
resolved-rate control of its full pose. Seven experiments compare the behavior of the
controller with simple predictions: the lag $v slash lambda$ and the stability limit
$lambda Delta t < 2$, the effect of feedforward, damping near a singularity, open vs closed loop
with noisy joints, errors that pile up over many steps, the reach of the arm, and joint-space vs
Cartesian transfers. Every prediction is confirmed by the simulation, except one (experiment 5)
whose failure taught us where the error of a walking robot really comes from.

= Introduction

ERA was launched with the Russian module Nauka and docked to the station on 29 July 2021. It is
11.3 m long, has 7 joints (three at each wrist and one elbow), reaches 9.7 m and positions its
tip within 5 mm @esa @wiki. Its two ends are identical: either end can hold a fixture
("base point") of the station and act as the base, so the arm moves around the station by
walking from fixture to fixture.

Our goals are:
+ a kinematic model of an ERA-like arm and of the module it walks on;
+ a controller that makes the free gripper reach a fixture accurately enough to latch;
+ missions: a walk of several steps and the transport of a payload;
+ an analysis of the controller, where each experiment isolates one concept of the course and
  compares the simulation with a prediction.

The project is a kinematic simulation in Python with the Robotics Toolbox, Spatial Math and Swift.
`python main.py` runs one mission, `python experiments.py` runs all the experiments of this
report and saves its figures.

= Model

== The arm

The arm is written as a sequence of elementary transforms (@tab-dims):
$ T(q) = T_z (a) R_z (q_1) T_z (b) R_y (q_2) T_z (c) R_x (q_3) T_z (L) R_x (q_4) T_z (L)
         R_x (q_5) T_z (c) R_y (q_6) T_z (b) R_z (q_7) T_z (a) $
that is roll, yaw and pitch at each wrist, and a pitch elbow. The chain is symmetric, total
length $2(a + b + c + L) = 11.2$ m. The pose of the base in the world changes at every step, so
it is not stored in the robot: every function takes it as an argument, $T_"tip" = T_"base" T(q)$,
and the Jacobian computed by the toolbox in the base frame is rotated into the world frame.

#figure(
  table(columns: 5, align: (left, center, center, center, center),
    table.header[Segment][$a$ (gripper -- roll)][$b$ (roll -- yaw)][$c$ (yaw -- pitch)][$L$ (limb)],
    [Length [m]], [0.3], [0.5], [0.5], [4.3]),
  caption: [Dimensions of the model (approximate, chosen to match the 11.3 m of ERA).],
) <tab-dims>

*Base swap.* When the free gripper latches, it becomes the new base. The posture is the same,
seen from the other end: the joints are read in reverse order and the three pitch joints change
sign, because the new base frame is the old tip frame turned by $180 degree$ about $x$:
$ q' = (q_7, q_6, -q_5, -q_4, -q_3, q_2, q_1), quad T'_"base" = T_"base" T(q) R_x (pi). $

== The station

The module is a cylinder of radius 2.1 m and length 13 m (the size of Nauka) along the world
$x$ axis. A fixture is placed by $(s, phi)$: $s$ meters along the axis and $phi$ degrees around
it. Its frame has $z$ along the outward normal and $x$ along the axis. A gripper holding the
fixture has the opposite $z$ axis: $T_"gripper" = T_"fixture" R_x (pi)$. The distance between the
arm and the module is computed on points every 0.25 m along the arm, without the last 0.6 m at
each end (the grippers touch the module by design).

= Control

== Control law

The free gripper must arrive on a fixture with the right position and the right orientation,
so the task is the full pose (6D) and $J$ is the $6 times 7$ geometric Jacobian:
$ dot(q) = "clip"(J^\# (dot(x)^* + lambda e)), quad e = mat(p^* - p; theta bold(u)) $ <eq-law>
where $theta bold(u)$ is the axis--angle of the rotation $R^* R^T$ that brings the gripper onto
the reference, $dot(x)^*$ the velocity of the reference (feedforward, can be switched off),
$J^\# = J^dagger$ the pseudo-inverse or $J^T (J J^T + sigma^2 I)^(-1)$ the damped one, and
clip limits each joint to 0.05 rad/s. Default: $lambda = 1 "s"^(-1)$, $Delta t = 0.1$ s.

== Actions

Stepping, picking the payload and placing it are the same motion of the free gripper towards a
pose, in three phases:
+ *Lift*: straight line of 0.5 m along the normal of the fixture at 3 cm/s, tracked with @eq-law.
+ *Transfer*: straight line in joint space to the posture above the target, with the fastest joint
  at 0.04 rad/s and a joint-space P loop. The posture is chosen among several inverse-kinematics
  solutions (Levenberg--Marquardt from different seeds): we keep those whose path stays 0.3 m
  clear of the module and whose posture on the target has $"cond"(J) <= 50$, and take the one
  that moves the joints the least.
+ *Approach*: straight line onto the target at 3 cm/s, tracked with @eq-law, then 3 s still on the target.
Then the gripper latches (step: base swap), grasps the payload (pick) or releases it (place).
All references move at constant speed, as in the exercises of the course. The arm needs both
grippers to walk, so it cannot walk while it holds the payload: a long transport is a relay
(place it ahead, walk, pick it again).

== Simulation

The simulation is kinematic: the joints integrate the commanded speed, $q_(k+1) = q_k + Delta t
dot(q)_k$, and the station does not move. To study errors we keep apart what is true and what
the controller knows: the joints may not follow the command exactly (noise on $dot(q)$), the
encoders may be noisy (noise on the measured $q$), and the latch may or may not pull the gripper
exactly onto the fixture. The controller always takes its new base from the map of the station.

= Missions

@tab-missions sums up the two default missions and @fig-scene shows the walk. With perfect
joints every action ends within 0.001 mm and $0.000 degree$ of the target. The replay in Swift
shows the arm with 3D models made in Blender, alone or on a model of the ISS where Nauka is
(@fig-iss).

#figure(
  table(columns: 3, align: (left, center, center),
    table.header[][Walk (5 steps)][Payload relay (8 actions)],
    [Error at every latch], [0.001 mm, $0.000 degree$], [0.001 mm, $0.000 degree$],
    [Tracking error during the motion], [below 0.8 mm], [below 0.9 mm],
    [Minimum clearance arm -- module], [0.33 m], [0.35 m],
    [Max $"cond"(J)$ in the Cartesian phases], [27], [27],
    [Fastest joint / speed limit], [0.8], [0.8],
    [Total time], [8.0 min], [9.0 min],
    [Payload displacement], [--], [8.2 m]),
  caption: [Default missions: `python main.py` and `python main.py --carry`.],
) <tab-missions>

#fig("/results/walk_scene.png", [The default walk: five steps from $phi = 90 degree$ to
$phi = -90 degree$. Darker = later.]) <fig-scene>

#fig("figures/iss_swift.jpg", [Replay in Swift (`--iss`): our module docked where Nauka is, at
real proportions, with the arm walking on it.], width: 62%) <fig-iss>

= Experiments

All the numbers below are printed by `python experiments.py` and saved in
`results/experiments/summary.txt`.

== Gain: lag and stability

*Question.* How does the gain $lambda$ change the tracking of a moving reference, and how high
can it go?

*Prediction.* Without feedforward, in discrete time
$e_(k+1) = (1 - lambda Delta t) e_k + v Delta t$. The error settles where the feedback alone
produces the speed of the reference: $e_infinity = v slash lambda$. With feedforward the
reference speed is given directly and $e_infinity approx 0$. With a still reference
$e_k = (1 - lambda Delta t)^k e_0$: the loop is stable only if $|1 - lambda Delta t| < 1$, i.e.
$lambda Delta t < 2$ (here $lambda < 20 "s"^(-1)$).

*Result.* @fig-gain. Lift of 0.5 m at $v = 3$ cm/s. Without feedforward the error at the end of
the lift is $v slash lambda$ within 2 % for every gain (e.g. 29.90 mm against 30 mm at
$lambda = 1$; the 2 % at $lambda = 0.25$ is because the lift is too short to settle completely).
With feedforward it is 600 times smaller (0.05 mm at $lambda = 1$, from the linearization). The
decay from 10 mm follows $(1 - lambda Delta t)^k$ to four digits: after 3 s, 0.4239 mm at
$lambda Delta t = 1.9$ and 175.6 mm against 174.5 mm predicted at $lambda Delta t = 2.1$ (where
the error grows).

#fig("/results/experiments/1_gain.png", [Left: error at the end of the lift against the gain.
Right: still reference 10 mm away, error over the samples for four values of
$lambda Delta t$.]) <fig-gain>

== Feedforward on a full step

*Question.* Does the feedforward matter for latching, given that the gripper stays still for 3 s
on the target before latching?

*Prediction.* Without feedforward the gripper lags $v slash lambda = 30$ mm behind the reference
during lift and approach. When the approach reference stops, the lag decays as
$0.9^k$: after the 30 samples of the hold, $30 dot 0.9^30 = 1.27$ mm remain, and reaching 1 mm
needs 3.2 s, longer than the hold.

*Result.* @fig-feedforward. Without feedforward: lag 29.9 mm in lift and approach, 1.269 mm at
the latch (exactly the prediction). With feedforward: 0.05 mm and 0.01 mm of lag, 0.000 mm at the
latch. The real ERA positions its tip within 5 mm: without feedforward we would use a quarter of
this budget only because of the lag. A longer hold would fix it, but every step would be slower.

#fig("/results/experiments/2_feedforward.png", [Error of the free gripper during one step,
$lambda = 1$. In the grey band (transfer) the error is that of the joint-space loop, which has
its own feedforward.]) <fig-feedforward>

== Singularity and damping

*Question.* What happens when the arm is stretched, and what does the damped pseudo-inverse change?

*Prediction.* With $J = U Sigma V^T$ the pseudo-inverse gives
$dot(q) = sum_i 1 / s_i bold(v)_i bold(u)_i^T dot(x)$: when the smallest singular value
$s_"min" -> 0$ the joint speeds explode. The damped inverse uses $s_i / (s_i^2 + sigma^2)$
instead of $1 / s_i$: the speeds stay below $norm(dot(x)) slash (2 sigma)$, but only the
fraction $s_i^2 slash (s_i^2 + sigma^2)$ of the asked velocity is realized, so the gripper falls
behind even where the arm is fine. The elbow is straight (a singularity) when the two pitch joints
are $2L = 8.6$ m apart; the arm cannot reach farther than $2c + 2L = 9.6$ m between its yaw
joints (the real ERA: 9.7 m).

*Test.* The base stands at $s = -4$ m; the free gripper follows a straight line 0.5 m above the
module, at 5 cm/s, from $s = -1$ to $s = 5.8$ m. Joint speed limit on.

#figure(
  table(columns: 6, align: center,
    table.header[$sigma^2$][$min s(J)$][max $|dot(q)|$ asked][bound $norm(dot(x)) slash 2 sigma$][max error, $s < 4$ m][max error],
    [0 (pinv)], [0.000], [4747 rad/s], [--], [0.13 mm], [1437 mm],
    [0.001], [0.000], [3.76 rad/s], [40.6 rad/s], [0.17 mm], [1970 mm],
    [0.01], [0.002], [1.40 rad/s], [8.3 rad/s], [0.52 mm], [1211 mm],
    [0.1], [0.002], [0.37 rad/s], [1.6 rad/s], [3.79 mm], [598 mm]),
  caption: [Experiment 3: straight line until the elbow is straight.],
) <tab-damping>

*Result.* @tab-damping and @fig-damping. The elbow becomes straight 8.63 m from the base
(prediction 8.6 m), well before the reach limit. With the pseudo-inverse the asked speeds go
above 4000 rad/s after the singularity and the arm chatters. The damping keeps them below the
bound in every case. Far from the singularity it costs accuracy (0.13 mm $->$ 3.79 mm with
$sigma^2 = 0.1$). The large errors start at $s approx 4.2$ m, 0.4 m _before_ the singularity:
there the speed needed to follow the line exceeds the joint limit (0.05 rad/s), the speeds are
clipped and the gripper falls behind. Near a singularity the joint limit, not the inverse, is
what fails first. The strongest damping ($sigma^2 = 0.1$) reduces the worst error (from 1.4 m to 0.6 m) but cannot follow a
line the arm cannot follow: to go past, the posture must change (yaw joints), which is a planning
problem, not a control one. This is why our transfers are planned in joint space (experiment 7).

#fig("/results/experiments/3_damping.png", [Error, fastest asked joint speed and smallest
singular value of $J$ along the line.]) <fig-damping>

== Noisy joints: open loop vs closed loop

*Question.* How much does feedback help when the joints do not follow the command exactly?

*Prediction.* Noise $n_k$ of standard deviation $sigma = 0.002$ rad/s on each joint speed (4 % of
the limit). Closed loop: $e_(k+1) = (1 - lambda Delta t) e_k - Delta t J_"pos" n_k$, a stationary
process with
$ "RMS"(e) = sigma norm(J_"pos")_F sqrt(Delta t / (lambda (2 - lambda Delta t))). $
Open loop ($lambda = 0$, feedforward only, also in the transfer): the joint errors add up as a
random walk, $"RMS"(e) = sigma norm(J_"pos")_F sqrt(Delta t thin tau)$, with $tau$ the time since
the start of the action (the latch resets the base). Along the walk
$norm(J_"pos")_F approx 6.8$ m.

*Result.* @fig-noise. Closed loop: RMS error 3.00 mm, predicted 3.14 mm; at the five latches
1.0--3.5 mm. Open loop: errors grow during each action, 13--56 mm at the latches of one run;
the RMS over 8 more runs is 27--64 mm, predicted 33--43 mm. The open-loop prediction is right
in order of magnitude but not better than a factor 2: 8 runs are few for a statistic, and it
uses an average $norm(J_"pos")_F$ for all postures. Only the closed loop can latch: a 5 cm error
is ten times the accuracy of the real ERA.

#fig("/results/experiments/4_noise.png", [Error during the default walk with noisy joints. Dashed:
predictions.]) <fig-noise>

== Errors over many steps

*Question.* A walking robot uses its last latch as its new base. Do the errors pile up step after
step?

*First prediction (wrong).* We expected the error to grow if the new base is computed with the
forward kinematics (dead reckoning), and to stay bounded if it is taken from the map of the
station. A first version of the code compared the two: they gave almost the same error. The
reason is that the controller closes the loop on _its own estimate_ of the gripper: at the latch
that estimate is on the target, so the dead-reckoned base is the target itself, up to the noise
of one sample.

*Second prediction.* What matters is what the latch does. If it pulls the gripper exactly onto
the fixture (as the real ERA latches do with base points), the error of a step is forgotten at the
next latch. If it does not, the true base is wherever the gripper arrived, its error moves the
next step, whose own error adds to it: a random walk that grows at least like $sqrt(N)$ (faster,
because a small error of orientation of the base moves the gripper by the length of the arm).

*Test.* Encoder noise of $10^(-4)$ rad, 16 steps around the module (two full turns, fixtures
every $45 degree$ alternating $s = plus.minus 2$ m), 4 runs each.

*Result.* @fig-drift. Aligning latch: 0.16 mm at the first steps and 0.19 mm at the last ones,
no growth. Non-aligning latch: from 0.22 mm to 0.80 mm, growing like $N^(0.69)$, and after
16 steps the true base is 0.81 mm away from its fixture. The base points of the station are
therefore part of the control loop: they reset the error at every step.

#fig("/results/experiments/5_drift.png", [Error at each latch over 16 steps. Thin lines: single
runs; thick: mean of 4 runs.], width: 80%) <fig-drift>

== Reach from one base

*Question.* Which fixtures can the free gripper hold from a given base?

*Prediction.* Holding a fixture straight, both yaw joints are $a + b = 0.8$ m above their fixture,
so along the same line the reach is at most $2c + 2L = 9.6$ m, and beyond $2L = 8.6$ m only with
the elbow almost straight (badly conditioned). On the opposite side of the module the arm must go
around it.

*Test.* Base at $phi = 90 degree$ on a 26 m long module (no ends), fixtures every 0.5 m and
$15 degree$ (984 fixtures). For each: inverse kinematics from 15 seeds, keep the solutions clear
of the module by 0.3 m and the best $"cond"(J)$.

*Result.* @fig-reach. 580 fixtures can be held well, 14 only near a singularity, 205 only with
the arm through the module, 185 are out of reach. Along $phi = 90 degree$ the good fixtures go
from 1 m to 8.5 m from the base, as predicted (8.6 m), and solutions with a straight elbow exist
up to 9.5 m. The band around $phi = -90 degree$ (the far side) is mostly unreachable without
touching the module, except close to the base where the arm can reach around. This map is what a
planner would use to choose the next fixture. The map is computed with random seeds: a few
isolated grey cells are seeds that missed a good solution. All the random numbers, including the
restarts of the inverse kinematics, come from fixed seeds, so the map is the same at every run.

#fig("/results/experiments/6_reach.png", [Fixtures that the free gripper can hold from a base
at $phi = 90 degree$ (black square).]) <fig-reach>

== Joint-space vs Cartesian transfer

*Question.* Why plan the transfer in joint space rather than move the gripper along a straight line?

*Prediction.* A straight line is the shortest path for the gripper, but the controller only
controls the gripper: the rest of the arm (and the redundant degree of freedom) goes where the
pseudo-inverse sends it, possibly into the module or near a singularity. A straight line between
two points 0.5 m above fixtures $45 degree$ apart also passes 0.2 m closer to the module than its
ends (the sagitta of the chord).

#figure(
  table(columns: 7, align: center,
    table.header[Transfer][Time][Min clearance][Max $"cond"(J)$][Max $|dot(q)|$/limit][Gripper path][Joint motion],
    [Joint space], [4.9 min], [0.33 m], [10 557], [0.8], [36.1 m], [44.5 rad],
    [Cartesian line], [8.6 min], [0.07 m], [63], [29.2], [28.1 m], [47.7 rad]),
  caption: [Experiment 7: the five transfers of the default walk.],
) <tab-transfer>

*Result.* @tab-transfer and @fig-transfer. The straight line is 22 % shorter for the gripper but
the joints move more, the transfers take 75 % longer (the asked joint speeds reach 29 times the
limit and are clipped), and in two steps the arm passes 7 and 9 cm from the module (the joint
planner keeps 0.33 m). The joint-space transfer goes through badly conditioned postures
($"cond" = 10^4$) but that does not matter: there the Jacobian is not inverted. Cartesian
control is needed only where the path of the gripper matters, near the fixtures.

#fig("/results/experiments/7_transfer.png", [Clearance and conditioning during the default walk,
with the two kinds of transfer.]) <fig-transfer>

= Course concepts

#figure(
  table(columns: 2, align: (left, left),
    table.header[Concept of the course][Where it is used],
    [Forward kinematics with elementary transforms], [`EraArm` (model, `fkine`)],
    [Geometric Jacobian], [`EraArm.jacobian`, rotated into the world frame],
    [Closed-loop resolved-rate control], [`PoseController`, lift and approach],
    [Feedforward of the reference velocity], [`PoseController`, experiments 1--2],
    [Proportional gain, lag $v slash lambda$], [experiment 1],
    [Discrete-time stability $lambda Delta t < 2$], [experiment 1],
    [Pseudo-inverse, damped pseudo-inverse], [`PoseController.inverse`, experiment 3],
    [Singularities, condition number, singular values], [logged at every sample, experiments 3, 6, 7],
    [Joint speed limit (clipping)], [`PoseController.clip`, experiment 3],
    [Open vs closed loop with noisy joints], [experiment 4],
    [Numerical inverse kinematics (Levenberg--Marquardt)], [`Walker.postures`, experiments 6--7],
    [Redundancy (7 joints for a 6D task)], [several IK solutions of the same pose, the planner picks one],
    [Simulation loop $q arrow.l q + Delta t dot(q)$, constant-speed references], [`Walker.line`, `Walker.joint_move`],
    [Visualization with Swift], [`SwiftWalkReplay`]),
  caption: [Concepts of the course used in the project.],
) <tab-used>

*Concepts of the course that we do not use.*
- _Null-space projection of a secondary task_ $(I - J^dagger J) dot(q)_0$. A first version used it
  to push the arm away from the module, but it changed nothing useful and was removed. Here the
  redundancy is used by choosing among several inverse-kinematics solutions instead. Experiment 7
  shows where it would help: during a Cartesian transfer, to keep the arm away from the module.
- _Position-only control_ ($3 times 7$ Jacobian): latching needs the orientation too.
- _Comparison of several robots side by side in Swift_: not needed, the experiments compare runs
  in the plots.
- Dynamics, torque and force control are not part of the course and are not used.

*Things outside the course* (necessary for this problem, or not about control):
- the orientation error as axis--angle, for the 6D task;
- the base swap of a walking arm;
- orientation that turns at constant speed in a Cartesian transfer (`SE3.interp`, experiment 7 only);
- the distance between the arm and the module, and the choice of the transfer posture (clearance
  and conditioning);
- the noise models (encoders, latch) and the statistics of the predictions of experiments 4--5;
- the 3D models made with Blender and the model of the ISS, used only for the replay.

= Limitations

- Kinematics only: no dynamics, no flexibility of the limbs, no latch mechanics. The joints follow
  the commanded speed (up to the noise of experiment 4).
- Dimensions and speeds are approximate; no joint limits and no self-collision check.
- The clearance ignores the last 0.6 m at each end of the arm, and only our module is an obstacle:
  the rest of the ISS is drawn in the replay but the controller does not know it.
- The transfer posture is chosen among a few random inverse-kinematics solutions: the best one
  can be missed (isolated cells of @fig-reach).
- Experiment 4 uses one run for the figure and 9 runs for the statistics; experiment 5 uses 4.

= Contributions

#todo[Fill in who did what.]
#table(columns: 3, align: left,
  table.header[Member][Part][Files],
  todo[name], [Model, station, visualization], [`era/arm.py`, `era/station.py`, `era/viewer.py`, `blender/`],
  todo[name], [Control and missions], [`era/controller.py`, `era/walker.py`, `era/payload.py`, `main.py`],
  todo[name], [Experiments and analysis], [`experiments.py`, `era/plotting.py`, this report])

#bibliography("refs.yml", style: "ieee")
