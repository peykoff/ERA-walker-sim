# Prompt for Claude in PowerPoint: final presentation (11 Dec 2026)

How to use it:

1. Open `report/Era_Walker.pptx` in PowerPoint (save a copy first), open Claude in the side panel
   and paste everything below the line.
2. Claude cannot insert pictures from your disk: it leaves a labelled placeholder for each one.
   Insert them yourself afterwards:
   - slide 5: `local/slides/routing-seed1.png`
   - slide 9: the new screen recording of `python main.py cargo --seed 1` (cut to about 1 min)
   - slide 11: `local/slides/gain.png`, `local/slides/feedforward.png`
   - slide 12: `local/slides/damping.png`, `local/slides/noise.png`
3. Rehearse with a timer: the target is 9 min 40 s.

What changed after the feedback on the intermediate presentation:
- Equations: every symbol defined with its size, frame and unit (slides 3, 6); only the equations
  we use; code where it is clearer (base swap, main loop, control loop).
- Controller: inputs and outputs, control law, how each gain was chosen, block diagram (slides 6, 7).
- Behaviour: state diagram of one action, when and why the base and the free gripper swap, and
  the pseudo-code of the main loop (slides 4, 5).

---

Update this deck (the intermediate presentation of 27/11/2026, 8 slides) into the final
presentation of our project. Keep the existing theme, layouts, fonts, colours, footer
("ERA Walker · SUPSI") and slide numbers. Change every date to 11/12/2026.

Rules:
- The talk lasts at most 10 minutes: 13 slides, with the target time of each one given below.
- Speaker notes go in the notes of each slide, never on the slide.
- Slide text short: at most 5 bullets, one line each. Numbers and symbols exactly as written here.
- Equations: use PowerPoint equations (or Cambria Math text), never pictures of equations.
- Code: in a box with a monospace font (Consolas or Courier New), light grey background, at
  least 12 pt, exactly as written here.
- Diagrams: draw them with PowerPoint shapes and arrow connectors (not SmartArt), in the colours
  of the theme, so that I can edit them.
- Where I write [IMAGE: ...], keep the existing picture if the slide has one that fits, otherwise
  add an empty placeholder box with that label so that I can insert the image myself.
- The structure asked by the course: introduction (1–3), method (4–8), demo (9), results and plot
  analysis (10–12), conclusion (13).

Where the new slides come from:

| New | From the old deck |
|---|---|
| 1 Title | slide 1 |
| 2 The real ERA and our goal | slide 2 + the "Goal" part of slide 4 |
| 3 Arm model and frames | slide 3 |
| 4 Behaviour of one action | the four steps of slide 4 + "Base swap" of slide 5 |
| 5 Main loop and planning | slide 6 |
| 6 Control law | "Control" of slide 5 |
| 7 Controller in the system | new |
| 8 Unsuitable postures | new (takes the place of "Safety" of slide 5) |
| 9 Demo | new, or the video of the old deck if there is one |
| 10 Results of the missions | slide 7 (the table is replaced) |
| 11, 12 Plot analysis | new |
| 13 Conclusion | slide 8 "Next steps" |

## Slide 1 — Title · 0:10
- Title: ERA Walker
- Subtitle: A walking 7-DoF arm from the ISS
- Robot Control Applications, SUPSI · Petar Neykov · Mattia Loi · Artem Starodubtsev
- Notes: "We simulated a robotic arm that walks on the space station, using the control methods
  of the course."

## Slide 2 — The real ERA and our goal · 0:35
Left column, "The real ERA":
- European Robotic Arm, on the Russian module Nauka since 2021
- 11 m, 7 joints, symmetric: a gripper at both ends
- No fixed base: it walks by latching its free end on a fixture, which becomes its new base
Right column, "Our goal":
- Walk between fixtures on a 13 m cylindrical module
- Move a cargo box from pad to pad
- Never touch the module, latch within 1 mm
- Recognise and handle unsuitable postures
Keep the ERA picture of the old slide 2.
- Notes: "ERA is the arm of Nauka. Its special feature is that it has no fixed base: it walks.
  Our goal: walk, move a cargo box, never touch the module, latch within one millimetre, and handle
  postures that are not suitable."

## Slide 3 — Arm model and frames · 0:40
Keep the 3D model / picture of the old slide 3. Next to it:
- Three frames: {W} world (the module) · {B} base = the latched gripper · {E} the free gripper
- Forward kinematics, a chain of elementary transforms (Robotics Toolbox):
  ᵂT_E(q) = ᵂT_B · Tz(a) Rz(q₀) Tz(b) Ry(q₁) Tz(c) Rx(q₂) Tz(L) Rx(q₃) Tz(L) Rx(q₄) Tz(c) Ry(q₅) Tz(b) Rz(q₆) Tz(a)
- Small legend under it: q ∈ ℝ⁷ joint angles [rad] · a = 0.3 m gripper · b = c = 0.5 m wrist ·
  L = 4.3 m limb → 11.2 m · drawn at 1:10 in Swift
- Joint limits (our assumption): rolls q₀, q₆ ±270° · yaws q₁, q₅ ±150° · pitches q₂, q₄ ±180° ·
  elbow q₃ 20°–150° (30°–160° between the limbs, bends one way only)
- Inverse kinematics: numerical, Levenberg–Marquardt; 7 joints for a 6D pose → redundant
- Notes: "The arm is a chain of elementary transforms from the base gripper {B} to the free
  gripper {E}. It is symmetric, so the same chain works from either end. It is redundant, so
  inverse kinematics has many solutions. The real joint limits of ERA are not public: these are
  ours. The elbow never gets straight, which also keeps the arm away from its singularity."

## Slide 4 — Behaviour of one action: who is the base, who moves · 1:00
Title: One action: a state machine
Draw a state diagram, left to right, with rounded boxes and arrows:
STANDING → LIFT → FIND POSTURE → TRANSFER → APPROACH → LATCH → (step only) BASE SWAP → back to STANDING
Under each box, small grey text:
- STANDING: base latched on a fixture
- LIFT: Cartesian, 0.5 m straight up
- FIND POSTURE: IK above the target, joint path checked for clearance
- TRANSFER: joint space, quintic profile
- APPROACH: Cartesian, straight down
- LATCH: until the pose error is below 1 mm
- BASE SWAP: free gripper becomes the base
Extra arrows:
- FIND POSTURE → LIFT, labelled "no clear posture: lift to 1.0 m (once)"
- From all moving states to a red box STOP, labelled "contact or joint out of limits";
  STOP → "planner blocks the action and replans" (see next slide)
Box at the bottom right, "When do base and free gripper swap?":
- Only in a step, and only after the latch: the free gripper is now fixed on the fixture
- The chain is re-rooted there: the Jacobian and IK must start from the end that does not move
- Pick and place: no swap, the box rides on the free gripper
Small code box next to it:
```python
def swap_base(self, fixture):
    q = self.q   # same robot, joints read from the other end
    self.q = [q[6], -q[5], q[4], q[3], q[2], -q[1], q[0]]
    self.base = fixture
```
- Notes: "Every step, pick or place goes through the same states. The motion is Cartesian only
  near the fixtures, and in joint space for the big transfer. The base and the free gripper swap
  only after a latch in a step: from that moment that gripper does not move, and the kinematic
  chain has to start from the end that does not move. The robot does not move at the swap: we
  read the joints from the other end, and the yaws change sign. If a state fails, the arm stops,
  and the planner decides what to do."

## Slide 5 — Main loop and planning: who decides what · 1:00
Title: The main loop: planner → walker → controller
Left half, a code box with the pseudo-code:
```text
route = BFS(graph, start, goal)           # planner: fewest actions
while route exists:
    run route in a headless simulation:
        for action in route:              # step(f) | pick(box) | place(box, pad)
            ok = walker.perform(action)   # the states of slide 4
            if not ok:
                block(action); route = BFS(...); next try
    if every action ok: play the route in Swift
```
Right half:
- Graph: an edge A → B if, standing on A, the arm reaches B with IK without touching the module
- Cargo: states (base, free gripper, box position) · walk: the seed places the fixtures; cargo: it picks the box and its goal
- The graph only says the end posture exists: the simulation says if the motion works
[IMAGE: local/slides/routing-seed1.png — route of the base and of the box on the unrolled module]
- Notes: "Three levels decide what the robot does. The planner decides which action comes next,
  with a breadth-first search on a graph. The walker decides the phases of one action, the state
  machine of the previous slide. The controller decides the joint speeds every 5 milliseconds.
  Every route is first run without the window: if an action fails, that edge is blocked and the
  search starts again."

## Slide 6 — Control law · 1:00
Title: Control law (lift, approach, latch)
Equation, big, at the top:
q̇ = sat( J⁺_dls (ẋ* + λ e) + (I − J⁺J) q̇₀ )
Under it, a table "Symbol | Meaning | Size, frame, unit":
| q̇ | joint speeds, the output | 7 × 1, rad/s |
| J = ᴱJ(q) | Jacobian of the free gripper | 6 × 7, in {E} |
| e | pose error of the reference from the gripper: position of ᴱT_ref and its roll-pitch-yaw | 6 × 1, in {E}, m and rad |
| ẋ* | speed of the reference (feedforward), turned into {E} | 6 × 1, m/s and rad/s |
| λ | feedback gain | 1/s |
| J⁺_dls = Jᵀ(JJᵀ + σ²I)⁻¹ | damped inverse; σ² > 0 only near a singularity | 7 × 6 |
| (I − J⁺J) q̇₀ | null space: moves the joints, not the gripper; q̇₀ pushes away from the limits | 7 × 1 |
| sat | if a joint is above 0.5 rad/s, all joints are slowed by the same factor | |
One line under the table: integration in Swift every Δt = 5 ms: q ← q + q̇ Δt · transfer phase
in joint space: q̇ = sat( ṡ Δq + λ (q* − q) ), q* = q₀ + s(t/T) Δq, s(u) = 10u³ − 15u⁴ + 6u⁵
- Notes: "This is the resolved-rate control of the course, on the full pose of the free gripper.
  All the vectors are in the frame of the gripper, because the toolbox gives the error and the
  Jacobian in that frame, and we turn the feedforward into it too. The sizes match: seven by six
  times six gives the seven joint speeds. The damping is zero far from a singularity, so there we
  have the exact pseudo-inverse. The null space term uses the seventh joint: it does not move the
  gripper. For the transfer we control the joints directly, along a quintic profile."

## Slide 7 — Controller in the system · 1:00
Title: Controller: inputs, outputs, gains
Top half, a block diagram drawn with shapes, left to right:
[Planner (BFS)] → action → [Walker (state machine)] → T_ref(t) → (Σ) → e → [λ] → (+) → v → [J⁺_dls(q)] → (+) → [sat 0.5 rad/s] → q̇ → [Arm in Swift: q ← q + q̇Δt] → q
- A block [d/dt of the reference] from T_ref(t) to the first (+), labelled ẋ*
- A block [null space (I − J⁺J) q̇₀] into the second (+), with input q
- Feedback line from q through [forward kinematics ᵂT_E(q)] back to (Σ), labelled T_E
- A block [Safety monitor] reading q, with a red dashed arrow back to the Walker labelled "stop"
- Label above the inner loop: "every 5 ms"; label above Planner and Walker: "once per action"
Inputs of the controller: T_ref(t), ẋ*(t), q · Output: q̇
Bottom half, a table "Gain | Value | How we chose it":
| λ | 1 /s | stable if λΔt < 2 (here 0.005); with feedforward the lag is already 0.05 mm (E1, E2) |
| Δt | 5 ms | step of the simulation |
| q̇_max | 0.5 rad/s | assumption for a slow space arm; the same factor on all joints keeps the direction |
| damping | σ² up to 0.05², below manipulability 0.04 | E3: constant damping either too little or loses up to 79 mm |
| null space | 1 /s, within 30° of a limit | acts only near a limit, otherwise zero |
| latch | Σ|e| < 10⁻⁴ (≈ 1 mm) | the 1 mm target of the goal |
- Notes: "The planner and the walker work once per action, the controller every 5 milliseconds.
  Its inputs are the reference pose and its speed from the walker, and the joint angles; its
  output is the seven joint speeds. The gain: the discrete model of the course says the loop is
  stable for lambda times delta t below two, and with feedforward a gain of one already gives a
  lag of a twentieth of a millimetre, so we did not need more. The damping values come from the
  singularity experiment. The safety monitor can stop the motion at any step."

## Slide 8 — Unsuitable postures · 0:45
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
- Notes: "We monitor, we prevent, we react. The number at the bottom is why we needed it: without
  limits the solver happily turned a joint more than a full turn."

## Slide 9 — Demo · 1:00
Title: Demo: a cargo mission in Swift
[VIDEO: new screen recording of `python main.py cargo --seed 1`]
One caption line: the module in the place of Nauka on a NASA model of the ISS; 1 box, 4 actions
(2 steps, pick, place), 50.4 s of simulated time
- Notes: "Here the arm walks to the box, picks it up and places it on its goal pad. Watch the
  states of every action and the base swaps." (Talk over the video; cut it to about one minute.)

## Slide 10 — Results of the missions · 0:30
Replace the old table with this one:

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
  and the joints stay inside their limits."

## Slide 11 — Plot analysis: gain and feedforward · 0:45
Two images side by side, one takeaway each:
[IMAGE: local/slides/gain.png] — "Lag = v/λ without feedforward; stable only if λ·Δt < 2"
[IMAGE: local/slides/feedforward.png] — "Feedforward: lag 215 mm → 0.05 mm, step 14.0 s → 9.1 s"
- Notes: "The discrete-time model of the course, e(k+1) = (1 − λΔt) e(k), predicts the lag and
  the stability limit almost exactly: at λΔt = 2.1 the error diverges. Feedforward removes the
  lag: without it the gripper arrives 215 mm late and needs almost five seconds to latch."

## Slide 12 — Plot analysis: singularities and noise · 0:45
Two images side by side, one takeaway each:
[IMAGE: local/slides/damping.png] — "Near the straight elbow the pseudo-inverse asks 8289 rad/s; damping only near it stays below 0.5 rad/s with the same accuracy"
[IMAGE: local/slides/noise.png] — "Noisy joints: open loop drifts (RMS 43 mm), closed loop stays at 8 mm (predicted 7.3)"
- Notes: "Damping always on costs accuracy everywhere, up to 79 mm; damping only near the
  singularity keeps both. With noise on the joints only the closed loop can latch."

## Slide 13 — Conclusion · 0:30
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

Total: about 9 min 40 s.

When you are done:
- Delete any slide of the old deck that is not listed above; the deck must have exactly 13 slides.
- Check every slide: no text out of its box, every arrow of the diagrams connected to its boxes,
  no "27/11/2026" left, no "Next steps" or "Results so far" left, slide numbers 1–13 in order.
- Tell me the list of placeholders I still have to fill.
