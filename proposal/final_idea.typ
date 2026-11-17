// Final project idea. Compile from the repository folder:   typst compile --root . proposal/final_idea.typ

#set document(title: "ERA Walker: final project idea", author: ("Petar Neykov", "Mattia Loi"))
#set page(paper: "a4", margin: 2.2cm, numbering: "1")
#set text(size: 11pt, lang: "en")
#set par(justify: true)
#set heading(numbering: "1.")
#set table(stroke: 0.5pt, inset: 5pt)

#align(center)[
  #text(size: 16pt, weight: "bold")[ERA Walker: final project idea] \
  Robot Control Applications, SUPSI, fall 2026 \
  Petar Neykov, Mattia Loi
]

= Idea

The European Robotic Arm (ERA) works on the outside of the International Space Station. It has
7 joints and a gripper at both ends, and it moves by "walking": it latches its free gripper onto a
fixture of the station and then uses that gripper as its new base.

We will simulate an ERA-like arm on a cylindrical module and use it for a loco-manipulation task:
a payload is placed on a fixture that the arm cannot reach, so the arm first has to walk to it with
a sequence of steps, then pick it up and place it on a goal fixture.

= Task

+ *Walk.* The arm takes steps until the payload is within reach. A step is: lift the free gripper,
  move it above the next fixture, lower it onto the fixture, latch, swap base and tip.
+ *Pick and place.* The arm grasps the payload and puts it on the goal fixture.
+ *Relay.* The arm cannot walk while it holds the payload. If the goal is too far, it puts the
  payload down on a fixture in between, takes a step, and picks it up again.

The next fixture is chosen with a simple rule: among the fixtures the arm can reach from its current
base, the one that brings it closest to the payload (or to the goal).

The task is successful if the payload ends on the goal fixture, every latch is reached within about
1 mm, and the arm never touches the module.

= Robot model

None of the robots in the Robotics Toolbox is symmetric with a gripper at both ends, so we will write
the kinematic chain ourselves with elementary transforms (ETS) and the toolbox `Robot` class. The
toolbox then gives forward kinematics, the Jacobian, inverse kinematics and the Swift visualization.

The chain is roll, yaw, pitch, elbow, pitch, yaw, roll, with two limbs of about 4.3 m and a total
length of about 11 m, close to the real ERA. After every step the base and the tip are swapped: the
joints are read in the reverse order (the pitch joints change sign) and the new base is the gripper
that has just latched.

The module is a cylinder of about 13 m by 4.2 m, with fixtures on its surface.

= Control

The controller will run online in Swift: at every time step it reads the joint angles, computes the
joint velocities and Swift moves the robot by one step.

*Lift and approach* (moving away from a fixture and onto the next one) use closed-loop resolved-rate
control of the pose of the free gripper:
$ dot(q) = J^+ (dot(x)^* + lambda e) $
where $e$ is the position and orientation error, $dot(x)^*$ the velocity of the reference
(feedforward) and $lambda$ the gain. Near singularities we will use the damped pseudo-inverse, and
the joint speeds are limited.

*Transfer* (the large motion between two fixtures) is done in joint space, towards a posture found
with inverse kinematics. The arm is redundant, so we choose the solution that keeps the arm away from
the module.

= Experiments

#table(columns: (auto, 1fr),
  [1. Gain], [Error with different gains $lambda$; stability of the discrete-time loop.],
  [2. Feedforward], [Error at the latch with and without feedforward.],
  [3. Singularities], [Stretching the arm: pseudo-inverse vs damped pseudo-inverse.],
  [4. Noise], [Noisy joints: open loop vs closed loop.],
  [5. Many steps], [Does the latching error grow as the arm walks?],
  [6. Reach], [Which fixtures the arm can reach from one base.],
  [7. Transfer], [Joint-space transfer vs a straight line of the gripper.],
  [8. Whole task], [Number of steps, time and final error for payloads at different distances.],
)

= Course concepts

Forward kinematics (ETS), Jacobian, resolved-rate control, feedforward, gain and stability,
pseudo-inverse and damped pseudo-inverse, singularities, redundancy, joint speed limits, open vs
closed loop, inverse kinematics, Swift.

Outside the course: the orientation error, the base swap and the choice of the steps.

= Visualization

Swift, with the arm drawn as simple cylinders, and plots of the errors. Optionally, a more detailed
3D model of the arm made with the help of an AI tool, outside the scope of the course (we asked if
this is acceptable; if not, we keep the cylinders).
