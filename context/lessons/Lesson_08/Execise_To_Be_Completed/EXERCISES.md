# Tracking moving targets

## Objective and outline

In the notebooks, the targets of our controllers were **fixed**: a point to reach, or a sequence of points. In these exercises the target **moves**, and the controller has to follow it, not just reach it.

We will see that the feedback controllers of the notebooks always lag behind a moving target, and how to remove this lag with a **feedforward** term. Then, in a game of cat and mouse, we will try to predict where a moving target is going, and see what happens when its position is measured with some noise.

These exercises are not notebooks: they are Python **scripts** and **modules**. The scripts are given, and you complete only the controllers.

## Table of contents

- How the exercises are organized
- Part 1: tracking a moving target with a manipulator
  - Exercise: resolved-rate motion control of a moving target
  - Exercise: feedforward of the velocity of the target
  - Exercise: the effect of the gain
  - Exercise: the effect of the damping
- Part 2: cat and mouse
  - Exercise: the mouse and the naive cat
  - Exercise: the smart cat
  - Exercise: measurement noise
  - Exercise (optional): filtering the velocity

---

## How the exercises are organized

Each exercise is made of two files:

| file | what it does | do you modify it? |
|---|---|---|
| the **script**, e.g. `arm_tracking.py` | builds the world: launches Swift, creates the robots and the targets, runs the simulation loop, logs the data and plots the results | only the parameters at the top of its `main()` function |
| the **module**, e.g. `arm_controller.py` | contains the controller: from what the robot senses and the reference, it computes the commands | yes: complete the parts marked `# IMPLEMENT` |

In terms of the _Sense-Think-Act_ paradigm: the script simulates the robot ("Act") and its sensors ("Sense"), while the module is the "Think" part. At each iteration of the simulation loop, the script calls the controller and applies the commands it returns to the robot.

To run an exercise, activate the `rca-venv` virtual environment and run the script from its folder, e.g.:

```bash
python arm_tracking.py
```

Swift opens in a browser tab. At the end of the simulation, the main results are printed in the terminal and the plots are saved in a PNG file in the same folder (e.g., `arm_tracking.png`).

_Hint_: the parts to complete return dummy values, so the scripts run even before you complete the controller (the robots just do not do anything useful). Run the script once before starting, to see the scene.

---

## Part 1: tracking a moving target with a manipulator

In the notebook `4_ManipulatorsInPython` (exercise "joint-space vs. Cartesian-space motion") we asked ourselves which approach we would use if the target were moving, e.g., an object on a conveyor belt. Let's try it.

The target moves at constant speed along a circle in the $y$-$z$ plane, in front of the Panda, with center $\bm{c} = (0.5, 0, 0.4)$ m and radius $R = 0.15$ m, doing a lap every $T = 6$ s:

$$
\bm{x}^\ast(t) = \bm{c} + R \begin{bmatrix} 0 \\ \cos \omega t \\ \sin \omega t \end{bmatrix}, \qquad \omega = \frac{2\pi}{T}
$$

Its velocity is the time derivative of the position:

$$
\dot{\bm{x}}^\ast(t) = R\,\omega \begin{bmatrix} 0 \\ -\sin \omega t \\ \cos \omega t \end{bmatrix}
$$

Both are already implemented in the class `CircleTrajectory`, at the top of the script `arm_tracking.py` (methods `position(t)` and `velocity(t)`).

The script `arm_tracking.py` simulates two Pandas, both starting from `qr`, each one tracking its own target (the red sphere; the grey dots show the circle):

- the robot on the **orange plate** uses the controller with `feedforward=False`;
- the robot on the **blue plate** uses the same controller, with the same gain, but with `feedforward=True`.

The side panel of Swift shows the distance of each end-effector from its target. At the end, the script prints the mean distance from the target after the first lap, and plots the distance over time and the paths of the end-effectors in the $y$-$z$ plane.

In all the exercises of this part, you complete the method `compute_qdot()` of the class `ArmTrackingController`, in `arm_controller.py`. At each step, it receives the robot, the desired position $\bm{x}^\ast(t_k)$ and the desired velocity $\dot{\bm{x}}^\ast(t_k)$, both expressed in the frame of the robot base, and returns the joint velocities $\dot{\bm{q}}_k$ and the position error $\bm{x}^\ast(t_k) - \bm{k}(\bm{q}_k)$.

### Step 1: resolved-rate motion control of a moving target

Implement the resolved-rate motion control of the end-effector position, as in the notebooks `4_ManipulatorsInPython` and `6_RobotControl`, with the damped pseudo-inverse of the Jacobian:

$$
\dot{\bm{q}}_k = \lambda \bm{J}_\text{damp}^+(\bm{q}_k)\,\big(\bm{x}^\ast(t_k) - \bm{k}(\bm{q}_k)\big), \qquad \bm{J}_\text{damp}^+ = \bm{J}^\top(\bm{J}\bm{J}^\top + \sigma^2\bm{I})^{-1}
$$

For now, ignore the parameter `feedforward`: the two robots will behave in the same way.

_Hint_: you need `robot.fkine(q, include_base=False).t`, `robot.jacob0(q)[0:3, :]`, the function `damped_pseudoinverse()`, the parameters in `self.params` (`gain` is $\lambda$, `pinv_damping` is $\sigma^2$) and the method `self.clip_qd()`. The robots of the script are not at the origin of the world: with `include_base=False`, the forward kinematics gives the position of the end-effector in the frame of the robot base, the same frame as `x_des` and as the Jacobian `robot.jacob0(q)`.

_Questions_:

1. With a fixed target (notebook `4_ManipulatorsInPython`), the distance from the target goes to zero. Does it here? Look at the plot of the distance over time.
2. Watch the robots in Swift and look at the plot of the paths in the $y$-$z$ plane. Is the end-effector ahead of or behind the target? Which path does it follow?

### Step 2: feedforward of the velocity of the target

In the notebook `6_RobotControl` we compared two strategies:

- **open loop**: apply the planned Cartesian velocity $\bm{\nu}$, without checking the results;
- **closed loop**: feed back the error $\bm{x}^\ast - \bm{k}(\bm{q})$.

Here we know in advance how the target moves, so we can **combine** the two. The velocity of the target, $\dot{\bm{x}}^\ast(t_k)$, is applied in open loop (it is called **feedforward**), and the feedback corrects what the feedforward does not anticipate:

$$
\dot{\bm{q}}_k = \bm{J}_\text{damp}^+(\bm{q}_k)\,\big(\dot{\bm{x}}^\ast(t_k) + \lambda\,(\bm{x}^\ast(t_k) - \bm{k}(\bm{q}_k))\big)
$$

Add the feedforward term to your controller, only when `self.params.feedforward` is `True`, and run the script again.

_Questions_:

1. Compare the two robots: the distance from the target after the first lap, and the paths in the $y$-$z$ plane.
2. Why does the robot on the orange plate always stay behind the target? (_Hint_: when the end-effector is exactly on the target, which velocity does the controller without feedforward command? Which velocity would be needed?)
3. Set `gain = 0` at the top of `main()`, i.e., feedforward only. What happens to the robot on the blue plate? Why do we need both terms? (Restore `gain = 1.5` afterwards.)

### Step 3: the effect of the gain

Run the script with `gain` equal to 1.5, 3 and 6, and fill in the table with the mean distances from the target printed at the end:

| $\lambda$ [1/s] | orange plate [mm] | blue plate [mm] |
|---|---|---|
| 1.5 | | |
| 3 | | |
| 6 | | |

_Questions_:

1. Does a higher gain remove the lag of the robot on the orange plate? What happens to the distance when you double the gain?
2. The distance of the robot on the blue plate is small, but not exactly zero. Why? Does it depend on the gain? (_Hint_: as in the notebook `6_RobotControl`, the command is kept constant for $\Delta t$ seconds, while the target moves along a curve.)
3. Then, why not use a very high gain? Try `gain = 45`: what happens?

### Step 4: the effect of the damping

Restore `gain = 1.5`, set `pinv_damping = 0.2` and run the script again.

_Questions_:

1. What happens to the two robots? Compare the distances with the ones of the previous exercise.
2. Why? (_Hint_: the velocity of the end-effector actually realized by the joint velocities $\dot{\bm{q}} = \bm{J}_\text{damp}^+\, \dot{\bm{x}}$ is $\bm{J}\dot{\bm{q}} = \bm{J}\bm{J}_\text{damp}^+\, \dot{\bm{x}}$. Is $\bm{J}\bm{J}_\text{damp}^+$ the identity matrix?)

---

## Part 2: cat and mouse

Three unicycle robots play a game of cat and mouse in a square arena of 5 x 5 m:

- the **mouse** (red) wanders around: it goes to a random goal inside the arena, then it picks a new one, and so on;
- the **naive cat** (orange) drives toward the position of the mouse;
- the **smart cat** (blue) drives toward the point where the mouse is going.

The script `cat_and_mouse_game.py` is the referee. A **race** ends as soon as a cat gets closer than 25 cm to the mouse: that cat wins the race. Then the next race starts: the mouse jumps to a new random pose, and the cats go back to the starting position, which is the same for both of them. At the end of the game (`n_races` races, set at the top of `main()`), the script prints how many races each cat won, and plots two charts: the number of races won by each cat, and the duration of each race (the time the winner needed to catch the mouse), colored by winner, with its median. The axes of the plots are the same in all the scenarios (see below), so you can compare the plots of the different scenarios side by side. The cats are a bit faster than the mouse (0.6 m/s vs. 0.5 m/s).

The cats may not know exactly where the mouse is: at each step they **measure** its position $(x, y)$, as a real robot would do with a camera or a LiDAR which can carry an error.

The game has three **scenarios**: select them with the parameter `scenario` at the top of `main()`, in `cat_and_mouse_game.py`:

| `scenario` | robots | measured position of the mouse |
|---|---|---|
| 1 | mouse, naive cat | exact |
| 2 | mouse, naive cat, smart cat | exact |
| 3 | mouse, naive cat, smart cat | with noise |

Steps 1, 2 and 3 below use the scenarios 1, 2 and 3; the optional step 4 uses the scenario 3 again.

In all the exercises of this part, you complete the module `unicycle_controllers.py`. All the robots use the same controller of the notebooks `5_UnicycleInPython` and `6_RobotControl` to drive toward a point $(x^\ast, y^\ast)$:

$$
v = k_v \sqrt{(x^\ast-x)^2 +(y^\ast-y)^2}, \qquad \omega = k_h (\theta^\ast - \theta)
$$

with the heading error $\theta^\ast - \theta$ wrapped into $[-\pi, \pi]$.

### Step 1: the mouse and the naive cat

With `scenario = 1` at the top of `main()`, complete in `unicycle_controllers.py`:

1. the method `go_to_point()` of the base class `UnicycleController`, with the controller above;
2. the class `Mouse`: the methods `compute_control()`, `sample_goal()` and `sample_pose()`;
3. the method `compute_control()` of the class `NaiveCat`: drive toward the measured position of the mouse.

_Hint_: `Mouse`, `NaiveCat` and `SmartCat` are child classes of `UnicycleController`, so they can all use `self.go_to_point()`.

### Step 2: the smart cat

The naive cat drives toward where the mouse is **now**, but by the time it gets there, the mouse has moved. The smart cat aims at where the mouse **will be**. To do that, it must use the velocity of the target; this time, however, the velocity is not known. We can **estimate** it from two consecutive measurements of the position $\bm{p}$ of the mouse:

$$
\hat{\bm{v}}_k = \frac{\bm{p}_k - \bm{p}_{k-1}}{\Delta t}
$$

Where will the mouse be when the cat gets there? Let $(x, y)$ be the current position of the cat, and $\bm{p}_{m,k} = (x_{m,k},\, y_{m,k})$ the measured position of the mouse. The distance between them is

$$
d = \sqrt{(x_{m,k} - x)^2 + (y_{m,k} - y)^2}
$$

Moving at the cat maximum velocity $v_{max}$ (0.6 m/s), the cat needs about

$$
\tau = \frac{d}{v_{max}}
$$

seconds to cover this distance. In the meantime, if it keeps moving with the same velocity, the mouse moves by $\hat{\bm{v}}_k\tau$. So the smart cat drives toward the **predicted position** of the mouse:

$$
\bm{p}^\ast = \bm{p}_k + \hat{\bm{v}}_k\,\tau
$$

For example, if the mouse is $d = 1.2$ m away, the cat needs $\tau = 1.2 / 0.6 = 2$ s: if the mouse moves at 0.5 m/s along $x$, the cat aims 1 m ahead of it along $x$. As the cat gets closer, $d$ and $\tau$ decrease, and $\bm{p}^\ast$ moves back toward the mouse.

$\tau$ is only an estimate (the cat has to turn first, and the mouse changes direction when it picks a new goal), but it is recomputed at each step, with the new measurements. To avoid predicting too far in the future, limit $\tau$ to `max_lookahead_time` (3 s).

Complete the methods of the class `SmartCat`: `estimate_mouse_velocity()`, `predict_mouse_position()`, `compute_control()` and `reset()`. Then set `scenario = 2` and run the script.

_Hint_: in Swift, the blue sphere shows where the smart cat aims (`self.aim_point`).

_Questions_:

1. Which cat wins more races? Why? Compare the duration of the races with scenario 1: are the races shorter?
2. Why does the smart cat not win all the races?
3. The script calls the method `reset()` of each cat at the beginning of each race. Why does the smart cat need it? (_Hint_: what happens to $\hat{\bm{v}}_k$ when the mouse jumps to a new pose?)

### Step 3: measurement noise

Real sensors are not perfect. As we did for the joints of the manipulator in the notebook `6_RobotControl`, let's add some noise to the position of the mouse measured by the cats:

$$
\bm{p}^{meas}_k = \bm{p}_k + \bm{w}_k, \qquad \bm{w}_k \sim \mathcal{N}(\bm{0}, \sigma^2 \bm{I}), \quad \sigma = 0.1 \text{ m}
$$

The noise is already implemented in the script: set `scenario = 3` and run it. In Swift, the small red sphere shows where the cats see the mouse.

_Questions_:

1. Compare with scenario 2: what happens to the advantage of the smart cat? Look at the wins and at the durations of the races.
2. Why does the noise affect the smart cat much more than the naive cat? (_Hint_: compare the noise on the position of the mouse, 10 cm, with the noise on the estimated velocity $\hat{\bm{v}}_k$: what happens when you divide the difference of two noisy positions by $\Delta t = 0.05$ s? Watch the blue sphere in Swift.)
3. If the cats ran their controllers faster (smaller $\Delta t$), would the estimate $\hat{\bm{v}}_k$ be more or less noisy?

### Step 4 (optional): filtering the velocity

The finite difference $(\bm{p}_k - \bm{p}_{k-1})/\Delta t$ is the same operation as the derivative term of the PID controller of the notebook `6_RobotControl`: the derivative of a noisy signal is very noisy. A common solution is to **filter** it. A simple low-pass filter mixes the new finite difference with the previous estimate:

$$
\hat{\bm{v}}_k = \alpha\,\frac{\bm{p}_k - \bm{p}_{k-1}}{\Delta t} + (1-\alpha)\,\hat{\bm{v}}_{k-1}, \qquad 0 < \alpha \le 1
$$

With $\alpha = 1$ there is no filter. Add the filter to `estimate_mouse_velocity()`, keep `scenario = 3`, set `filter_alpha = 0.3` at the top of `main()`, and run the script.

_Questions_:

1. Which cat wins now?
2. Try also `filter_alpha` equal to 0.1 and 0.01. How does the blue sphere move? Compare the wins and the durations of the races. What do you expect if $\alpha$ gets very close to 0? 
