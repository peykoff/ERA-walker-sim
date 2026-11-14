# Tracking moving targets: answers

Solutions, expected results and answers to the questions of `EXERCISES.md`.

The numbers below were obtained with the solution modules and the parameters of the scripts. With your own controller you may get slightly different numbers; in Part 2 they also depend on the random seed.

---

## Part 1: tracking a moving target with a manipulator

### Solution

```python
def compute_qdot(self, robot, x_des, x_dot_des):
    q = robot.q

    # Position error, from the forward kinematics k(q), in the frame of the robot base
    error = x_des - robot.fkine(q, include_base=False).t

    # Position Jacobian (rows 0:3, in the frame of the robot base) and its damped pseudo-inverse
    J = robot.jacob0(q)[0:3, :]
    J_pinv = damped_pseudoinverse(J, self.params.pinv_damping)

    # Cartesian velocity: feedback on the position error...
    x_dot = self.params.gain * error
    # ...plus, optionally, the velocity of the target (feedforward)
    if self.params.feedforward:
        x_dot = x_dot + x_dot_des

    # Joint velocities, then clip
    q_dot = self.clip_qd(J_pinv @ x_dot)
    return q_dot, error
```

### Expected results

Mean distance from the target after the first lap, as printed by the script ($\Delta t = 0.05$ s, 18 s of simulation):

| $\lambda$ [1/s] | $\sigma^2$ | orange plate [mm] | blue plate [mm] |
|---|---|---|---|
| 1.5 | 0.01 | 88.2 | 3.4 |
| 3 | 0.01 | 50.8 | 1.9 |
| 6 | 0.01 | 26.4 | 1.0 |
| 0 | 0.01 | 151.1 (the robot does not move) | 146.5 |
| 39 | 0.01 | 4.1 | 0.2 |
| 41 | 0.01 | 51.1 (unstable) | 51.0 (unstable) |
| 45 | 0.01 | 53.7 (unstable) | 53.5 (unstable) |
| 1.5 | 0.2 | 106.3 | 32.9 |

### Step 1: resolved-rate motion control of a moving target

1. No. After a transient of about 2 s (the time constant of the loop is $1/\lambda \approx 0.7$ s), the distance settles to a **constant** value of about 88 mm, instead of going to zero.
2. The end-effector stays **behind** the target (by about 35°), and follows a smaller circle with the same center (radius of about 0.12 m instead of 0.15 m). The command always points from the end-effector to the current position of the target, which has already moved ahead along the circle, so the end-effector "cuts the curve".

### Step 2: feedforward of the velocity of the target

1. The robot on the blue plate reaches the target in 2-3 s, and then stays within a few millimeters of it (3.4 mm vs. 88 mm), on the same circle.
2. Without feedforward, the commanded velocity is proportional to the error: if the end-effector were on the target, it would stop, while the target keeps moving. To move at the speed of the target, $\|\dot{\bm{x}}^\ast\| = R\omega \approx 0.16$ m/s, the controller **needs** an error of about $R\omega/\lambda$: the lag is the price for generating the velocity. With the feedforward, the velocity needed to follow the target is provided directly, the error dynamics becomes $\dot{\bm{e}} = -\lambda\bm{e}$, and the error goes to zero. (It is the same idea as the steady-state error of the P controller in the notebook `6_RobotControl`: there the integral term removes it, here we can do better, because we know the motion of the target in advance.)
3. With `gain = 0` the robot on the blue plate moves along a circle of the same size as the target, but the initial offset (about 150 mm between the end-effector at `qr` and $\bm{x}^\ast(0)$) is **never corrected**: the distance stays at about 146 mm for the whole simulation. This is the open loop of the notebook `6_RobotControl`. The feedforward does most of the work (it follows the motion), and the feedback corrects what the feedforward does not know: the initial offset, the discretization, the damping, any model error or disturbance. (The robot on the orange plate does not move at all, since its command is zero.)

### Step 3: the effect of the gain

See the table above.

1. No: the lag decreases (88, 51, 26 mm: doubling the gain roughly halves it), but it never vanishes, as long as $\lambda$ is finite.
2. Two small effects remain, and the feedback corrects both:
   - the **discretization**: the command is constant for $\Delta t$, while the target moves along a curve, so at each step the end-effector moves along the tangent and ends up slightly outside the circle (the same effect as the Euler integration in the notebook `5_UnicycleInPython`);
   - the **damping** (see step 4): the realized velocity is slightly smaller than the commanded one.

   Since they are corrected by the feedback, the residual error decreases with the gain (3.4, 1.9, 1.0 mm for $\lambda$ = 1.5, 3, 6).
3. With `gain = 45` both robots oscillate around their targets (about 54 mm), with the joint velocities saturated by `q_dot_limit` most of the time. In discrete time, the error evolves (approximately) as $\bm{e}_{k+1} = (1 - \lambda\Delta t)\,\bm{e}_k$: with $\lambda\Delta t < 1$ it decreases monotonically, with $1 < \lambda\Delta t < 2$ it changes sign at each step but still decreases, and with $\lambda\Delta t > 2$ it grows, i.e., the loop is **unstable**. With $\Delta t = 0.05$ s, the limit is $\lambda = 2/\Delta t = 40$ 1/s. In the simulation, $\lambda = 39$ still works (4.1 mm), while $\lambda = 41$ oscillates (51 mm): the oscillation stays bounded only because of the limit on the joint velocities. Moreover, on a real robot a high gain would also amplify the measurement noise, and would ask for large velocities as soon as the error is large.

### Step 4: the effect of the damping

1. The robot on the orange plate lags more (106 mm instead of 88 mm), and the robot on the blue plate loses most of the benefit of the feedforward (33 mm instead of 3 mm).
2. $\bm{J}\bm{J}_\text{damp}^+ = \bm{J}\bm{J}^\top(\bm{J}\bm{J}^\top + \sigma^2\bm{I})^{-1}$ is not the identity: along the direction of each singular value $s_i$ of $\bm{J}$, only the fraction $s_i^2/(s_i^2 + \sigma^2)$ of the commanded Cartesian velocity is realized. So the feedforward velocity is only partially realized, the feedback has to make up for the rest, and to do it it needs an error again. For the same reason, the effective gain of the feedback is smaller, and the robot on the orange plate lags more.

### Background (optional): how large is the lag?

Without feedforward, in steady state the end-effector runs on a circle of radius $R\cos\varphi$, behind the target by $\varphi = \tan^{-1}(\omega/\lambda)$, at a distance $R\sin\varphi = R\omega/\sqrt{\lambda^2+\omega^2}$ from it (85.9, 49.4, 25.8 mm for $\lambda$ = 1.5, 3, 6; the simulation gives slightly more because of the damping). For a slow target this is about $R\omega/\lambda$: the speed of the target divided by the gain.

### Common mistakes

- **Wrong sign of the error** ($\bm{k}(\bm{q}) - \bm{x}^\ast$): positive feedback, the end-effector runs away from the target until the joints reach their limits (in the simulation it ends up more than 1 m away from the target).
- **Feedforward multiplied by the gain**, i.e., $\lambda(\bm{e} + \dot{\bm{x}}^\ast)$: the feedforward is scaled by $\lambda$, and the end-effector is no longer on the target (with $\lambda = 1.5$ it runs too fast and leads the target by about 10°, at about 40 mm from it).
- **`robot.fkine(q).t` instead of `robot.fkine(q, include_base=False).t`**: `fkine` includes the base of the robot by default, i.e., it gives the position in the world frame, while `x_des` and `jacob0` are in the frame of the base. The bases of the two robots are moved by $\pm 0.5$ m along $y$, so each robot tries to reach a point 0.5 m away from its target. (Note that `jacob0` is always in the frame of the base: it does not include the rotation of the base.)
- **Full Jacobian** (`robot.jacob0(q)`, 6x7) with a 3D error: error on the shapes of the matrices.
- **Missing `clip_qd()`**: no visible effect with $\lambda \le 10$ (the velocities never reach the limit along this circle); it only matters for very high gains.
- **`np.linalg.pinv` instead of the damped pseudo-inverse**: it works (no singularities along this circle), with a slightly smaller residual error for the feedforward (about 2.4 mm instead of 3.4 mm).

---

## Part 2: cat and mouse

### Solution

```python
# UnicycleController
def go_to_point(self, current_state, goal_xy):
    x, y, theta = current_state[0], current_state[1], current_state[2]

    # Distance and direction of the goal
    delta_x = goal_xy[0] - x
    delta_y = goal_xy[1] - y
    distance = np.hypot(delta_x, delta_y)
    theta_goal = np.arctan2(delta_y, delta_x)

    # Heading error, wrapped in [-pi, pi]: the robot turns the shortest way
    heading_error = _wrap_angle(theta_goal - theta)

    # Proportional controllers
    v = self._k_v * distance
    omega = self._k_h * heading_error
    return self._clip(v, omega)

# Mouse
def compute_control(self, state):
    x, y = state[0], state[1]
    # New goal at the beginning, or when the current one has been reached
    if self._goal is None or np.hypot(self._goal[0] - x, self._goal[1] - y) <= self._goal_tol:
        self._goal = self.sample_goal()
    return self.go_to_point(state, self._goal)

def sample_goal(self):
    min_x, max_x, min_y, max_y = self._bounds
    return float(self._rng.uniform(min_x, max_x)), float(self._rng.uniform(min_y, max_y))

def sample_pose(self):
    x, y = self.sample_goal()
    return x, y, float(self._rng.uniform(-np.pi, np.pi))

# NaiveCat
def compute_control(self, state, mouse_xy):
    return self.go_to_point(state, mouse_xy)

# SmartCat
def estimate_mouse_velocity(self, mouse_xy):
    p = np.asarray(mouse_xy, dtype=float)[:2]
    if self._prev_mouse_xy is not None:
        # Finite difference of two consecutive measurements...
        v_raw = (p - self._prev_mouse_xy) / self._dt
        # ...filtered (alpha = 1: no filter): the filter is step 4
        self.mouse_velocity = self._alpha * v_raw + (1.0 - self._alpha) * self.mouse_velocity
    self._prev_mouse_xy = p
    return self.mouse_velocity

def predict_mouse_position(self, state, mouse_xy):
    p = np.asarray(mouse_xy, dtype=float)[:2]
    distance = np.hypot(p[0] - state[0], p[1] - state[1])
    tau = min(distance / self.max_linear_velocity, self._max_lookahead_time)
    return p + self.mouse_velocity * tau

def compute_control(self, state, mouse_xy):
    self.estimate_mouse_velocity(mouse_xy)
    self.aim_point = self.predict_mouse_position(state, mouse_xy)
    return self.go_to_point(state, self.aim_point)

def reset(self):
    self._prev_mouse_xy = None
    self.mouse_velocity = np.zeros(2)
    self.aim_point = None
```

### Expected results

30 games of 10 races for each row (`n_races = 10`, as in the script), with `seed` from 0 to 29:

| `scenario` | `filter_alpha` | median duration of a race | races won by the naive cat | races won by the smart cat | games of 10 races won |
|---|---|---|---|---|---|
| 1 | – | 6.6 s | 100% | – | – |
| 2 | 1 | 4.0 s | 31% | 69% | smart 25, naive 1, ties 4 |
| 3 | 1 | 4.9 s | 56% | 44% | naive 15, smart 7, ties 8 |
| 3 | 0.3 | 4.3 s | 30% | 70% | smart 26, naive 0, ties 4 |
| 3 | 0.1 | 4.3 s | 31% | 69% | smart 25, naive 2, ties 3 |
| 3 | 0.01 | 4.9 s | 21% | 79% | smart 29, naive 0, ties 1 |
| 3 | 0.005 | 5.4 s | 19% | 81% | smart 30, naive 0, ties 0 |

Both cats start each race from the same pose, and the mouse never appears closer than 1 m to it, so the only difference between the two cats is the controller. If the cats stayed where they caught the mouse instead, the races would not be fair: the cat that is in front at the end of a race would tend to stay in front in the next one.

**Wins and durations tell different things.** Since the two cats start together, a cat that is just a little better than the naive cat stays in front of it, on almost the same path, and wins most races. The number of wins says which cat is in front; the durations of the races say how fast the mouse is caught. For example, in scenario 2 a smart cat that aims less far ahead (maximum $\tau$ of 0.5 s instead of 3 s) wins more races (74% instead of 69%), but the races are longer (median 4.4 s instead of 4.0 s). The same happens with a strong filter (see the table) and with a missing $\Delta t$ (see the common mistakes).

### Step 2: the smart cat

1. The smart cat wins about 69% of the races (in 30 games of 10 races: 25 won, 1 lost, 4 ties), and the races are shorter (median 4.0 s, instead of 6.6 s in scenario 1, with the naive cat alone). Instead of following the path of the mouse, it cuts the corner and meets the mouse where it is going. It is the idea of the feedforward of Part 1, with an estimated velocity instead of a known one.
2. The prediction assumes that the mouse keeps moving straight with the same velocity: when the mouse picks a new goal, the prediction is wrong until the estimate catches up. Moreover, $\tau = d/v_{max}$ is only approximate (the cat has to turn first, and slows down close to the target), so the smart cat sometimes aims too far ahead, and the naive cat gets there first.
3. When the mouse jumps, $\bm{p}_k - \bm{p}_{k-1}$ is the jump (meters), so $\hat{\bm{v}}_k$ is tens of m/s for one step, and the aim point is meters away. `reset()` forgets $\bm{p}_{k-1}$, so the first estimate of a new race is zero. Without the filter the wrong estimate lasts a single step and has no visible effect on the results; with the filter it lasts several steps, with a small effect (with $\alpha = 0.3$, the smart cat wins 67% of the races instead of 70%).

### Step 3: measurement noise

1. The smart cat loses its advantage: it wins only 44% of the races (69% in scenario 2), and the races are longer (median 4.9 s instead of 4.0 s). The naive cat now wins slightly more races (56%): in 30 games of 10 races, the naive cat won 15, the smart cat 7, and 8 were ties. With a larger noise the naive cat wins clearly (with 15 cm, 71% of the races).
2. The noise on the position (10 cm) is small compared to the arena and to the catch distance (25 cm): the naive cat aims at a point about 10 cm away from the mouse, which changes its heading only a little (about 6° at 1 m from the mouse). The smart cat, instead, **differentiates** the position: the difference of two noisy positions divided by $\Delta t = 0.05$ s has a noise of about $\sqrt{2}\,\sigma/\Delta t \approx 2.8$ m/s on each axis, more than 5 times the speed of the mouse (0.5 m/s). The estimate $\hat{\bm{v}}_k$ is mostly noise, and it is multiplied again by $\tau$ (up to 3 s): the aim point jumps by meters at each step (look at the blue sphere), the heading command changes randomly, and the smart cat zigzags and loses time.
3. More noisy: the noise on $\hat{\bm{v}}_k$ is proportional to $1/\Delta t$, so halving $\Delta t$ doubles it. A faster controller is usually better, but not when it differentiates a noisy measurement.

### Step 4 (optional): filtering the velocity

1. With $\alpha = 0.3$ the smart cat wins again (about 70% of the races; in 30 games of 10 races, 26 won and 4 ties), and the races are short again (median 4.3 s).
2. The smaller $\alpha$, the smoother $\hat{\bm{v}}_k$ (the blue sphere stops jumping), but the slower it follows the changes of the velocity of the mouse: it takes about $\Delta t/\alpha$ seconds, i.e., 0.17 s for $\alpha = 0.3$, 0.5 s for $\alpha = 0.1$, 5 s for $\alpha = 0.01$. With $\alpha = 0.1$ the results are about the same as with 0.3 (69% of the races, median 4.3 s). With $\alpha = 0.01$ the blue sphere moves smoothly, but it lags: at the beginning of each race the estimate starts from zero and builds up slowly (after 2 s it is only about one third of the velocity of the mouse), and when the mouse picks a new goal the estimate needs seconds to turn. So the smart cat aims only a little ahead of the mouse. It still wins more races (79%), because it stays just in front of the naive cat, but it catches the mouse later (median 4.9 s instead of 4.3 s). With $\alpha \to 0$ the estimate stays at zero, and the smart cat becomes a naive cat (with $\alpha = 0.005$ the median is already 5.4 s). It is the usual trade-off of filtering a derivative (as for the derivative term of a PID): less noise, but more delay.

### Background (optional): how much the filter reduces the noise

The low-pass filter reduces the noise of the finite difference by a factor $\alpha/\sqrt{2-\alpha}$: 0.23 for $\alpha = 0.3$, 0.07 for $\alpha = 0.1$. With $\sigma = 10$ cm, the noise on $\hat{\bm{v}}_k$ goes from about 2.8 m/s to about 0.65 m/s ($\alpha = 0.3$) and 0.2 m/s ($\alpha = 0.1$) per axis (checked numerically).

### Common mistakes

- **Mouse that never picks a new goal**: it stops at its first goal ($v = k_v d \to 0$), and the cats catch it easily.
- **Missing $\Delta t$ in the finite difference**: the estimated velocity is 20 times too small, so the smart cat aims only a little ahead of the mouse. It is hard to spot from the wins: it wins even more races (85% in scenario 2), because it stays just in front of the naive cat, but the races are much longer (median 6.5 s instead of 4.0 s). Check the plot of the durations of the races, and that the blue sphere is clearly ahead of the mouse.
- **Not updating `self._prev_mouse_xy`**: the velocity is computed from the first position of the race, so it grows with time, and the blue sphere flies away from the mouse.
- **Missing `reset()`**: see question 3 of step 2; the effect is small, and only with the filter.
- **Not storing `self.aim_point`**: the blue sphere does not appear in Swift (the behavior of the cat does not change).
