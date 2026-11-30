# experiments: comparisons of strategies

The course asks, as a minimum, for a task, a comparison of two strategies and an analysis.
Every file here is one comparison, on the walk (not on the cargo), and each one checks the
simulation against what the theory of the course predicts. They run without Swift
(`era/sim/`) and save the figure and the table in `results/<name>/`:

```bash
python -m experiments                     # all of them (about 40 s)
python -m experiments gain feedforward    # some of them
```

Together they justify, one piece at a time, the controller `q_dot = J#_damp (x_dot* + lambda e)`:

| # | File | Strategy A | Strategy B | What is measured | In the course |
|---|---|---|---|---|---|
| E1 | `gain.py` | different gains lambda | different lambda * dt | lag behind a moving reference (v / lambda); stability (lambda dt < 2) | exercises, step 3 |
| E2 | `feedforward.py` | feedback only | feedback + feedforward | lag in the lift and the approach, time and error of the latch, on one step | exercises, part 1 |
| E3 | `damping.py` | pseudo-inverse, fixed damping | damping only near a singularity (ours) | joint speeds asked, error, manipulability while the arm is stretched | `4_ManipulatorsInPython` |
| E4 | `noise.py` | open loop (lambda = 0) | closed loop (lambda = 1) | error with noisy joints, 5 runs | `6_RobotControl` |

`__init__.py` has what they share: `stand()` puts the arm on two fixtures (base at s = -6 m,
free gripper at s = -3 m) in the environment without Swift, and latches the free gripper
exactly, so that every experiment starts with no error. The controller is
`era.sim.log.LoggedController`: the controller of the walk, plus a log of every step.

## Results

| | Result |
|---|---|
| E1 | Feedback only, the largest lag follows v / lambda (188 mm at lambda = 0.5, 1.9 mm at 50); with the feedforward it is below 0.011 mm for every gain. Still reference: the error is 10 &middot; \|1 - lambda dt\|^k, it grows for lambda dt = 2.1. |
| E2 | Feedback only: 215 mm behind in the lift and in the approach, 4.9 s more to latch (0.995 mm, at the 1 mm threshold), 14.0 s for the step. With the feedforward: 0.05 mm and 1.6 mm, latched at once (0.066 mm), 9.1 s. |
| E3 | Pseudo-inverse: 0.056 mm far from the singularity, up to 8289 rad/s asked near it. Fixed damping: bounded speeds, but the error grows everywhere (0.98, 9.1, 79 mm for sigma^2 = 1e-4, 1e-3, 1e-2). Ours: 0.056 mm far from it and at most 0.47 rad/s. |
| E4 | Open loop: 43 mm RMS, 51-112 mm at the end (predicted 57 mm), it grows like a random walk. Closed loop: 8.2 mm RMS (predicted 7.3 mm), it stays bounded. |

The other comparisons planned at first (latch drift over many steps, reach, transfer in joint
space vs straight line, planning, whole task with the cargo) were left out: the four above
are the ones closest to the course.
