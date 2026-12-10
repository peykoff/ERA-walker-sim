# experiments: comparisons of strategies

The course asks, as a minimum, for a task, a comparison of two strategies and an analysis.
Every file here is one comparison, on the walk (not on the cargo), and each one checks the
simulation against what the theory of the course predicts. They run without Swift
(`era/sim/`) and save the figure and the table in `results/<name>/`:

```bash
python -m experiments                     # both (about 25 s)
python -m experiments gain                # one of them
```

Together they justify, one piece at a time, the controller `q_dot = J# (x_dot* + lambda e)`:

| # | File | Strategy A | Strategy B | What is measured | In the course |
|---|---|---|---|---|---|
| E1 | `gain.py` | different gains lambda | different lambda * dt | lag behind a moving reference (v / lambda); stability (lambda dt < 2) | exercises, step 3 |
| E2 | `noise.py` | open loop (lambda = 0) | closed loop (lambda = 1) | error with noisy joints, 5 runs | `6_RobotControl` |

`__init__.py` has what they share: `stand()` puts the arm on two fixtures (base at s = -6 m,
free gripper at s = -3 m) in the environment without Swift, and latches the free gripper
exactly, so that every experiment starts with no error. The controller is
`era.sim.log.LoggedController`: the controller of the walk, plus a log of every step.

## Results

| | Result |
|---|---|
| E1 | Feedback only, the largest lag follows v / lambda (188 mm at lambda = 0.5, 1.9 mm at 50); with the feedforward it is below 0.011 mm for every gain. Still reference: the error is 10 &middot; \|1 - lambda dt\|^k, it grows for lambda dt = 2.1. |
| E2 | Open loop: 43 mm RMS, 51-112 mm at the end (predicted 57 mm), it grows like a random walk. Closed loop: 8.2 mm RMS (predicted 7.3 mm), it stays bounded. |

The other comparisons planned at first (feedforward on a whole step, singularities:
pseudo-inverse vs damped inverse, latch drift over many steps, reach, transfer in joint space vs
straight line, planning, whole task with the cargo) were left out: the two above are the ones
closest to the course. E1 already compares feedback only with feedback + feedforward.
