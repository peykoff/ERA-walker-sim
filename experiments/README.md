# experiments: comparisons of strategies

**Base structure**: the files are placeholders, not implemented yet. Names and contents can
still change.

The course asks, as a minimum, for a task, a comparison of two strategies and an analysis.
Every file here is one comparison. They will run without Swift (`era/sim/`) and save data
and figures in `results/<name>/`:

```
python -m experiments gain feedforward    # some of them
python -m experiments                     # all of them
```

| # | File | Strategy A | Strategy B | What is measured |
|---|---|---|---|---|
| E1 | `gain.py` | different gains lambda | different time steps dt | error, stability of the loop |
| E2 | `feedforward.py` | feedback only | feedback + feedforward | lag during the motion, error at the latch |
| E3 | `damping.py` | pseudo-inverse | damped pseudo-inverse | joint speeds and error near a singularity |
| E4 | `noise.py` | open loop | closed loop | error with noisy joints |
| E5 | `drift.py` | latch that aligns the gripper | latch that does not | latching error over many steps |
| E6 | `reach.py` | - | - | fixtures that can be held from one base |
| E7 | `transfer.py` | joint space | straight line of the gripper | time, clearance, joint motion |
| E8 | `planning.py` | greedy (closest fixture, as in the proposal) | breadth-first search | number of steps, success, planning time |
| E9 | `whole_task.py` | - | - | steps, time and final error for cargo at different distances |

E1-E7 were done in v1 (branch `main`, `experiments.py`, numbers in
`results/experiments/summary.txt`): they can be ported, and their numbers used to check ours.
