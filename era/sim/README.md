# era/sim: simulation without Swift

Base structure: the files are there but not implemented yet.

The experiments need many runs and the data of every control step. Swift opens a browser
window and is slow, and today only the latch errors are kept. This folder will hold:

| File | Content |
|---|---|
| `env.py` | an environment with the same interface as Swift (`add`, `step(dt)`, `sim_time`, `close`): `step(dt)` moves every robot by `q = q + qd * dt` |
| `log.py` | the log of a run: time, phase, error, manipulability, joint speeds, clearance |

v1 (branch `main`) had a log (`WalkLog` in `era/walker.py`): it can be a starting point.
