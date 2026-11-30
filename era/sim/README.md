# era/sim: simulation without Swift

The experiments need many runs and the data of every control step. Swift opens a browser
window and is slower, so they use:

| File | Content |
|---|---|
| `env.py` | `Env`: the same interface as Swift used by the code (`add`, `step(dt)`, `sim_time`, `close`). `step(dt)` moves every robot by `q = q + qd * dt`, as Swift does; with `noise` > 0 it adds `w ~ N(0, noise^2)` rad to every joint (notebook `6_RobotControl`) |
| `log.py` | `LoggedController`: the `Controller` of the walk, unchanged, that also writes at every step of the Cartesian phases (`follow`, `move_to`): time, phase, distance from the reference [mm], largest joint speed asked before the speed limit, manipulability. `array(field, phase)` reads it back |

The transfer (`follow_joints`, in joint space) is not logged: it has no Cartesian reference.
