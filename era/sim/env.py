"""Environment that replaces Swift in the experiments.

Same interface used by the code (add, step(dt), sim_time, close): step(dt) moves every robot
by q = q + qd * dt, without opening a window, so that many runs are fast.

Not implemented yet: part of the base structure of the project.
"""
