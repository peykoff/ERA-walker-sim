"""ERA walker: an ERA-like arm that walks on a module of the space station.

model/    the world: arm (kinematic chain, inverse kinematics, change of base),
          station (module, fixtures, clearance), payload (cargo box)
control/  the course concepts: trajectory (moving references), controller (resolved-rate
          control, damped pseudo-inverse, feedforward, joint speed limit, null space), monitor
          (safety checks at every control step)
task/     the job: walker (step, pick, place), planner (graph, BFS),
          mission (plan, check, play), scenario (missions from a file or at random)
viz/      the output: scene (Swift), plots (matplotlib)
sim/      simulation without Swift and logs of the runs, for the experiments
"""
