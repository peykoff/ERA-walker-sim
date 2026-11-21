import numpy as np
import roboticstoolbox as rtb
import spatialgeometry as sg
import spatialmath as sm
import swift

from era_arm import SCALE, EraArm, mesh

ORANGE = (0.92, 0.41, 0.20, 1.0)

# The module: along x, 13 m long, radius 2.1 m, lifted above the floor of Swift
MODULE_RADIUS = 2.1 * SCALE
MODULE_HEIGHT = 0.6


LIFT_HEIGHT = 0.5 * SCALE       # How high the free gripper goes above a fixture before moving to the next one

W_DAMP = 0.04                   # Damped least squares: below this manipulability the damping starts (the walk stays above it,
LAMBDA_MAX = 0.05               # a straight arm is at 0), and how much damping there is at manipulability 0


def fixture(s):
    """Frame of a fixture on top of the module, s meters along it: z points out of the module."""
    return sm.SE3(s * SCALE, 0, MODULE_HEIGHT + MODULE_RADIUS)


def grasp(f):
    """Pose of the free gripper latched on fixture `f`: on it, facing it (z into the module)."""
    return f * sm.SE3.Rx(np.pi) #angle of approach to the target (radiants)


def pre_grasp(f):
    """Pose of the free gripper LIFT_HEIGHT above fixture `f`, facing it."""
    return f * sm.SE3(0, 0, LIFT_HEIGHT) * sm.SE3.Rx(np.pi)


def dls(J, v):
    """Joint speeds for the end-effector speed v, with the damped least squares inverse of J.

    Far from singularities it is the same as pinv(J) @ v. Near one (low manipulability w) it
    adds damping, so the joint speeds stay small instead of blowing up.
    """
    w = np.sqrt(abs(np.linalg.det(J @ J.T)))    # manipulability
    damping = 0.0
    if w < W_DAMP:
        damping = LAMBDA_MAX**2 * (1 - (w / W_DAMP)**2)
    return J.T @ np.linalg.solve(J @ J.T + damping * np.eye(6), v)


def move_to(env, arm, goal, gain=0.5, dt=0.005, max_time=30.0):
    """Move the free gripper to `goal` with resolved-rate control, online in Swift.

    At every step: read q, compute the error and q_dot, let Swift move the robot.
    Returns True if the gripper arrived, False if `max_time` (seconds) ran out first.
    """
    t = 0.0

    while t < max_time:
        v, arrived = rtb.p_servo(arm.fkine(arm.q), goal, gain=gain, threshold=0.001)

        if arrived:
            arm.qd = np.zeros(arm.n)    # stop the joints on the goal
            return True

        arm.qd = dls(arm.jacobe(arm.q), v)    # speed of the joints (rad/s)
        env.step(dt)
        t = t + dt

    arm.qd = np.zeros(arm.n)
    return False


def step(env, arm, from_fixture, to_fixture, gain=0.5, dt=0.005):
    """One step of the free gripper, from one fixture to the next one.

    lift:      up along the normal of the fixture it leaves
    transfer:  to above the next fixture, at the same height
    approach:  down along the normal, onto the next fixture
    Returns True if all the phases arrived.
    """
    phases = [
        ("lift", pre_grasp(from_fixture)),
        ("transfer", pre_grasp(to_fixture)),
        ("approach", grasp(to_fixture)),
    ]
    for name, goal in phases:
        print(name)
        if not move_to(env, arm, goal, gain=gain, dt=dt):
            print("time is over in the phase:", name)
            return False
    return True


def walk(env, arm, fixtures, base_index, free_index, gain=0.5, dt=0.005):
    """Walk along a row of fixtures, like an inchworm, until the end of the row.

    At every step the free gripper moves to the next fixture forward (skipping the one of the
    base), latches and becomes the base: one time the front gripper goes forward and the arm
    opens, the next time the back gripper catches up and the arm closes.
    `base_index` and `free_index` say on which fixtures the two grippers start.
    Returns True if the arm reached the end of the row.
    """
    n_steps = 0
    while True:
        target = free_index + 1
        if target == base_index:
            target = target + 1
        if target >= len(fixtures):
            print("end of the row after", n_steps, "steps")
            return True

        n_steps = n_steps + 1
        print("step", n_steps, ": free gripper from fixture", free_index, "to fixture", target)
        if not step(env, arm, fixtures[free_index], fixtures[target], gain=gain, dt=dt):
            return False

        # Change of base: the gripper just latched becomes the base, the old base the free gripper
        arm.swap_base(fixtures[target])
        free_index = base_index
        base_index = target


# region 3D meshes (vibe-coded)
# Lights on the side of the camera (the default ones of Swift light the other side)
center = np.array([0.0, 0.0, MODULE_HEIGHT])
lights = [
    swift.HemisphereLight(sky_color=(0.45, 0.45, 0.45), ground_color=(0.13, 0.13, 0.2)),
    swift.DirectionalLight(position=center + [1.0, 1.2, 1.25], target=center, intensity=1.35),
    swift.DirectionalLight(position=center + [-0.8, 1.2, -0.35], target=center, cast_shadow=False),
]
# endregion

env = swift.Swift()
env.launch(realtime=True, lights=lights)
env.set_camera_pose([0.75, 1.2, 1.45], [0.0, 0.0, 0.9])    # camera position, point it looks at

# region 3D meshes (vibe-coded with AI, outside the course)
# the module
env.add(mesh("module", sm.SE3(0, 0, MODULE_HEIGHT)))
# endregion

# five fixtures in a row on top of the module, 3 m apart (the module goes from -6.5 to 6.5 m)
fixtures = [fixture(-6.0), fixture(-3.0), fixture(0.0), fixture(3.0), fixture(6.0)]
for f in fixtures:
    env.add(sg.Cylinder(radius=0.3 * SCALE, length=0.05 * SCALE, pose=f, color=ORANGE))

# the arm, standing on the first fixture
arm = EraArm()
arm.base = fixtures[0]

# Start: the free gripper latched on the second fixture. Inverse kinematics only finds this
# starting posture (ikine_LM works in the frame of the base, so the goal is moved into it)
start = arm.ikine_LM(arm.base.inv() * grasp(fixtures[1]), q0=arm.qr, joint_limits=False, seed=0)
arm.q = start.q

env.add(arm)
# region 3D meshes (vibe-coded with AI, outside the course)
env.add(arm.base_gripper())
# endregion

# Resolved-rate control, online: at every step read q, compute q_dot, let Swift move the robot

dt = 0.005 #speed of update (looks like the framerate)
gain = 1 #speed of the robot (maybe to be updated)

# Walk to the end of the row: the base starts on fixture 0, the free gripper on fixture 1
walk(env, arm, fixtures, base_index=0, free_index=1, gain=gain, dt=dt)

env.hold()
