"""
Simulation of the walk: the arm moves its free gripper from fixture to fixture and swaps its
base after every latch. It can also pick a payload and place it on another fixture.

Every action (step, pick, place) has three phases:
  0. lift     - straight line of 0.5 m away from the fixture, along its normal  (Cartesian, closed loop)
  1. transfer - to the point above the target                                 (joint space)
  2. approach - straight line onto the target, then a short hold              (Cartesian, closed loop)

The gripper can only latch if it arrives straight, so lift and approach are Cartesian. The
transfer is a large motion where only the end points matter, so it is planned in joint space:
among several inverse-kinematics solutions we keep the one whose path stays clear of the
station and moves the joints the least. All references move at constant speed.

The arm cannot walk while it holds a payload (it needs both grippers to walk), so a long
transport is a relay: place the payload ahead, walk, pick it again.

Everything is kinematic: the joints are integrators (q += dt * q_dot) and the station is fixed.
What the controller knows is kept apart from what is true, to study the errors:
- the joints do not follow the command exactly (`joint_noise_std`, actuators);
- the joints are measured with noise (`sensor_noise_std`, encoders);
- after a step the controller takes the pose of its new base from the map of the station (the
  fixture). The latch pulls the gripper onto the fixture, so that is also the true new base,
  unless `latch_aligns` is False: then the gripper stays where it arrived and the small error
  of every latch is carried into the next steps.
"""

from dataclasses import dataclass

import numpy as np
import spatialmath as sm

from .controller import ControllerParams, PoseController, orientation_error, pose_error

PHASES = ["lift", "transfer", "approach"]


def wrap(angle):
    """Angle(s) brought into [-pi, pi)."""
    return (angle + np.pi) % (2 * np.pi) - np.pi


def is_new(q, found):
    """True if the posture q is not (almost) equal to one of the postures in `found`."""
    for other in found:
        if np.allclose(q, other, atol=1e-2):
            return False
    return True


@dataclass
class WalkConfig:
    dt: float = 0.1                    # [s]
    lift: float = 0.5                  # [m] length of the lift and of the approach
    cart_speed: float = 0.03           # [m/s] speed of the lift and of the approach
    transfer: str = "joint"            # "joint", or "cartesian" (straight line, for comparison)
    joint_speed: float = 0.04          # [rad/s] speed of the fastest joint in a joint-space transfer
    transfer_cart_speed: float = 0.05  # [m/s] speed of a Cartesian transfer
    joint_gain: float = 1.0            # [1/s] feedback gain of the joint-space transfer
    settle: float = 3.0                # [s] hold on the target before latching
    min_clearance: float = 0.3         # [m] wanted distance between the arm body and the station
    max_cond: float = 50.0             # wanted cond(J) on the target
    joint_noise_std: float = 0.0       # [rad/s] noise on the joint speeds (actuators)
    sensor_noise_std: float = 0.0      # [rad] noise on the measured joints (encoders)
    latch_aligns: bool = True          # the latch pulls the gripper exactly onto the fixture
    n_ik_seeds: int = 12               # random starting points of the inverse kinematics


class WalkLog:
    """Everything recorded during a walk."""

    def __init__(self):
        # one entry per sample
        self.t = []
        self.q = []
        self.q_dot_demand = []       # asked by the control law, before the limit
        self.x = []                  # free gripper position (world)
        self.err_pos = []            # [m] true pose - reference
        self.err_rot = []            # [rad]
        self.clearance = []          # [m] arm body - station
        self.cond = []               # condition number of J
        self.phase = []              # 0, 1, 2 (see PHASES)
        self.step = []               # index of the action
        self.payload = []            # 4x4 pose of the payload (if there is one)
        self.payload_clearance = []  # [m] payload - station while carried, else nan
        # one entry per action
        self.kinds = []              # "step", "pick" or "place"
        self.bases = []              # true base pose during the action
        self.targets = []            # fixture reached by the action
        self.latch_pos_mm = []       # true error when latching
        self.latch_rot_deg = []

    def array(self, name):
        """One of the lists above, as a numpy array."""
        return np.asarray(getattr(self, name))

    def __len__(self):
        return len(self.t)


class Walker:
    def __init__(self, arm, station, params=None, config=None, payload=None, seed=0):
        if params is None:
            params = ControllerParams()
        if config is None:
            config = WalkConfig()
        self.arm = arm
        self.station = station
        self.params = params
        self.config = config
        self.controller = PoseController(arm, params)
        self.rng = np.random.default_rng(seed)
        self.payload = payload
        self.q = np.zeros(arm.N_JOINTS)   # true joints
        self.base = sm.SE3()              # true base
        self.base_est = sm.SE3()          # base used by the controller
        self.t = 0.0
        self.log = WalkLog()

    # ------------------------------------------------------------------ sensing and distances
    def measure(self):
        """Joints as read by the encoders."""
        sigma = self.config.sensor_noise_std
        if sigma > 0:
            return self.q + self.rng.normal(0.0, sigma, len(self.q))
        return self.q.copy()

    def clearance(self, q, base):
        """Distance between the body of the arm and the station."""
        distances = self.station.distance(self.arm.body_points(q, base))
        return float(distances.min())

    def payload_clearance(self, q, base):
        """Distance between the carried payload and the station."""
        pose = self.payload.pose_when_held(self.arm.fkine(q, base))
        distances = self.station.distance(self.payload.points(pose))
        return float(distances.min())

    @property
    def carrying(self):
        """True while the free gripper holds the payload."""
        if self.payload is None:
            return False
        return self.payload.held

    # ------------------------------------------------------------------ postures (controller's view)
    def cond(self, q):
        """Condition number of the Jacobian in the posture q."""
        J = self.arm.jacobian(q, self.base_est)
        return float(np.linalg.cond(J))

    def postures(self, T_world, q_ref):
        """Several inverse-kinematics solutions of the same gripper pose, each written close to q_ref."""
        # starting points: q_ref, q_ref with the first roll turned by +-180 degrees, random ones
        roll = np.zeros(self.arm.N_JOINTS)
        roll[0] = np.pi
        seeds = [q_ref, q_ref + roll, q_ref - roll]
        for _ in range(self.config.n_ik_seeds):
            seeds.append(q_ref + self.rng.uniform(-np.pi, np.pi, self.arm.N_JOINTS))

        found = []
        for seed in seeds:
            sol = self.arm.ikine(T_world, self.base_est, seed)
            if not sol.success:
                continue
            q = q_ref + wrap(sol.q - q_ref)
            if is_new(q, found):
                found.append(q)
        return found

    def path_clearance(self, q0, q1, n=25):
        """Smallest clearance (arm, and payload if carried) along the straight joint-space path."""
        worst = np.inf
        for s in np.linspace(0.0, 1.0, n + 1):
            q = q0 + s * (q1 - q0)
            worst = min(worst, self.clearance(q, self.base_est))
            if self.carrying:
                worst = min(worst, self.payload_clearance(q, self.base_est))
        return worst

    # ------------------------------------------------------------------ setup
    def start(self, base_fixture, tip_fixture):
        """Start with one gripper on each fixture, in a posture clear of the station and far from singularities."""
        self.base = base_fixture
        self.base_est = base_fixture
        q_guess = np.array([0, 0, 0.8, -1.6, 0.8, 0, 0.0])
        candidates = self.postures(tip_fixture * self.arm.FLIP, q_guess)
        if len(candidates) == 0:
            raise ValueError("the two start fixtures cannot be reached together")

        # keep the postures clear of the station (all of them if none is)
        safe = []
        for q in candidates:
            if self.clearance(q, self.base) >= self.config.min_clearance:
                safe.append(q)
        if len(safe) == 0:
            safe = candidates

        # take the one farthest from a singularity
        best = safe[0]
        best_cond = self.cond(best)
        for q in safe[1:]:
            q_cond = self.cond(q)
            if q_cond < best_cond:
                best = q
                best_cond = q_cond
        self.q = best

    # ------------------------------------------------------------------ actions
    def step_to(self, target):
        """Latch the free gripper onto a fixture, which becomes the new base."""
        if self.carrying:
            raise ValueError("the arm cannot walk while it holds the payload")
        self._reach(target * self.arm.FLIP, "step", target)
        # arrived = true pose of the gripper, seen as a base
        self.q, arrived = self.arm.swap(self.q, self.base)
        if self.config.latch_aligns:
            self.base = target
        else:
            self.base = arrived
        self.base_est = target    # the controller takes it from the map

    def pick(self):
        """Grasp the payload where it stands."""
        target = self.payload.pose
        self._reach(self.payload.grasp_pose(target), "pick", target)
        self.payload.held = True

    def place(self, target):
        """Put the carried payload on a fixture and release it."""
        if not self.carrying:
            raise ValueError("there is no payload in the gripper")
        self._reach(self.payload.grasp_pose(target), "place", target)
        T_gripper = self.arm.fkine(self.q, self.base)
        self.payload.pose = self.payload.pose_when_held(T_gripper)
        self.payload.held = False

    def run(self, mission):
        """Run a list of actions: ("step", fixture), ("pick",) or ("place", fixture)."""
        for action in mission:
            kind = action[0]
            if kind == "step":
                self.step_to(action[1])
            elif kind == "pick":
                self.pick()
            elif kind == "place":
                self.place(action[1])
            else:
                raise ValueError(f"unknown action: {kind}")
        return self.log

    def _reach(self, T_goal, kind, target):
        """Bring the free gripper to T_goal: lift, transfer, approach."""
        cfg = self.config
        self.log.kinds.append(kind)
        self.log.bases.append(self.base)
        self.log.targets.append(target)
        up = sm.SE3(0, 0, -cfg.lift)    # the gripper z axis points into the station
        T_start = self.arm.fkine(self.measure(), self.base_est)
        lift_time = cfg.lift / cfg.cart_speed

        # 0. lift
        self.line(T_start, T_start * up, lift_time, phase=0)
        # 1. transfer
        if cfg.transfer == "joint":
            q_above = self._plan_transfer(T_goal, up)
            self.joint_move(q_above)
        else:
            distance = np.linalg.norm(T_goal.t - T_start.t)
            transfer_time = max(distance / cfg.transfer_cart_speed, 5.0)
            self.line(T_start * up, T_goal * up, transfer_time, phase=1)
        # 2. approach and hold
        self.line(T_goal * up, T_goal, lift_time, phase=2, hold=cfg.settle)

        # true error when latching
        e = pose_error(T_goal, self.arm.fkine(self.q, self.base))
        position_error = np.linalg.norm(e[:3])
        rotation_error = np.linalg.norm(e[3:])
        self.log.latch_pos_mm.append(1000 * float(position_error))
        self.log.latch_rot_deg.append(float(np.rad2deg(rotation_error)))

    def _plan_transfer(self, T_goal, up):
        """Posture above the target where the joint-space transfer goes.

        Each candidate is a posture ON the target (there cond(J) matters: the approach and the next
        lift are Cartesian), moved to the point above it. We keep the paths that stay clear of the
        station and end far from a singularity, and take the one that moves the joints the least.
        If there is none: the clearest path, then the least singular.
        """
        cfg = self.config
        q_now = self.measure()

        candidates = []
        for q_on in self.postures(T_goal, q_now):
            sol = self.arm.ikine(T_goal * up, self.base_est, q_on)
            if not sol.success:
                continue
            q_above = q_on + wrap(sol.q - q_on)
            candidates.append({
                "q": q_above,
                "clearance": self.path_clearance(q_now, q_above),
                "cond": max(self.cond(q_on), self.cond(q_above)),
                "motion": np.abs(q_above - q_now).max(),    # largest joint motion
            })
        if len(candidates) == 0:
            raise ValueError(f"action {len(self.log.kinds)}: the target is out of reach")

        # among the good candidates, the one that moves the joints the least
        best = None
        for c in candidates:
            good = c["clearance"] >= cfg.min_clearance and c["cond"] <= cfg.max_cond
            if not good:
                continue
            if best is None or c["motion"] < best["motion"]:
                best = c
        if best is not None:
            return best["q"]

        # no good candidate: the clearest path (clear enough counts as clear), then the least singular
        best = candidates[0]
        for c in candidates[1:]:
            clear = min(c["clearance"], cfg.min_clearance)
            best_clear = min(best["clearance"], cfg.min_clearance)
            if clear > best_clear or (clear == best_clear and c["cond"] < best["cond"]):
                best = c
        return best["q"]

    # ------------------------------------------------------------------ motions
    def line(self, T0, T1, duration, phase=0, hold=0.0):
        """Straight line from T0 to T1 at constant speed (the orientation turns at constant speed too),
        tracked in closed loop, then `hold` seconds on T1."""
        dt = self.config.dt
        duration = dt * np.ceil(duration / dt - 1e-9)    # a whole number of samples
        velocity = np.concatenate([T1.t - T0.t, orientation_error(T1.R, T0.R)]) / duration
        n_samples = int(round((duration + hold) / dt))
        for k in range(n_samples):
            s = min(k * dt / duration, 1.0)    # 0 -> 1 along the line, then 1 during the hold
            T_des = T0.interp(T1, s)
            if s < 1:
                v_des = velocity
            else:
                v_des = np.zeros(6)
            q_dot, J = self.controller.compute_qdot(self.measure(), self.base_est, T_des, v_des)
            self._advance(q_dot, T_des, J, phase)

    def joint_move(self, q_goal, phase=1):
        """Straight line in joint space at constant speed (the fastest joint at `joint_speed`), in closed loop."""
        cfg = self.config
        q0 = self.measure()
        dq = q_goal - q0
        duration = max(np.abs(dq).max() / cfg.joint_speed, 5.0)
        duration = cfg.dt * np.ceil(duration / cfg.dt)    # a whole number of samples
        n_samples = int(round(duration / cfg.dt))
        for k in range(n_samples):
            q_ref = q0 + k * cfg.dt / duration * dq
            q = self.measure()
            q_dot = dq / duration + cfg.joint_gain * (q_ref - q)
            T_des = self.arm.fkine(q_ref, self.base_est)
            J = self.arm.jacobian(q, self.base_est)
            self._advance(q_dot, T_des, J, phase)

    def _advance(self, q_dot_demand, T_des, J, phase):
        """Record the sample, then move the joints for one time step."""
        cfg = self.config
        log = self.log
        T = self.arm.fkine(self.q, self.base)
        e = pose_error(T_des, T)
        log.t.append(self.t)
        log.q.append(self.q.copy())
        log.q_dot_demand.append(q_dot_demand)
        log.x.append(T.t.copy())
        log.err_pos.append(float(np.linalg.norm(e[:3])))
        log.err_rot.append(float(np.linalg.norm(e[3:])))
        log.clearance.append(self.clearance(self.q, self.base))
        log.cond.append(float(np.linalg.cond(J)))
        log.phase.append(phase)
        log.step.append(max(len(log.kinds) - 1, 0))
        if self.payload is not None:
            if self.payload.held:
                payload_pose = self.payload.pose_when_held(T)
                payload_clearance = self.payload_clearance(self.q, self.base)
            else:
                payload_pose = self.payload.pose
                payload_clearance = np.nan
            log.payload.append(payload_pose.A.copy())
            log.payload_clearance.append(payload_clearance)

        # move: the joints follow the (limited) command, with noise on the actuators
        q_dot = self.controller.clip(q_dot_demand)
        if cfg.joint_noise_std > 0:
            q_dot = q_dot + self.rng.normal(0.0, cfg.joint_noise_std, len(self.q))
        self.q = self.q + cfg.dt * q_dot
        self.t += cfg.dt
