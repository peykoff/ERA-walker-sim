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

from __future__ import annotations

from dataclasses import dataclass, field
from typing import List, Optional, Sequence

import numpy as np
import spatialmath as sm

from .arm import EraArm
from .controller import ControllerParams, PoseController, orientation_error, pose_error
from .payload import Payload
from .station import Station

PHASES = ["lift", "transfer", "approach"]


def wrap(angle: np.ndarray) -> np.ndarray:
    return (angle + np.pi) % (2 * np.pi) - np.pi


@dataclass
class WalkConfig:
    dt: float = 0.1                  # [s]
    lift: float = 0.5                # [m] length of the lift and of the approach
    cart_speed: float = 0.03         # [m/s] speed of the lift and of the approach
    transfer: str = "joint"          # "joint", or "cartesian" (straight line, for comparison)
    joint_speed: float = 0.04        # [rad/s] speed of the fastest joint in a joint-space transfer
    transfer_cart_speed: float = 0.05   # [m/s] speed of a Cartesian transfer
    joint_gain: float = 1.0          # [1/s] feedback gain of the joint-space transfer
    settle: float = 3.0              # [s] hold on the target before latching
    min_clearance: float = 0.3       # [m] wanted distance between the arm body and the station
    max_cond: float = 50.0           # wanted cond(J) on the target
    joint_noise_std: float = 0.0     # [rad/s] noise on the joint speeds (actuators)
    sensor_noise_std: float = 0.0    # [rad] noise on the measured joints (encoders)
    latch_aligns: bool = True        # the latch pulls the gripper exactly onto the fixture
    n_ik_seeds: int = 12


@dataclass
class WalkLog:
    # one entry per sample
    t: List[float] = field(default_factory=list)
    q: List[np.ndarray] = field(default_factory=list)
    q_dot_demand: List[np.ndarray] = field(default_factory=list)  # asked by the control law, before the limit
    x: List[np.ndarray] = field(default_factory=list)            # free gripper position (world)
    err_pos: List[float] = field(default_factory=list)           # [m] true pose - reference
    err_rot: List[float] = field(default_factory=list)           # [rad]
    clearance: List[float] = field(default_factory=list)         # [m] arm body - station
    cond: List[float] = field(default_factory=list)              # condition number of J
    phase: List[int] = field(default_factory=list)
    step: List[int] = field(default_factory=list)                # index of the action
    payload: List[np.ndarray] = field(default_factory=list)      # 4x4 pose of the payload (if there is one)
    payload_clearance: List[float] = field(default_factory=list)  # [m] payload - station while carried, else nan
    # one entry per action
    kinds: List[str] = field(default_factory=list)               # "step", "pick" or "place"
    bases: List[sm.SE3] = field(default_factory=list)            # true base pose during the action
    targets: List[sm.SE3] = field(default_factory=list)          # fixture reached by the action
    latch_pos_mm: List[float] = field(default_factory=list)      # true error when latching
    latch_rot_deg: List[float] = field(default_factory=list)

    def array(self, name: str) -> np.ndarray:
        return np.asarray(getattr(self, name))

    def __len__(self) -> int:
        return len(self.t)


class Walker:
    def __init__(self, arm: EraArm, station: Station, params: Optional[ControllerParams] = None,
                 config: Optional[WalkConfig] = None, payload: Optional[Payload] = None, seed: int = 0) -> None:
        self.arm = arm
        self.station = station
        self.params = params or ControllerParams()
        self.config = config or WalkConfig()
        self.controller = PoseController(arm, self.params)
        self.rng = np.random.default_rng(seed)
        self.payload = payload
        self.q = np.zeros(arm.N_JOINTS)   # true joints
        self.base = sm.SE3()              # true base
        self.base_est = sm.SE3()          # base used by the controller
        self.t = 0.0
        self.log = WalkLog()

    # ------------------------------------------------------------------ sensing and distances
    def measure(self) -> np.ndarray:
        """Joints as read by the encoders."""
        sigma = self.config.sensor_noise_std
        return self.q + self.rng.normal(0.0, sigma, len(self.q)) if sigma > 0 else self.q.copy()

    def clearance(self, q: np.ndarray, base: sm.SE3) -> float:
        """Distance between the body of the arm and the station."""
        return float(self.station.distance(self.arm.body_points(q, base)).min())

    def payload_clearance(self, q: np.ndarray, base: sm.SE3) -> float:
        """Distance between the carried payload and the station."""
        pose = self.payload.pose_when_held(self.arm.fkine(q, base))
        return float(self.station.distance(self.payload.points(pose)).min())

    @property
    def carrying(self) -> bool:
        return self.payload is not None and self.payload.held

    # ------------------------------------------------------------------ postures (controller's view)
    def cond(self, q: np.ndarray) -> float:
        return float(np.linalg.cond(self.arm.jacobian(q, self.base_est)))

    def postures(self, T_world: sm.SE3, q_ref: np.ndarray) -> List[np.ndarray]:
        """Several inverse-kinematics solutions of the same gripper pose, each written close to q_ref."""
        roll = np.zeros(self.arm.N_JOINTS)
        roll[0] = np.pi
        seeds = [q_ref, q_ref + roll, q_ref - roll]
        seeds += [q_ref + self.rng.uniform(-np.pi, np.pi, self.arm.N_JOINTS) for _ in range(self.config.n_ik_seeds)]
        out: List[np.ndarray] = []
        for seed in seeds:
            sol = self.arm.ikine(T_world, self.base_est, seed)
            if sol.success:
                q = q_ref + wrap(sol.q - q_ref)
                if not any(np.allclose(q, other, atol=1e-2) for other in out):
                    out.append(q)
        return out

    def path_clearance(self, q0: np.ndarray, q1: np.ndarray, n: int = 25) -> float:
        """Smallest clearance (arm, and payload if carried) along the straight joint-space path."""
        worst = np.inf
        for s in np.linspace(0.0, 1.0, n + 1):
            q = q0 + s * (q1 - q0)
            worst = min(worst, self.clearance(q, self.base_est))
            if self.carrying:
                worst = min(worst, self.payload_clearance(q, self.base_est))
        return worst

    # ------------------------------------------------------------------ setup
    def start(self, base_fixture: sm.SE3, tip_fixture: sm.SE3) -> None:
        """Start with one gripper on each fixture, in a posture clear of the station and far from singularities."""
        self.base = self.base_est = base_fixture
        candidates = self.postures(tip_fixture * self.arm.FLIP, np.array([0, 0, 0.8, -1.6, 0.8, 0, 0.0]))
        if not candidates:
            raise ValueError("the two start fixtures cannot be reached together")
        safe = [c for c in candidates if self.clearance(c, self.base) >= self.config.min_clearance] or candidates
        self.q = min(safe, key=self.cond)

    # ------------------------------------------------------------------ actions
    def step_to(self, target: sm.SE3) -> None:
        """Latch the free gripper onto a fixture, which becomes the new base."""
        if self.carrying:
            raise ValueError("the arm cannot walk while it holds the payload")
        self._reach(target * self.arm.FLIP, "step", target)
        self.q, arrived = self.arm.swap(self.q, self.base)   # arrived = true pose of the gripper, as a base
        self.base = target if self.config.latch_aligns else arrived
        self.base_est = target                               # the controller takes it from the map

    def pick(self) -> None:
        """Grasp the payload where it stands."""
        target = self.payload.pose
        self._reach(self.payload.grasp_pose(target), "pick", target)
        self.payload.held = True

    def place(self, target: sm.SE3) -> None:
        """Put the carried payload on a fixture and release it."""
        if not self.carrying:
            raise ValueError("there is no payload in the gripper")
        self._reach(self.payload.grasp_pose(target), "place", target)
        self.payload.pose = self.payload.pose_when_held(self.arm.fkine(self.q, self.base))
        self.payload.held = False

    def run(self, mission: Sequence[tuple]) -> WalkLog:
        """Run a list of actions: ("step", fixture), ("pick",) or ("place", fixture)."""
        for kind, *args in mission:
            {"step": self.step_to, "pick": self.pick, "place": self.place}[kind](*args)
        return self.log

    def _reach(self, T_goal: sm.SE3, kind: str, target: sm.SE3) -> None:
        """Bring the free gripper to T_goal: lift, transfer, approach."""
        cfg = self.config
        self.log.kinds.append(kind)
        self.log.bases.append(self.base)
        self.log.targets.append(target)
        up = sm.SE3(0, 0, -cfg.lift)    # the gripper z axis points into the station
        T_start = self.arm.fkine(self.measure(), self.base_est)

        self.line(T_start, T_start * up, cfg.lift / cfg.cart_speed, phase=0)
        if cfg.transfer == "joint":
            self.joint_move(self._plan_transfer(T_goal, up))
        else:
            distance = np.linalg.norm(T_goal.t - T_start.t)
            self.line(T_start * up, T_goal * up, max(distance / cfg.transfer_cart_speed, 5.0), phase=1)
        self.line(T_goal * up, T_goal, cfg.lift / cfg.cart_speed, phase=2, hold=cfg.settle)

        e = pose_error(T_goal, self.arm.fkine(self.q, self.base))
        self.log.latch_pos_mm.append(1000 * float(np.linalg.norm(e[:3])))
        self.log.latch_rot_deg.append(float(np.rad2deg(np.linalg.norm(e[3:]))))

    def _plan_transfer(self, T_goal: sm.SE3, up: sm.SE3) -> np.ndarray:
        """Posture above the target where the joint-space transfer goes.

        Each candidate is a posture ON the target (there cond(J) matters: the approach and the next
        lift are Cartesian), moved to the point above it. We keep the paths that stay clear of the
        station and end far from a singularity, and take the one that moves the joints the least.
        If there is none: the clearest path, then the least singular.
        """
        cfg, q_now = self.config, self.measure()
        options = []   # (clearance of the path, cond, largest joint motion, posture above the target)
        for q_on in self.postures(T_goal, q_now):
            sol = self.arm.ikine(T_goal * up, self.base_est, q_on)
            if sol.success:
                q_above = q_on + wrap(sol.q - q_on)
                options.append((self.path_clearance(q_now, q_above), max(self.cond(q_on), self.cond(q_above)),
                                np.abs(q_above - q_now).max(), q_above))
        if not options:
            raise ValueError(f"action {len(self.log.kinds)}: the target is out of reach")
        good = [o for o in options if o[0] >= cfg.min_clearance and o[1] <= cfg.max_cond]
        if good:
            return min(good, key=lambda o: o[2])[3]
        return max(options, key=lambda o: (min(o[0], cfg.min_clearance), -o[1]))[3]

    # ------------------------------------------------------------------ motions
    def line(self, T0: sm.SE3, T1: sm.SE3, duration: float, phase: int = 0, hold: float = 0.0) -> None:
        """Straight line from T0 to T1 at constant speed (the orientation turns at constant speed too),
        tracked in closed loop, then `hold` seconds on T1."""
        dt = self.config.dt
        duration = dt * np.ceil(duration / dt - 1e-9)    # a whole number of samples
        v = np.concatenate([T1.t - T0.t, orientation_error(T1.R, T0.R)]) / duration
        for k in range(int(round((duration + hold) / dt))):
            s = min(k * dt / duration, 1.0)
            T_des = T0.interp(T1, s)
            q_dot, J = self.controller.compute_qdot(self.measure(), self.base_est, T_des, v if s < 1 else 0 * v)
            self._advance(q_dot, T_des, J, phase)

    def joint_move(self, q_goal: np.ndarray, phase: int = 1) -> None:
        """Straight line in joint space at constant speed (the fastest joint at `joint_speed`), in closed loop."""
        cfg = self.config
        q0 = self.measure()
        dq = q_goal - q0
        duration = cfg.dt * np.ceil(max(np.abs(dq).max() / cfg.joint_speed, 5.0) / cfg.dt)
        for k in range(int(round(duration / cfg.dt))):
            q_ref = q0 + k * cfg.dt / duration * dq
            q = self.measure()
            q_dot = dq / duration + cfg.joint_gain * (q_ref - q)
            self._advance(q_dot, self.arm.fkine(q_ref, self.base_est), self.arm.jacobian(q, self.base_est), phase)

    def _advance(self, q_dot_demand: np.ndarray, T_des: sm.SE3, J: np.ndarray, phase: int) -> None:
        """Record the sample, then move the joints for one time step."""
        cfg, log = self.config, self.log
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
            held = self.payload.held
            log.payload.append((self.payload.pose_when_held(T) if held else self.payload.pose).A.copy())
            log.payload_clearance.append(self.payload_clearance(self.q, self.base) if held else np.nan)
        noise = self.rng.normal(0.0, cfg.joint_noise_std, len(self.q)) if cfg.joint_noise_std > 0 else 0.0
        self.q = self.q + cfg.dt * (self.controller.clip(q_dot_demand) + noise)
        self.t += cfg.dt
