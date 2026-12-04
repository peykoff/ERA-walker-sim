# region AI-generated, outside the course: the walker: step, pick, place, clearance checks, recovery

import numpy as np
import spatialmath as sm

from era.model.arm import SCALE
from era.model.payload import HEIGHT, SIZE, cargo_grasp
from era.model.station import grasp
from era.control.monitor import SafetyMonitor
from era.control.trajectory import Phase


class Walker:
    def __init__(self, env, arm, module, controller, lift_height=0.5, latch_threshold=0.0001):
        self.env = env
        self.arm = arm
        self.module = module
        self.controller = controller
        self.lift_height = lift_height * SCALE
        self.latch_threshold = latch_threshold
        self.cargo = []
        self.held = None
        self.obstacles = []    # (center, rotation) of the parked cargo boxes
        self.monitor = SafetyMonitor(arm)
        self.controller.monitor = self.monitor

    def stand_on(self, base_fixture, free_fixture):
        self.arm.base = base_fixture
        self.set_obstacles()
        for seed in self.arm.seeds():
            q = self.arm.posture(grasp(free_fixture), seed)
            if q is not None:
                hull, gap = self.clearances(q)
                if self.clear(hull, gap):
                    self.arm.q = q
                    self.monitor.sample(self.arm, hull)
                    return True
        return False

    def set_obstacles(self, exclude=None):
        """The cargo boxes on their pads are obstacles, all but `exclude` (the one to pick)."""
        self.obstacles = []
        for i in range(len(self.cargo)):
            if i != exclude:
                pose = self.cargo[i].pose
                self.obstacles.append((pose.t + pose.R[:, 2] * HEIGHT / 2, pose.R))

    def box_gap(self, points):
        """Signed distance of the closest point from the parked cargo boxes (inf if none)."""
        gap = np.inf
        for center, rotation in self.obstacles:
            outside = np.abs((points - center) @ rotation) - SIZE / 2
            gap = min(gap, outside.max(axis=1).min())
        return gap

    def carried_pose(self, q):
        return grasp(self.arm.fkine(q)) * sm.SE3.Tz(-HEIGHT)

    def clearances(self, q):
        """(hull, gap): distance of the arm from the module, and of the arm and the carried box
        from everything else (parked boxes; the carried box also from the module)."""
        hull = self.module.arm_clearance(self.arm, q)
        gap = np.inf
        if self.obstacles:
            # points on the axis of the arm: minus the thickness of the links
            gap = self.box_gap(self.arm.body_points(q)) - self.arm.link_radius
        if self.held is not None:
            carried = self.cargo[self.held].points(self.carried_pose(q))
            gap = min(gap, self.module.clearance(carried), self.box_gap(carried))
        return hull, gap

    def clear(self, hull, gap):
        return bool(hull > 0 and gap >= -self.latch_threshold)

    def observe(self):
        if self.held is not None:
            self.cargo[self.held].move(self.carried_pose(self.arm.q))
        hull, gap = self.clearances(self.arm.q)
        self.monitor.sample(self.arm, hull)
        # safe stop: the motion ends on contact or on a joint out of its limits
        return self.clear(hull, gap) and self.arm.within_limits(self.arm.q)

    def transfer_posture(self, goal, above):
        """Posture with the free gripper on `above`, reached from the current one along a straight
        line in joint space that touches nothing; None if there is none.

        Seeds: the current posture and the arm's seeds. Among the clear postures, first those
        that stay at least 0.3 m from everything, then the smallest motion of the joints."""
        q0 = self.arm.q.copy()
        seeds = [q0]
        for seed in self.arm.seeds():
            seeds.append(seed)
        best = None
        best_key = None
        for seed in seeds:
            q_on = self.arm.posture(goal, seed)
            if q_on is not None:
                seed = q_on
            q = self.arm.posture(above, seed)
            if q is None:
                continue
            q = self.arm.closest_within_limits(q, q0)
            if q is None:
                continue
            hull, gap = np.inf, np.inf
            for u in np.linspace(0, 1, 25):
                hull_u, gap_u = self.clearances(q0 + u * (q - q0))
                hull = min(hull, hull_u)
                gap = min(gap, gap_u)
            if self.clear(hull, gap):
                key = (min(hull, gap) < 0.3 * SCALE, np.max(np.abs(q - q0)))
                if best is None or key < best_key:
                    best, best_key = q, key
        return best

    def surface_pose(self, pose):
        s, angle = self.module.place(pose)
        height = self.module.above(pose.t)
        return s, angle, max(0.0, float(height))

    def reach(self, goal):
        s1, a1, h1 = self.surface_pose(self.arm.fkine(self.arm.q))
        s2, a2, h2 = self.surface_pose(goal)
        try:
            # lift, and find a posture above the goal from where the transfer touches nothing;
            # if there is none, recovery: lift again, to a waypoint twice as high, and retry
            height = 0.0
            q_above = None
            for h in (self.lift_height, 2 * self.lift_height):
                lift = Phase('lift', self.module, (s1, a1, h1 + height), (s1, a1, h1 + h))
                if self.controller.follow(self.env, self.arm, lift, self.observe) is None:
                    return False
                height = h
                q_above = self.transfer_posture(goal, goal * sm.SE3.Tz(-h))
                if q_above is not None:
                    break
                self.monitor.recoveries = self.monitor.recoveries + 1
            if q_above is None or not self.controller.follow_joints(self.env, self.arm, q_above, self.observe):
                return False
            approach = Phase('approach', self.module, (s2, a2, h2 + height), (s2, a2, h2))
            if self.controller.follow(self.env, self.arm, approach, self.observe) is None:
                return False
            return self.controller.move_to(self.env, self.arm, goal, threshold=self.latch_threshold,
                                           observe=self.observe)
        finally:
            self.arm.qd = np.zeros(self.arm.n)

    def perform(self, action, planner):
        """Do one action of the planner: ('step', fixture), ('pick', box) or ('place', box, pad)."""
        kind = action[0]
        item = action[1]
        if kind == 'step':
            if self.held is not None:
                return False
            fixture = planner.fixtures[item]
            self.set_obstacles()
            if not self.reach(grasp(fixture)):
                return False
            self.arm.swap_base(fixture)
            return self.observe()
        elif kind == 'pick':
            if self.held is not None:
                return False
            self.set_obstacles(item)
            if not self.reach(cargo_grasp(self.cargo[item].pose)):
                return False
            self.held = item
        elif kind == 'place':
            if self.held != item:
                return False
            target = planner.pads[action[2]]
            self.set_obstacles(item)
            if not self.reach(cargo_grasp(target)):
                return False
            self.cargo[item].move(self.carried_pose(self.arm.q))
            if np.linalg.norm(self.cargo[item].pose.t - target.t) > self.latch_threshold:
                return False
            self.held = None
        else:
            return False
        return True

# endregion
