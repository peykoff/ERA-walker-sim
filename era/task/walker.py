import numpy as np
import spatialmath as sm

from era.model.arm import SCALE
from era.model.payload import HEIGHT, SIZE, cargo_grasp
from era.model.station import grasp
from era.control.trajectory import Phase


def nearest(q, reference):
    return reference + (q - reference + np.pi) % (2 * np.pi) - np.pi


class Walker:
    def __init__(self, env, arm, module, controller, lift_height=0.5, latch_threshold=0.0001):
        self.env, self.arm, self.module, self.controller = env, arm, module, controller
        self.lift_height = lift_height * SCALE
        self.latch_threshold = latch_threshold
        self.cargo = []
        self.held = None
        self.obstacles = []
        self.errors = []
        self.min_gap = np.inf

    def stand_on(self, base_fixture, free_fixture):
        self.arm.base = base_fixture
        self.set_obstacles()
        for seed in (self.arm.qr, -self.arm.qr):
            q = self.arm.posture(grasp(free_fixture), seed)
            if q is not None and self.clearance(q) >= -self.latch_threshold:
                self.arm.q = q
                return True
        return False

    def set_obstacles(self, exclude=None):
        self.obstacles = [(box.pose.t + box.pose.R[:, 2] * HEIGHT / 2, box.pose.R)
                          for i, box in enumerate(self.cargo) if i != exclude]

    def box_gap(self, points):
        return min(((np.abs((points - center) @ rotation) - SIZE / 2).max(axis=1).min()
                    for center, rotation in self.obstacles), default=np.inf)

    def carried_pose(self, q):
        return grasp(self.arm.fkine(q)) * sm.SE3.Tz(-HEIGHT)

    def clearance(self, q):
        points = self.arm.body_points(q)
        gap = min(self.module.clearance(points), self.box_gap(points))
        if self.held is not None:
            box = self.cargo[self.held]
            carried = box.points(self.carried_pose(q))
            gap = min(gap, self.module.clearance(carried), self.box_gap(carried))
        return gap

    def observe(self):
        if self.held is not None:
            self.cargo[self.held].move(self.carried_pose(self.arm.q))
        gap = self.clearance(self.arm.q)
        self.min_gap = min(self.min_gap, gap)
        return bool(gap >= -self.latch_threshold)

    def transfer_posture(self, goal, above):
        q0 = self.arm.q.copy()
        candidates = []
        for seed in (q0, self.arm.qr, -self.arm.qr):
            q_on = self.arm.posture(goal, seed)
            q = self.arm.posture(above, seed if q_on is None else q_on)
            if q is None:
                continue
            q = nearest(q, q0)
            gap = min(self.clearance(q0 + u * (q - q0)) for u in np.linspace(0, 1, 25))
            if gap >= -self.latch_threshold:
                candidates.append((gap < 0.3 * SCALE, np.max(np.abs(q - q0)), q))
        if not candidates:
            return None
        return min(candidates, key=lambda candidate: candidate[:2])[2]

    def surface_pose(self, pose):
        s, angle = self.module.place(pose)
        height = np.hypot(pose.t[1], pose.t[2] - self.module.height) - self.module.radius
        return s, angle, max(0.0, float(height))

    def reach(self, goal):
        s1, a1, h1 = self.surface_pose(self.arm.fkine(self.arm.q))
        s2, a2, h2 = self.surface_pose(goal)
        h = self.lift_height
        lift = Phase('lift', self.module, (s1, a1, h1), (s1, a1, h1 + h))
        approach = Phase('approach', self.module, (s2, a2, h2 + h), (s2, a2, h2))
        try:
            if self.controller.follow(self.env, self.arm, lift, self.observe) is None:
                return False
            q_above = self.transfer_posture(goal, goal * sm.SE3.Tz(-h))
            if q_above is None or not self.controller.follow_joints(self.env, self.arm, q_above, self.observe):
                return False
            if self.controller.follow(self.env, self.arm, approach, self.observe) is None:
                return False
            if not self.controller.move_to(self.env, self.arm, goal, threshold=self.latch_threshold,
                                           observe=self.observe):
                return False
            self.errors.append(np.linalg.norm(self.arm.fkine(self.arm.q).t - goal.t) / SCALE)
            return True
        finally:
            self.arm.qd = np.zeros(self.arm.n)

    def perform(self, action, planner):
        kind, item, *pad = action
        if kind == 'step':
            if self.held is not None:
                return False
            fixture = planner.fixtures[item]
            self.set_obstacles()
            if not self.reach(grasp(fixture)):
                return False
            self.arm.swap_base(fixture)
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
            target = planner.pads[pad[0]]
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

    def step(self, from_fixture, to_fixture):
        return self.reach(grasp(to_fixture))

    def walk(self, route):
        base_index, free_index = 0, 1
        while True:
            target = free_index + 1
            if target == base_index:
                target += 1
            if target >= len(route):
                return True
            if not self.step(route[free_index], route[target]):
                return False
            self.arm.swap_base(route[target])
            free_index, base_index = base_index, target
