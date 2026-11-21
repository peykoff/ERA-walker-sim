import numpy as np

from era_arm import SCALE
from station import grasp
from trajectory import Phase


class Walker:
    """Makes the arm walk on the module like an inchworm, one step at a time."""

    def __init__(self, env, arm, module, controller, lift_height=0.5, latch_threshold=0.0001):
        self.env = env
        self.arm = arm
        self.module = module
        self.controller = controller
        self.lift_height = lift_height * SCALE      # how high the gripper goes between two fixtures (0.5 m real)
        self.latch_threshold = latch_threshold      # error at which the gripper latches: about 1 mm real

    def stand_on(self, base_fixture, free_fixture):
        """Start: base on base_fixture, free gripper latched on free_fixture."""
        self.arm.base = base_fixture
        # Inverse kinematics only finds this starting posture (ikine_LM works in the frame of the base)
        start = self.arm.ikine_LM(self.arm.base.inv() * grasp(free_fixture), q0=self.arm.qr,
                                  joint_limits=False, seed=0)
        self.arm.q = start.q

    def step(self, from_fixture, to_fixture):
        """Move the free gripper from one fixture to the next one. True if it latched."""
        s1, a1 = self.module.place(from_fixture)
        s2, a2 = self.module.place(to_fixture)
        h = self.lift_height
        phases = [
            Phase("lift", self.module, (s1, a1, 0.0), (s1, a1, h)),        # up along the normal
            Phase("transfer", self.module, (s1, a1, h), (s2, a2, h)),      # around the module
            Phase("approach", self.module, (s2, a2, h), (s2, a2, 0.0)),    # down along the normal
        ]
        for phase in phases:
            worst = self.controller.follow(self.env, self.arm, phase)
            print("%-9s %4.1f s, farthest from the reference: %.1f cm" % (phase.name, phase.duration, worst * 100))

        # Latch: stay on the fixture until the error is about 1 mm
        goal = grasp(to_fixture)
        if not self.controller.move_to(self.env, self.arm, goal, threshold=self.latch_threshold):
            print("time is over: the gripper did not latch")
            return False
        error = np.linalg.norm(self.arm.fkine(self.arm.q).t - goal.t) / SCALE
        print("latch     error %.2f mm" % (error * 1000))
        return True

    def walk(self, route):
        """Walk along a route of fixtures (base on route[0], free gripper on route[1]) to its end."""
        base_index = 0
        free_index = 1
        n_steps = 0
        while True:
            # the free gripper goes to the next fixture forward, skipping the one of the base
            target = free_index + 1
            if target == base_index:
                target = target + 1
            if target >= len(route):
                print("end of the route after", n_steps, "steps")
                return True

            n_steps = n_steps + 1
            print("step", n_steps, ": free gripper from fixture", free_index, "to fixture", target)
            if not self.step(route[free_index], route[target]):
                return False

            # Change of base: the gripper just latched becomes the base, the old base the free gripper
            self.arm.swap_base(route[target])
            free_index = base_index
            base_index = target
