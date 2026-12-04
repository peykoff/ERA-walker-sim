import numpy as np
import spatialmath as sm

from era.model.arm import SCALE

FIXTURE_SIZE = 0.3    # radius of a fixture [m]


def grasp(f):
    """Pose of the free gripper latched on fixture f, facing it."""
    # Half a turn about y, so that the gripper faces the fixture; the same half turn as in
    # EraArm.swap_base: after the swap the base frame is the fixture frame
    return f * sm.SE3.Ry(np.pi)


def distance(f1, f2):
    """Distance between two fixtures, in real meters."""
    return np.linalg.norm(f1.t - f2.t) / SCALE


class Module:
    """The cylindrical module of the station, 13 m long, with fixtures on it.

    In its own frame the module is along x, centered at the origin, and "top" is +z.
    `frame` is where that frame is in Swift: with the axis pointing down, to the Earth, as Nauka
    on the real station, so the arm walks downwards from the first fixtures to the last ones.
    """

    def __init__(self, radius=2.1, length=13.0, height=12.0):

        self.radius = radius * SCALE    # radius of the module (2.1 m real)
        self.half_length = length / 2 * SCALE    # from the middle to one end (6.5 m real)
        # center `height` above the floor of Swift: high, so that the floor is farther than the
        # camera can see (10 m) and the station floats, as in space; a quarter turn about y
        # takes its axis (x) down (-z) and its top (+z) towards +x
        self.frame = sm.SE3(0, 0, height) * sm.SE3.Ry(np.pi / 2)

    def fixture(self, s, angle_deg=0.0):
        """Frame of a fixture s meters along the module, angle_deg around it (0 = top): z points out."""
        on_axis = self.frame * sm.SE3(s * SCALE, 0, 0)
        return on_axis * sm.SE3.Rx(np.deg2rad(angle_deg)) * sm.SE3(0, 0, self.radius)

    def place(self, f):
        """(s, angle_deg) of a frame on the module: the inverse of fixture()."""
        x, y, z = self.local(f.t)[0]
        s = x / SCALE
        angle_deg = np.rad2deg(np.arctan2(-y, z))
        return s, angle_deg

    def local(self, points):
        """Points (one per row, Swift frame) in the frame of the module."""
        return (np.atleast_2d(points) - self.frame.t) @ self.frame.R

    def above(self, point):
        """Height (Swift units) of a point above the side of the module, from its axis."""
        x, y, z = self.local(point)[0]
        return np.hypot(y, z) - self.radius

    def gripper_pose(self, s, angle_deg, height):
        """Pose of the free gripper `height` above the module at (s, angle_deg), facing the module."""
        return self.fixture(s, angle_deg) * sm.SE3(0, 0, height) * sm.SE3.Ry(np.pi)

    # region AI-generated, outside the course: distance of points and of the arm from the module
    def clearance(self, points):
        """Signed distance (Swift units) of the closest point from the module.

        Positive outside, negative inside: the module is a closed cylinder
        (side and both end caps).
        """
        x, y, z = self.local(points).T
        dr = np.hypot(y, z) - self.radius
        dx = np.abs(x) - self.half_length
        outside = np.hypot(np.maximum(dx, 0), np.maximum(dr, 0))
        return float((outside + np.minimum(np.maximum(dx, dr), 0)).min())

    def arm_clearance(self, arm, q):
        """Distance (Swift units) of the arm from the module: of the closest box around a part
        of the arm. A box is clear if it is past one end of the module, or if all its corners
        are farther than the radius from the axis, measured towards the middle of the box."""
        boxes = self.local(arm.body_boxes(q))
        x = boxes[:, :, 0]
        radial = boxes[:, :, 1:]
        past_end = np.maximum(x.min(axis=1) - self.half_length, -self.half_length - x.max(axis=1))
        direction = radial.mean(axis=1)
        direction = direction / np.maximum(np.linalg.norm(direction, axis=1, keepdims=True), 1e-12)
        outward = (radial * direction[:, None, :]).sum(axis=-1)
        side = outward.min(axis=1) - self.radius
        return float(np.maximum(past_end, side).min())
    # endregion

    # region AI-generated, outside the course: fixtures at random on the module
    def random_fixture(self, rng, low, high, placed, min_gap):
        """A fixture at random between s = low and high [m], anywhere around the module and at
        least min_gap meters from the fixtures already placed; None if there is no room."""
        for attempt in range(3000):
            s = rng.uniform(low, high)
            angle_deg = rng.uniform(-180.0, 180.0)
            candidate = self.fixture(s, angle_deg)
            far_enough = True
            for f in placed:
                if distance(candidate, f) < min_gap:
                    far_enough = False
            if far_enough:
                return candidate
        return None

    def fixtures(self, seed=1, min_count=6, max_count=10, min_gap=1.5):
        """Fixtures scattered at random all around the module, as on the real station.

        Their number is random too, from min_count to max_count (fewer if there is no more room),
        and they are at least min_gap meters from each other. The first one is the start, in the
        first 1.5 m of the module, the last one the goal, in the last 1.5 m.
        The same seed gives the same fixtures.
        """
        rng = np.random.default_rng(seed)
        count = int(rng.integers(min_count, max_count + 1))
        # a whole fixture on the module, not over its ends
        first = -self.half_length / SCALE + FIXTURE_SIZE
        last = self.half_length / SCALE - FIXTURE_SIZE
        start = self.random_fixture(rng, first, first + 1.5, [], min_gap)
        if start is None:
            return []
        goal = self.random_fixture(rng, last - 1.5, last, [start], min_gap)
        if goal is None:
            return [start]
        fixtures = [start, goal]
        while len(fixtures) < count:
            fixture = self.random_fixture(rng, first, last, fixtures, min_gap)
            if fixture is None:
                break
            fixtures.append(fixture)
        # the start first, the goal last
        fixtures.append(fixtures.pop(1))
        return fixtures
    # endregion
