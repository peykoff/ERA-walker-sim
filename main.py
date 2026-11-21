from controller import Controller
from era_arm import EraArm
from planner import Planner
from scene import Scene
from station import Module
from walker import Walker

if __name__ == "__main__":
    dt = 0.005 #speed of update (looks like the framerate)
    gain = 1 #speed of the robot (maybe to be updated)

    module = Module()
    fixtures = module.fixtures()
    start_index = 2                 # s = -6 m, on top
    goal_index = 20                 # s = 6 m, on the side that the camera sees (-90 deg)

    planner = Planner(fixtures)
    print("path:", planner.path(start_index, goal_index))
    route = planner.route(start_index, goal_index)

    scene = Scene(module, fixtures, goal_index)
    arm = EraArm()
    walker = Walker(scene.env, arm, module, Controller(gain=gain, dt=dt))
    walker.stand_on(route[0], route[1])
    scene.add_arm(arm)

    if walker.walk(route):
        print("the free gripper is on the goal fixture")
    scene.hold()
