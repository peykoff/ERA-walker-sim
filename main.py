"""
Walk of the ERA-like arm on the station module.

    python main.py                              # default route, figures in results/
    python main.py --route "2,90 4,45 5,0"      # fixtures as "meters along the axis,degrees around"
    python main.py --carry                      # relay transport of a payload along the module
    python main.py --payload=-2.5,45 --route "pick place:0.5,45 -1,90"   # own mission
    python main.py --swift                      # replay in the browser (add it to any command)
    python experiments.py                       # the experiments of the report

In --route, "s,phi" is a step onto that fixture, "pick" grasps the payload and "place:s,phi"
puts it on that fixture. A value that starts with "-" must be written with "=", as in
--payload=-2.5,45 or --start="-4,90 -1,90" (otherwise it is read as an option).
"""

import argparse
from pathlib import Path

import matplotlib
import numpy as np

from era import ControllerParams, EraArm, Payload, Station, WalkConfig, Walker

DEFAULT_START = "-4,90 -1,90"
DEFAULT_ROUTE = "2,90 4,45 5,0 2,-45 -1,-90"
CARRY_PAYLOAD = "-2.5,45"
CARRY_ROUTE = "pick place:0.5,45 -1,90 pick place:3.5,45 2,90 pick place:5.5,0"


def parse_fixture(text):
    """"s,phi" -> (s, phi): meters along the axis of the module, degrees around it."""
    s, phi = text.split(",")
    return float(s), float(phi)


def fixture_from_text(station, text):
    """Frame of the fixture written as "s,phi"."""
    s, phi = parse_fixture(text)
    return station.fixture(s, phi)


def fixture_name(text):
    """Short readable name of the fixture written as "s,phi", e.g. "2.0,90"."""
    s, phi = parse_fixture(text)
    return f"{s:.1f},{phi:.0f}"


def parse_mission(text, station):
    """Text of --route -> list of actions for Walker.run, and a readable name for each."""
    mission = []
    names = []
    for item in text.split():
        if item == "pick":
            mission.append(("pick",))
            names.append("payload")
        elif item.startswith("place:"):
            fixture_text = item[len("place:"):]
            mission.append(("place", fixture_from_text(station, fixture_text)))
            names.append(fixture_name(fixture_text))
        else:
            mission.append(("step", fixture_from_text(station, item)))
            names.append(fixture_name(item))
    return mission, names


def print_summary(log, names, payload):
    """One row per action: error at the latch, smallest clearance and largest cond(J)."""
    print(f"{'#':>2} {'action':>6} {'target (m, deg)':>16} {'final error':>22} {'min clearance':>14} {'max cond(J)':>12}")
    step = log.array("step")
    phase = log.array("phase")
    clearance = log.array("clearance")
    cond = log.array("cond")
    for k in range(len(names)):
        in_action = step == k
        # clearance over the whole action (and of the payload while it is carried to its place)
        min_clearance = clearance[in_action].min()
        if payload is not None and log.kinds[k] == "place":
            carried = log.array("payload_clearance")[in_action & (phase == 1)]
            min_clearance = min(min_clearance, carried.min())
        # conditioning only where the Jacobian is used (lift and approach)
        max_cond = cond[in_action & (phase != 1)].max()
        print(f"{k + 1:>2} {log.kinds[k]:>6} {names[k]:>16} "
              f"{log.latch_pos_mm[k]:>10.3f} mm {log.latch_rot_deg[k]:>6.3f} deg "
              f"{min_clearance:>12.2f} m {max_cond:>12.1f}")
    print(f"total time: {log.t[-1] / 60:.1f} min")
    if payload is not None:
        moved = np.linalg.norm(payload.pose.t - payload.start.t)
        print(f"payload moved {moved:.2f} m from where it started")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--start", default=DEFAULT_START, help="fixtures held at the start: base, then free gripper")
    parser.add_argument("--route", default=None, help="actions, in order (see above)")
    parser.add_argument("--payload", default=None, help="fixture where the payload stands at the start")
    parser.add_argument("--carry", action="store_true", help="preset: relay transport of a payload")
    parser.add_argument("--gain", type=float, default=1.0, help="lambda [1/s]")
    parser.add_argument("--no-feedforward", action="store_true")
    parser.add_argument("--damping", type=float, default=0.0, help="sigma^2 of the damped pseudo-inverse")
    parser.add_argument("--qd-limit", type=float, default=0.05, help="joint speed limit [rad/s], 0 = none")
    parser.add_argument("--noise", type=float, default=0.0, help="std of the joint velocity noise [rad/s]")
    parser.add_argument("--dt", type=float, default=0.1)
    parser.add_argument("--swift", action="store_true", help="replay in Swift")
    parser.add_argument("--speedup", type=float, default=20.0, help="replay speed in Swift")
    parser.add_argument("--simple", action="store_true", help="Swift: plain cylinders instead of the Blender models")
    parser.add_argument("--iss", action="store_true", help="Swift: show the module in its place on the space station")
    parser.add_argument("--show", action="store_true", help="open the figures")
    parser.add_argument("--out", default="results")
    args = parser.parse_args()

    # without --show the figures are only saved: no window is needed
    if not args.show:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from era.plotting import WalkPlotter

    # the controller
    q_dot_limit = args.qd_limit
    if q_dot_limit == 0:
        q_dot_limit = None
    params = ControllerParams(gain=args.gain, feedforward=not args.no_feedforward,
                              damping=args.damping, q_dot_limit=q_dot_limit)
    config = WalkConfig(dt=args.dt, joint_noise_std=args.noise)

    # the mission (--carry only fills in what is not given)
    payload_at = args.payload
    route = args.route
    if args.carry:
        if payload_at is None:
            payload_at = CARRY_PAYLOAD
        if route is None:
            route = CARRY_ROUTE
    if route is None:
        route = DEFAULT_ROUTE

    arm = EraArm()
    station = Station()
    payload = None
    if payload_at is not None:
        payload = Payload(fixture_from_text(station, payload_at))

    # the walk
    walker = Walker(arm, station, params, config, payload=payload)
    base_text, tip_text = args.start.split()
    walker.start(fixture_from_text(station, base_text), fixture_from_text(station, tip_text))
    mission, names = parse_mission(route, station)
    log = walker.run(mission)
    print_summary(log, names, payload)

    # the figures
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    plotter = WalkPlotter(log, arm, station, payload)
    plotter.scene_figure(out / "walk_scene.png")
    plotter.timeline_figure(params.q_dot_limit, config.min_clearance, out / "walk_timeline.png")
    print(f"figures saved in {out}/")

    if args.swift:
        from era.viewer import SwiftWalkReplay
        replay = SwiftWalkReplay(log, arm, station, payload, speedup=args.speedup,
                                 meshes=not args.simple, iss=args.iss)
        replay.play()
    if args.show:
        plt.show()


if __name__ == "__main__":
    main()
