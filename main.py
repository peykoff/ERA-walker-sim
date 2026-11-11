"""
Walk of the ERA-like arm on the station module.

    python main.py                              # default route, figures in results/
    python main.py --route "2,90 4,45 5,0"      # fixtures as "meters along the axis,degrees around"
    python main.py --carry                      # relay transport of a payload along the module
    python main.py --payload "-2.5,45" --route "pick place:0.5,45 -1,90"   # own mission
    python main.py --swift                      # replay in the browser (add it to any command)
    python experiments.py                       # the experiments of the report

In --route, "s,phi" is a step onto that fixture, "pick" grasps the payload and "place:s,phi"
puts it on that fixture.
"""

from __future__ import annotations

import argparse
from pathlib import Path

import matplotlib
import numpy as np

from era import ControllerParams, EraArm, Payload, Station, WalkConfig, Walker

DEFAULT_START = "-4,90 -1,90"
DEFAULT_ROUTE = "2,90 4,45 5,0 2,-45 -1,-90"
CARRY_PAYLOAD = "-2.5,45"
CARRY_ROUTE = "pick place:0.5,45 -1,90 pick place:3.5,45 2,90 pick place:5.5,0"


def parse_fixture(text: str):
    return tuple(float(v) for v in text.split(","))


def parse_mission(text: str, station: Station):
    """Text of --route -> list of actions for Walker.run, and a readable name for each."""
    mission, names = [], []
    for item in text.split():
        if item == "pick":
            mission.append(("pick",))
            names.append("payload")
        elif item.startswith("place:"):
            f = parse_fixture(item[6:])
            mission.append(("place", station.fixture(*f)))
            names.append(f"{f[0]:.1f},{f[1]:.0f}")
        else:
            f = parse_fixture(item)
            mission.append(("step", station.fixture(*f)))
            names.append(f"{f[0]:.1f},{f[1]:.0f}")
    return mission, names


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--start", default=DEFAULT_START, help="fixtures held at the start: base, then free gripper")
    ap.add_argument("--route", default=None, help="actions, in order (see above)")
    ap.add_argument("--payload", default=None, help="fixture where the payload stands at the start")
    ap.add_argument("--carry", action="store_true", help="preset: relay transport of a payload")
    ap.add_argument("--gain", type=float, default=1.0, help="lambda [1/s]")
    ap.add_argument("--no-feedforward", action="store_true")
    ap.add_argument("--damping", type=float, default=0.0, help="sigma^2 of the damped pseudo-inverse")
    ap.add_argument("--qd-limit", type=float, default=0.05, help="joint speed limit [rad/s], 0 = none")
    ap.add_argument("--noise", type=float, default=0.0, help="std of the joint velocity noise [rad/s]")
    ap.add_argument("--dt", type=float, default=0.1)
    ap.add_argument("--swift", action="store_true", help="replay in Swift")
    ap.add_argument("--speedup", type=float, default=20.0, help="replay speed in Swift")
    ap.add_argument("--simple", action="store_true", help="Swift: plain cylinders instead of the Blender models")
    ap.add_argument("--iss", action="store_true", help="Swift: show the module in its place on the space station")
    ap.add_argument("--show", action="store_true", help="open the figures")
    ap.add_argument("--out", default="results")
    args = ap.parse_args()

    if not args.show:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from era.plotting import WalkPlotter

    arm, station = EraArm(), Station()
    params = ControllerParams(gain=args.gain, feedforward=not args.no_feedforward, damping=args.damping,
                              q_dot_limit=args.qd_limit or None)
    config = WalkConfig(dt=args.dt, joint_noise_std=args.noise)
    payload_at = args.payload or (CARRY_PAYLOAD if args.carry else None)
    route = args.route or (CARRY_ROUTE if args.carry else DEFAULT_ROUTE)
    payload = Payload(station.fixture(*parse_fixture(payload_at))) if payload_at else None
    walker = Walker(arm, station, params, config, payload=payload)

    base, tip = (parse_fixture(f) for f in args.start.split())
    walker.start(station.fixture(*base), station.fixture(*tip))
    mission, names = parse_mission(route, station)
    log = walker.run(mission)

    # clearance over the whole action; conditioning only where the Jacobian is used (lift and approach)
    print(f"{'#':>2} {'action':>6} {'target (m, deg)':>16} {'final error':>22} {'min clearance':>14} {'max cond(J)':>12}")
    step, phase, clearance, cond = (log.array(n) for n in ("step", "phase", "clearance", "cond"))
    carried = log.array("payload_clearance") if payload else None
    for k, name in enumerate(names):
        m = step == k
        clr = clearance[m].min()
        if payload is not None and log.kinds[k] == "place":
            clr = min(clr, carried[m & (phase == 1)].min())
        print(f"{k + 1:>2} {log.kinds[k]:>6} {name:>16} {log.latch_pos_mm[k]:>10.3f} mm {log.latch_rot_deg[k]:>6.3f} deg "
              f"{clr:>12.2f} m {cond[m & (phase != 1)].max():>12.1f}")
    print(f"total time: {log.t[-1] / 60:.1f} min")
    if payload is not None:
        print(f"payload moved {np.linalg.norm(payload.pose.t - payload.start.t):.2f} m from where it started")

    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    plotter = WalkPlotter(log, arm, station, payload)
    plotter.scene_figure(out / "walk_scene.png")
    plotter.timeline_figure(params.q_dot_limit, config.min_clearance, out / "walk_timeline.png")
    print(f"figures saved in {out}/")

    if args.swift:
        from era.viewer import SwiftWalkReplay
        SwiftWalkReplay(log, arm, station, payload, speedup=args.speedup, meshes=not args.simple, iss=args.iss).play()
    if args.show:
        plt.show()


if __name__ == "__main__":
    main()
