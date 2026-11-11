"""
Experiments of the report. Each one isolates one concept and compares it with a prediction:

  gain        1. gain lambda: lag v / lambda without feedforward, stability limit lambda * dt < 2
  feedforward 2. feedforward on / off on one step: lag, error at the latch, time to settle
  damping     3. stretching the arm past its reach: pseudo-inverse vs damped pseudo-inverse
  noise       4. noisy joints: open loop (lambda = 0) vs closed loop
  drift       5. noisy encoders over 16 steps: a latch that aligns the gripper vs one that does not
  reach       6. map of the fixtures that the free gripper can hold from one base
  transfer    7. transfer between fixtures in joint space vs along a Cartesian straight line

    python experiments.py                  # all of them (about 5 minutes, most of it for the map)
    python experiments.py gain drift       # only some

Figures and a text summary are saved in results/experiments/.
"""

from __future__ import annotations

import sys
from pathlib import Path
from typing import Dict, List

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import spatialmath as sm
from matplotlib.patches import Patch

from era import ControllerParams, EraArm, Station, WalkConfig, Walker, WalkLog
from era.plotting import AQUA, BLUE, GRID, INK, MUTED, ORANGE, RED, WalkPlotter
from main import DEFAULT_ROUTE, DEFAULT_START, parse_fixture, parse_mission

OUT = Path(__file__).parent / "results" / "experiments"
UP = sm.SE3(0, 0, -0.5)    # from a fixture to the point 0.5 m above it (the gripper z points into the station)


class ExperimentSuite:
    """Runs the experiments, prints a table for each one and saves the figures."""

    def __init__(self, out: Path = OUT) -> None:
        self.out = out
        self.out.mkdir(parents=True, exist_ok=True)
        self.arm, self.station = EraArm(), Station()
        self.lines: List[str] = []

    # ------------------------------------------------------------------ helpers
    def say(self, text: str = "") -> None:
        print(text)
        self.lines.append(text)

    def walker(self, params: ControllerParams = None, config: WalkConfig = None, seed: int = 0,
               start: str = DEFAULT_START) -> Walker:
        """A walker standing on the start fixtures."""
        w = Walker(self.arm, self.station, params or ControllerParams(), config or WalkConfig(), seed=seed)
        base, tip = (self.station.fixture(*parse_fixture(f)) for f in start.split())
        w.start(base, tip)
        return w

    def default_walk(self, params: ControllerParams = None, config: WalkConfig = None, seed: int = 0) -> WalkLog:
        mission, _ = parse_mission(DEFAULT_ROUTE, self.station)
        return self.walker(params, config, seed).run(mission)

    def save(self, fig, name: str) -> None:
        fig.tight_layout()
        fig.savefig(self.out / name, dpi=150)
        plt.close(fig)

    # ------------------------------------------------------------------ 1. gain
    def gain(self) -> None:
        """Lift of 0.5 m at v = 3 cm/s. Without feedforward the error settles where lambda * e = v.
        In discrete time e[k+1] = (1 - lambda dt) e[k]: the loop is stable only if lambda dt < 2."""
        cfg = WalkConfig()
        v, dt = cfg.cart_speed, cfg.dt
        gains = [0.25, 0.5, 1, 2, 5, 10, 15, 19]
        lag: Dict[str, list] = {"feedback only": [], "feedback + feedforward": []}
        for g in gains:
            for name, ff in (("feedback only", False), ("feedback + feedforward", True)):
                w = self.walker(ControllerParams(gain=g, feedforward=ff, q_dot_limit=None))
                T0 = self.arm.fkine(w.q, w.base)
                w.line(T0, T0 * UP, cfg.lift / v)
                lag[name].append(1000 * w.log.err_pos[-1])
        self.say("\n== 1. Gain: error at the end of the lift [mm]  (v = 3 cm/s, dt = 0.1 s, no speed limit)")
        self.say("lambda [1/s]            " + "".join(f"{g:>9g}" for g in gains))
        self.say("predicted v/lambda      " + "".join(f"{1000 * v / g:>9.3f}" for g in gains))
        for name, values in lag.items():
            self.say(f"{name:24s}" + "".join(f"{e:>9.3f}" for e in values))

        # stability: a still reference 10 mm away from the gripper
        ratios = [0.3, 1.5, 1.9, 2.1]
        runs = {}
        for r in ratios:
            w = self.walker(ControllerParams(gain=r / dt, q_dot_limit=None))
            T0 = self.arm.fkine(w.q, w.base) * sm.SE3(0.01, 0, 0)
            w.line(T0, T0, 4.0)                       # still reference: the error only decays (or grows)
            runs[r] = 1000 * w.log.array("err_pos")
        self.say("\nstability: error after 3 s, starting from 10 mm  (predicted: 10 * |1 - lambda dt|^30)")
        for r, e in runs.items():
            self.say(f"  lambda dt = {r:3.1f}:  measured {e[30]:10.4g} mm   predicted {10 * abs(1 - r) ** 30:10.4g} mm")

        fig, axes = plt.subplots(1, 2, figsize=(11, 4))
        ax = axes[0]
        lam = np.geomspace(gains[0], gains[-1], 100)
        ax.loglog(gains, lag["feedback only"], "o-", color=BLUE, lw=2, ms=6, label="feedback only")
        ax.loglog(lam, 1000 * v / lam, color=INK, lw=1, ls="--", label="predicted v/λ", zorder=3)
        ff = np.maximum(lag["feedback + feedforward"], 1e-6)
        ax.loglog(gains, ff, "s-", color=ORANGE, lw=2, ms=6, label="feedback + feedforward")
        ax.set_xlabel("gain λ [1/s]")
        ax.set_ylabel("error at the end of the lift [mm]")
        ax.set_title("Lag of the lift (v = 3 cm/s)")
        ax.legend()
        ax = axes[1]
        k = np.arange(len(runs[ratios[0]]))
        colors = [AQUA, BLUE, ORANGE, RED]
        for (r, e), c in zip(runs.items(), colors):
            ax.semilogy(k, np.maximum(e, 1e-9), "o", color=c, ms=3.5, label=f"λ·dt = {r}")
            ax.semilogy(k, np.maximum(10 * abs(1 - r) ** k, 1e-9), color=c, lw=1, alpha=0.7)
        ax.set_ylim(1e-6, 1e4)
        ax.set_xlabel("sample k (dt = 0.1 s)")
        ax.set_ylabel("position error [mm]")
        ax.set_title("Still reference 10 mm away: dots = simulation, lines = 10·|1 − λ·dt|^k", fontsize=10)
        ax.legend(ncols=2, fontsize=8)
        self.save(fig, "1_gain.png")

    # ------------------------------------------------------------------ 2. feedforward
    def feedforward(self) -> None:
        """One step with lambda = 1. Without feedforward the gripper lags v / lambda = 30 mm behind
        the reference; after the reference stops the lag decays as (1 - lambda dt)^k during the hold."""
        cfg = WalkConfig()
        mission, _ = parse_mission(DEFAULT_ROUTE, self.station)
        n_line = int(np.ceil(cfg.lift / cfg.cart_speed / cfg.dt - 1e-9))
        n_hold = int(round(cfg.settle / cfg.dt))
        logs = {}
        self.say("\n== 2. Feedforward: one step, lambda = 1 1/s")
        self.say(f"{'':24s}{'lag lift':>10}{'lag approach':>14}{'at latch':>10}{'time to 1 mm':>14}")
        for name, ff in (("feedback only", False), ("feedback + feedforward", True)):
            log = self.walker(ControllerParams(gain=1.0, feedforward=ff)).run(mission[:1])
            logs[name] = log
            e, phase = 1000 * log.array("err_pos"), log.array("phase")
            lift_end = np.flatnonzero(phase == 0)[-1]
            i0 = np.flatnonzero(phase == 2)[0] + n_line          # the approach reference stops here
            below = np.flatnonzero(e[i0:] < 1.0)
            settle = f"{below[0] * cfg.dt:.1f} s" if len(below) else f"> {cfg.settle:g} s"
            self.say(f"{name:24s}{e[lift_end]:>8.2f}mm{e[i0 - 1]:>12.2f}mm{log.latch_pos_mm[-1]:>8.3f}mm{settle:>14}")
        v = cfg.cart_speed
        self.say(f"predicted (no feedforward): lag {1000 * v:.0f} mm, at the latch {1000 * v * 0.9 ** n_hold:.2f} mm, "
                 f"time to 1 mm {np.log(1000 * v) / -np.log(0.9) * cfg.dt:.1f} s")

        fig, ax = plt.subplots(figsize=(11, 3.6))
        for (name, log), c in zip(logs.items(), (BLUE, ORANGE)):
            ax.semilogy(log.array("t"), np.maximum(1000 * log.array("err_pos"), 1e-6), color=c, lw=1.5, label=name)
        log = logs["feedback only"]
        t, phase = log.array("t"), log.array("phase")
        for p, label in ((0, "lift"), (1, "transfer (joint space)"), (2, "approach + hold")):
            m = phase == p
            ax.axvspan(t[m][0], t[m][-1], color="#eef0f3" if p == 1 else "white", lw=0, zorder=0)
            ax.text(t[m].mean(), 3e2, label, ha="center", fontsize=8, color=MUTED)
        ax.axhline(1000 * v, color=MUTED, lw=1, ls="--")
        ax.text(t[0], 1000 * v * 1.15, " predicted lag v/λ = 30 mm", fontsize=8, color=MUTED)
        ax.set_ylim(1e-6, 1e3)
        ax.set_xlabel("time [s]")
        ax.set_ylabel("position error [mm]")
        ax.set_title("One step with λ = 1: the feedforward removes the lag of the Cartesian phases")
        ax.legend(loc="lower right")
        self.save(fig, "2_feedforward.png")

    # ------------------------------------------------------------------ 3. damping
    def damping(self) -> None:
        """The free gripper follows a straight line along the module, 0.5 m above it, away from the
        base. The elbow opens; when it is straight J loses rank (smallest singular value s -> 0).
        Pseudo-inverse: |q_dot| grows like 1 / s. Damped: |q_dot| <= |v| / (2 sigma), but only
        s^2 / (s^2 + sigma^2) of the velocity is realized, so the gripper falls behind."""
        base_s, end_s, speed = -4.0, 5.8, 0.05
        s_reach = base_s + np.sqrt((2 * self.arm.WRIST_C + 2 * self.arm.LIMB) ** 2 - 0.5 ** 2)
        runs = {}
        for s2 in [0.0, 0.001, 0.01, 0.1]:
            w = self.walker(ControllerParams(damping=s2))
            T0 = self.arm.fkine(w.q, w.base)
            w.line(T0, T0 * UP, 0.5 / 0.03)
            n0 = len(w.log)
            w.line(T0 * UP, self.station.fixture(end_s, 90) * self.arm.FLIP * UP, (end_s - T0.t[0]) / speed)
            log = w.log
            q = log.array("q")[n0:]
            runs[s2] = dict(s=T0.t[0] + speed * (log.array("t")[n0:] - log.t[n0]),
                            err=1000 * log.array("err_pos")[n0:], err_rot=log.array("err_rot")[n0:],
                            qd=np.abs(log.array("q_dot_demand")[n0:]).max(axis=1), elbow=np.rad2deg(q[:, 3]),
                            sv=np.array([np.linalg.svd(self.arm.jacobian(qk, w.base), compute_uv=False)[-1] for qk in q]))
        pinv = runs[0.0]
        s_sing = pinv["s"][np.flatnonzero(np.diff(np.sign(pinv["elbow"])))[0]]
        self.say(f"\n== 3. Damping: straight line along the module, base at s = {base_s:g} m, joint limit 0.05 rad/s")
        self.say(f"the elbow becomes straight at s = {s_sing:.2f} m (distance {s_sing - base_s:.2f} m); "
                 f"reach limit 2c + 2L: s = {s_reach:.2f} m")
        self.say(f"{'sigma^2':>8}{'min s(J)':>10}{'max |qd| asked':>16}{'bound |v|/2sigma':>18}"
                 f"{'max err s<4':>13}{'limit hit at':>14}{'max err':>10}")
        for s2, r in runs.items():
            v = speed + r["err"] / 1000 + r["err_rot"]                 # |v* + lambda e| <= |v*| + lambda |e|, lambda = 1
            bound = f"{(v / (2 * np.sqrt(s2))).max():.3f}" if s2 > 0 else "-"
            early = r["s"] < 4.0
            hit = r["s"][np.flatnonzero(r["qd"] > 0.05)[0]]
            self.say(f"{s2:>8g}{r['sv'].min():>10.3f}{r['qd'].max():>11.3f}rad/s{bound:>18}"
                     f"{r['err'][early].max():>11.2f}mm{hit:>12.2f} m{r['err'].max():>8.0f}mm")

        fig, axes = plt.subplots(3, 1, figsize=(10, 7.5), sharex=True)
        for (s2, r), col in zip(runs.items(), [BLUE, AQUA, ORANGE, RED]):
            label = "pseudo-inverse" if s2 == 0 else f"damped, σ² = {s2:g}"
            axes[0].semilogy(r["s"], np.maximum(r["err"], 1e-3), color=col, lw=1.5, label=label)
            axes[1].semilogy(r["s"], r["qd"], color=col, lw=1.5)
            axes[2].semilogy(r["s"], r["sv"], color=col, lw=1.5)
        axes[1].axhline(0.05, color=RED, lw=1, ls="--")
        axes[1].text(pinv["s"][0], 0.06, " joint speed limit", color=RED, fontsize=8)
        for ax in axes:
            ax.axvline(s_sing, color=INK, lw=1, ls=":")
            ax.axvline(s_reach, color=MUTED, lw=1, ls="--")
        axes[0].text(s_sing, 2e-2, "elbow straight ", fontsize=8, color=INK, ha="right")
        axes[0].text(s_reach, 2e-2, " reach limit", fontsize=8, color=MUTED)
        axes[0].set_ylabel("position error [mm]")
        axes[0].set_title("Following a line until the elbow is straight (joint speed limit on)")
        axes[0].legend(fontsize=8, loc="upper left")
        axes[1].set_ylabel("max |q̇| asked [rad/s]")
        axes[2].set_ylabel("smallest singular\nvalue of J")
        axes[2].set_xlabel("position of the reference along the module, s [m]")
        self.save(fig, "3_damping.png")

    # ------------------------------------------------------------------ 4. noise
    def noise(self) -> None:
        """Noise on the joint speeds, std sigma. Open loop the joint errors add up: the gripper
        error grows like sigma ||J|| sqrt(dt t). Closed loop it stays near sigma ||J|| sqrt(dt / (lambda (2 - lambda dt)))."""
        sigma = 0.002
        cfg = WalkConfig(joint_noise_std=sigma)
        runs = {"closed loop (λ = 1)": self.default_walk(ControllerParams(), cfg, seed=1),
                "open loop (λ = 0)": self.default_walk(ControllerParams(gain=0.0), WalkConfig(joint_noise_std=sigma, joint_gain=0.0), seed=1)}
        dt, lam = cfg.dt, 1.0
        self.say(f"\n== 4. Noise on the joint speeds, std {sigma} rad/s (4 % of the speed limit)")
        fig, ax = plt.subplots(figsize=(11, 3.8))
        for (name, log), col in zip(runs.items(), (BLUE, ORANGE)):
            t, e, step = log.array("t"), 1000 * log.array("err_pos"), log.array("step")
            jn = np.sqrt(np.mean([np.sum(self.arm.jacobian(q, log.bases[s])[:3] ** 2)
                                  for q, s in zip(log.q[::20], step[::20])]))      # RMS of ||J_pos||_F
            ax.semilogy(t, np.maximum(e, 1e-3), color=col, lw=1, label=name)
            latch = np.array(log.latch_pos_mm)
            self.say(f"{name:22s} RMS error {np.sqrt(np.mean(e ** 2)):7.2f} mm   at the latches: "
                     + " ".join(f"{x:6.1f}" for x in latch) + " mm")
            if name.startswith("closed"):
                pred = 1000 * sigma * jn * np.sqrt(dt / (lam * (2 - lam * dt)))
                self.say(f"{'':22s} predicted RMS {pred:5.2f} mm  (||J_pos||_F = {jn:.1f} m)")
                ax.axhline(pred, color=col, lw=1, ls="--")
            else:
                starts = np.array([t[step == k][0] for k in range(len(log.kinds))])
                tau = t - starts[step]
                pred = 1000 * sigma * jn * np.sqrt(dt * tau)
                ax.semilogy(t, pred, color=col, lw=1, ls="--")
                self.say(f"{'':22s} predicted at the latches: "
                         + " ".join(f"{pred[step == k][-1]:6.1f}" for k in range(len(log.kinds))) + " mm")
        # one run is one draw of a random walk: compare the RMS over several runs with the prediction
        open_runs = [self.default_walk(ControllerParams(gain=0.0), WalkConfig(joint_noise_std=sigma, joint_gain=0.0), seed=s)
                     for s in range(2, 10)]
        rms = np.sqrt(np.mean(np.array([r.latch_pos_mm for r in open_runs]) ** 2, axis=0))
        self.say(f"{'':22s} RMS at the latches over 8 more runs: " + " ".join(f"{x:6.1f}" for x in rms) + " mm")
        ax.set_ylim(1e-2, 1e3)
        ax.set_xlabel("time [s]")
        ax.set_ylabel("position error [mm]")
        ax.set_title("Noisy joints (σ = 0.002 rad/s): dashed = prediction")
        ax.legend(loc="lower right")
        self.save(fig, "4_noise.png")

    # ------------------------------------------------------------------ 5. drift over the steps
    def drift(self, n_steps: int = 16, seeds: int = 4) -> None:
        """Encoder noise. The controller always takes its new base from the map of the station.
        If the latch pulls the gripper onto the fixture, the error of a step is forgotten at the
        next latch. If it does not, the true base is where the gripper arrived: its error moves
        the next step, whose error adds to it, and so on (random walk: at least like sqrt(N))."""
        sigma = 1e-4
        fixtures = [(-2.0 if k % 2 == 0 else 2.0, 90.0 - 45.0 * k) for k in range(n_steps + 2)]   # around the module
        start = " ".join(f"{s},{p}" for s, p in fixtures[:2])
        targets = [self.station.fixture(*f) for f in fixtures[2:]]
        result = {}
        for aligns in (True, False):
            latch, base_err = np.zeros((seeds, n_steps)), np.zeros((seeds, n_steps))
            for seed in range(seeds):
                w = self.walker(config=WalkConfig(sensor_noise_std=sigma, latch_aligns=aligns), seed=seed, start=start)
                for k, target in enumerate(targets):
                    w.step_to(target)
                    latch[seed, k] = w.log.latch_pos_mm[-1]
                    base_err[seed, k] = 1000 * np.linalg.norm(w.base.t - target.t)
            result[aligns] = (latch, base_err)
        n = np.arange(1, n_steps + 1)
        names = {True: "latch aligns the gripper", False: "latch does not align"}
        self.say(f"\n== 5. Encoder noise {sigma} rad, {n_steps} steps around the module (two turns), {seeds} runs each")
        self.say(f"{'':26s}{'latch error, steps 1-4':>24}{'steps 13-16':>14}{'true base off the fixture':>28}")
        for aligns, (latch, base_err) in result.items():
            self.say(f"{names[aligns]:26s}{latch[:, :4].mean():>22.2f}mm{latch[:, -4:].mean():>12.2f}mm"
                     f"{base_err[:, -1].mean():>26.2f}mm")
        fit = np.polyfit(np.log(n), np.log(result[False][0].mean(axis=0)), 1)
        self.say(f"latch that does not align: the error grows like N^{fit[0]:.2f}")

        fig, ax = plt.subplots(figsize=(8, 4))
        for (aligns, (latch, _)), col in zip(result.items(), (BLUE, ORANGE)):
            for row in latch:
                ax.semilogy(n, row, color=col, lw=0.8, alpha=0.4)
            ax.semilogy(n, latch.mean(axis=0), "o-", color=col, lw=2, ms=5, label=names[aligns])
        ax.semilogy(n, np.exp(fit[1]) * n ** fit[0], color=MUTED, lw=1, ls="--", label=f"fit ∝ N^{fit[0]:.2f}")
        ax.set_xlabel("step N")
        ax.set_ylabel("error of the gripper at the latch [mm]")
        ax.set_title(f"Encoder noise σ = {sigma:g} rad over two turns around the module (thin = single runs)")
        ax.legend()
        self.save(fig, "5_drift.png")

    # ------------------------------------------------------------------ 6. reach map
    def reach(self) -> None:
        """From a base, which fixtures can the free gripper hold? On a long module (no ends), a
        grid of fixtures every 0.5 m and 15 degrees. Holding a fixture straight, the yaw joints are
        0.8 m above both fixtures, so along the same line the reach is at most 2 c + 2 L = 9.6 m."""
        cfg = WalkConfig()
        long_module = Station(length=26.0)
        w = Walker(self.arm, long_module, config=cfg)
        w.base = w.base_est = long_module.fixture(0.0, 90.0)
        q_ref = np.array([0, 0, 0.8, -1.6, 0.8, 0, 0.0])
        ds = np.arange(-10.0, 10.01, 0.5)
        phis = np.arange(-180.0, 180.0, 15.0)
        kind = np.zeros((len(phis), len(ds)), dtype=int)     # 0 out of reach, 1 through the module, 2 singular, 3 good
        cond = np.full(kind.shape, np.nan)
        for i, phi in enumerate(phis):
            for j, s in enumerate(ds):
                if abs(s) < 1.0 and abs(((phi - 90 + 180) % 360) - 180) < 30:
                    continue                                   # the base gripper stands there
                cands = w.postures(long_module.fixture(s, phi) * self.arm.FLIP, q_ref)
                clear = [q for q in cands if w.clearance(q, w.base) >= cfg.min_clearance]
                conds = [w.cond(q) for q in clear]
                if not cands:
                    continue
                kind[i, j] = 1 if not clear else (3 if min(conds) <= cfg.max_cond else 2)
                if clear:
                    cond[i, j] = min(conds)
        row = list(phis).index(90.0)
        good = ds[kind[row] == 3]
        self.say("\n== 6. Reach from a base at phi = 90 deg (long module, grid 0.5 m x 15 deg)")
        counts = [int((kind == k).sum()) for k in range(4)]
        self.say(f"fixtures: {counts[3]} good, {counts[2]} only near a singularity (cond > 50), "
                 f"{counts[1]} only with the arm through the module, {counts[0]} out of reach")
        self.say(f"along phi = 90: good from |ds| = {np.abs(good).min():.1f} to {np.abs(good).max():.1f} m "
                 f"(predicted limit 2c + 2L = {2 * self.arm.WRIST_C + 2 * self.arm.LIMB:.1f} m)")
        side = kind[:, np.abs(ds) <= 0.01].ravel()
        self.say("same s, other angles: " + ", ".join(f"{int(p)}" for p, k in zip(phis, side) if k == 3) + " deg are good")

        fig, ax = plt.subplots(figsize=(10, 4.6))
        extent = (ds[0] - 0.25, ds[-1] + 0.25, phis[0] - 7.5, phis[-1] + 7.5)
        flat = {0: "#f1f2f4", 1: "#f6c3ae", 2: "#9aa3ad"}
        rgb = np.zeros(kind.shape + (3,))
        for k, hexcolor in flat.items():
            rgb[kind == k] = matplotlib.colors.to_rgb(hexcolor)
        ax.imshow(rgb, origin="lower", extent=extent, aspect="auto", interpolation="nearest")
        shown = np.where(kind == 3, cond, np.nan)
        im = ax.imshow(shown, origin="lower", extent=extent, aspect="auto", interpolation="nearest",
                       cmap="Blues", vmin=0, vmax=cfg.max_cond)
        ax.plot(0, 90, marker="s", color=INK, ms=8)
        ax.text(0.4, 98, "base", fontsize=8, color=INK)
        for x in (-9.6, 9.6):
            ax.axvline(x, color=INK, lw=1, ls=":")
        ax.set_xlabel("distance along the module from the base, Δs [m]")
        ax.set_ylabel("angle around the module, φ [deg]")
        ax.set_yticks(np.arange(-180, 181, 45))
        ax.set_title("Fixtures that the free gripper can hold from one base (dotted: 2c + 2L = 9.6 m)")
        ax.grid(False)
        fig.colorbar(im, ax=ax, label="cond(J), best clear posture", fraction=0.04, pad=0.02)
        ax.legend(handles=[Patch(color=flat[0], label="out of reach"), Patch(color=flat[1], label="only through the module"),
                           Patch(color=flat[2], label="only with cond(J) > 50")],
                  loc="upper center", bbox_to_anchor=(0.5, -0.16), ncols=3, fontsize=8)
        self.save(fig, "6_reach.png")

    # ------------------------------------------------------------------ 7. transfer
    def transfer(self) -> None:
        """Default walk with the transfer in joint space (planned) or along a straight line (Cartesian)."""
        logs = {"joint space": self.default_walk(),
                "Cartesian line": self.default_walk(config=WalkConfig(transfer="cartesian"))}
        limit = ControllerParams().q_dot_limit
        self.say("\n== 7. Transfer between fixtures, default walk (5 steps)")
        self.say(f"{'':16s}{'time':>8}{'min clearance':>15}{'max cond(J)':>13}{'max |qd|/limit':>16}"
                 f"{'gripper path':>14}{'joint motion':>14}{'max latch err':>15}")
        for name, log in logs.items():
            m = log.array("phase") == 1
            x = log.array("x")
            step = log.array("step")
            path = sum(np.linalg.norm(np.diff(x[m & (step == k)], axis=0), axis=1).sum() for k in range(len(log.kinds)))
            q = log.array("q")
            joint = sum(np.abs(np.diff(q[m & (step == k)], axis=0)).sum() for k in range(len(log.kinds)))
            qd = np.abs(log.array("q_dot_demand")[m]).max(axis=1) / limit
            self.say(f"{name:16s}{m.sum() * 0.1 / 60:>6.1f}min{log.array('clearance')[m].min():>13.2f} m"
                     f"{log.array('cond')[m].max():>13.0f}{qd.max():>16.1f}{path:>12.1f} m{joint:>10.1f} rad"
                     f"{max(log.latch_pos_mm):>12.2f} mm")
            per = [log.array("clearance")[m & (step == k)].min() for k in range(len(log.kinds))]
            self.say(f"{'':16s}min clearance per step: " + " ".join(f"{c:5.2f}" for c in per) + " m")

        fig, axes = plt.subplots(2, 1, figsize=(11, 5.5), sharex=False)
        for (name, log), col in zip(logs.items(), (BLUE, ORANGE)):
            t = log.array("t") / 60
            axes[0].plot(t, log.array("clearance"), color=col, lw=1.5, label=name)
            axes[1].semilogy(t, log.array("cond"), color=col, lw=1.5, label=name)
        axes[0].axhline(WalkConfig().min_clearance, color=RED, lw=1, ls="--")
        axes[0].axhline(0.0, color=INK, lw=0.8)
        axes[0].set_ylabel("clearance [m]")
        axes[0].set_title("Distance between the arm body and the module (below 0 = through the module)")
        axes[0].legend(loc="lower right")
        axes[1].set_ylabel("cond(J)")
        axes[1].set_xlabel("time [min]")
        axes[1].set_title("Condition number of the Jacobian")
        self.save(fig, "7_transfer.png")
        WalkPlotter(logs["Cartesian line"], self.arm, self.station).scene_figure(self.out / "7_transfer_cartesian_scene.png")
        plt.close("all")

    # ------------------------------------------------------------------ all
    ORDER = ["gain", "feedforward", "damping", "noise", "drift", "reach", "transfer"]

    def run(self, names: List[str]) -> None:
        for name in names or self.ORDER:
            getattr(self, name)()
        (self.out / "summary.txt").write_text("\n".join(self.lines) + "\n")
        print(f"\nfigures and summary.txt saved in {self.out}/")


if __name__ == "__main__":
    unknown = [n for n in sys.argv[1:] if n not in ExperimentSuite.ORDER]
    if unknown:
        raise SystemExit(f"unknown experiment(s) {unknown}; choose from {ExperimentSuite.ORDER}")
    ExperimentSuite().run(sys.argv[1:])
