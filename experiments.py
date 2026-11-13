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

import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import spatialmath as sm
from matplotlib.patches import Patch

from era import ControllerParams, EraArm, Station, WalkConfig, Walker
from era.plotting import AQUA, BLUE, INK, MUTED, ORANGE, RED, WalkPlotter
from main import DEFAULT_ROUTE, DEFAULT_START, fixture_from_text, parse_mission

OUT = Path(__file__).parent / "results" / "experiments"
UP = sm.SE3(0, 0, -0.5)    # from a fixture to the point 0.5 m above it (the gripper z points into the station)

# kinds of fixture in the reach map (experiment 6)
OUT_OF_REACH = 0
THROUGH_MODULE = 1    # reachable only with the arm through the module
SINGULAR = 2          # reachable only with cond(J) > max_cond
GOOD = 3


def format_row(values, spec, separator=""):
    """Numbers written one after the other: format_row([1, 2], ">5.1f") -> '  1.0  2.0'."""
    parts = []
    for value in values:
        parts.append(format(value, spec))
    return separator.join(parts)


class ExperimentSuite:
    """Runs the experiments, prints a table for each one and saves the figures."""

    ORDER = ["gain", "feedforward", "damping", "noise", "drift", "reach", "transfer"]

    def __init__(self, out=OUT):
        self.out = out
        self.out.mkdir(parents=True, exist_ok=True)
        self.arm = EraArm()
        self.station = Station()
        self.lines = []    # everything printed, for summary.txt

    # ------------------------------------------------------------------ helpers
    def say(self, text=""):
        print(text)
        self.lines.append(text)

    def walker(self, params=None, config=None, seed=0, start=DEFAULT_START):
        """A walker standing on the start fixtures."""
        if params is None:
            params = ControllerParams()
        if config is None:
            config = WalkConfig()
        w = Walker(self.arm, self.station, params, config, seed=seed)
        base_text, tip_text = start.split()
        w.start(fixture_from_text(self.station, base_text), fixture_from_text(self.station, tip_text))
        return w

    def default_walk(self, params=None, config=None, seed=0):
        """Log of the default walk (5 steps)."""
        mission, _ = parse_mission(DEFAULT_ROUTE, self.station)
        w = self.walker(params, config, seed)
        return w.run(mission)

    def save(self, fig, name):
        fig.tight_layout()
        fig.savefig(self.out / name, dpi=150)
        plt.close(fig)

    # ------------------------------------------------------------------ 1. gain
    def lift_lag(self, gain, feedforward):
        """Error [mm] at the end of a lift, without the joint speed limit."""
        cfg = WalkConfig()
        w = self.walker(ControllerParams(gain=gain, feedforward=feedforward, q_dot_limit=None))
        T0 = self.arm.fkine(w.q, w.base)
        w.line(T0, T0 * UP, cfg.lift / cfg.cart_speed)
        return 1000 * w.log.err_pos[-1]

    def gain(self):
        """Lift of 0.5 m at v = 3 cm/s. Without feedforward the error settles where lambda * e = v.
        In discrete time e[k+1] = (1 - lambda dt) e[k]: the loop is stable only if lambda dt < 2."""
        cfg = WalkConfig()
        v = cfg.cart_speed
        dt = cfg.dt

        # lag: error at the end of the lift, for each gain
        gains = [0.25, 0.5, 1, 2, 5, 10, 15, 19]
        predicted = []
        lag_feedback = []
        lag_feedforward = []
        for g in gains:
            predicted.append(1000 * v / g)
            lag_feedback.append(self.lift_lag(g, feedforward=False))
            lag_feedforward.append(self.lift_lag(g, feedforward=True))
        self.say("\n== 1. Gain: error at the end of the lift [mm]  (v = 3 cm/s, dt = 0.1 s, no speed limit)")
        self.say("lambda [1/s]            " + format_row(gains, ">9g"))
        self.say("predicted v/lambda      " + format_row(predicted, ">9.3f"))
        self.say(f"{'feedback only':24s}" + format_row(lag_feedback, ">9.3f"))
        self.say(f"{'feedback + feedforward':24s}" + format_row(lag_feedforward, ">9.3f"))

        # stability: a still reference 10 mm away from the gripper, the error only decays (or grows)
        ratios = [0.3, 1.5, 1.9, 2.1]    # lambda * dt
        errors = []                      # [mm] error at every sample, one array per ratio
        for r in ratios:
            w = self.walker(ControllerParams(gain=r / dt, q_dot_limit=None))
            T0 = self.arm.fkine(w.q, w.base) * sm.SE3(0.01, 0, 0)
            w.line(T0, T0, 4.0)
            errors.append(1000 * w.log.array("err_pos"))
        self.say("\nstability: error after 3 s, starting from 10 mm  (predicted: 10 * |1 - lambda dt|^30)")
        for i in range(len(ratios)):
            r = ratios[i]
            measured = errors[i][30]
            expected = 10 * abs(1 - r) ** 30
            self.say(f"  lambda dt = {r:3.1f}:  measured {measured:10.4g} mm   predicted {expected:10.4g} mm")

        fig, axes = plt.subplots(1, 2, figsize=(11, 4))
        ax = axes[0]
        lam = np.geomspace(gains[0], gains[-1], 100)
        ax.loglog(gains, lag_feedback, "o-", color=BLUE, lw=2, ms=6, label="feedback only")
        ax.loglog(lam, 1000 * v / lam, color=INK, lw=1, ls="--", label="predicted v/λ", zorder=3)
        ax.loglog(gains, np.maximum(lag_feedforward, 1e-6), "s-", color=ORANGE, lw=2, ms=6, label="feedback + feedforward")
        ax.set_xlabel("gain λ [1/s]")
        ax.set_ylabel("error at the end of the lift [mm]")
        ax.set_title("Lag of the lift (v = 3 cm/s)")
        ax.legend()

        ax = axes[1]
        k = np.arange(len(errors[0]))
        colors = [AQUA, BLUE, ORANGE, RED]
        for i in range(len(ratios)):
            r = ratios[i]
            ax.semilogy(k, np.maximum(errors[i], 1e-9), "o", color=colors[i], ms=3.5, label=f"λ·dt = {r}")
            ax.semilogy(k, np.maximum(10 * abs(1 - r) ** k, 1e-9), color=colors[i], lw=1, alpha=0.7)
        ax.set_ylim(1e-6, 1e4)
        ax.set_xlabel("sample k (dt = 0.1 s)")
        ax.set_ylabel("position error [mm]")
        ax.set_title("Still reference 10 mm away: dots = simulation, lines = 10·|1 − λ·dt|^k", fontsize=10)
        ax.legend(ncols=2, fontsize=8)
        self.save(fig, "1_gain.png")

    # ------------------------------------------------------------------ 2. feedforward
    def feedforward(self):
        """One step with lambda = 1. Without feedforward the gripper lags v / lambda = 30 mm behind
        the reference; after the reference stops the lag decays as (1 - lambda dt)^k during the hold."""
        cfg = WalkConfig()
        v = cfg.cart_speed
        mission, _ = parse_mission(DEFAULT_ROUTE, self.station)
        first_step = mission[:1]
        n_line = int(np.ceil(cfg.lift / cfg.cart_speed / cfg.dt - 1e-9))    # samples of the approach line
        n_hold = int(round(cfg.settle / cfg.dt))

        self.say("\n== 2. Feedforward: one step, lambda = 1 1/s")
        self.say(f"{'':24s}{'lag lift':>10}{'lag approach':>14}{'at latch':>10}{'time to 1 mm':>14}")
        logs = {}
        for name, ff in (("feedback only", False), ("feedback + feedforward", True)):
            log = self.walker(ControllerParams(gain=1.0, feedforward=ff)).run(first_step)
            logs[name] = log
            e = 1000 * log.array("err_pos")
            phase = log.array("phase")
            lift_end = np.flatnonzero(phase == 0)[-1]
            approach_end = np.flatnonzero(phase == 2)[0] + n_line    # the approach reference stops here
            below = np.flatnonzero(e[approach_end:] < 1.0)
            if len(below) > 0:
                settle = f"{below[0] * cfg.dt:.1f} s"
            else:
                settle = f"> {cfg.settle:g} s"
            self.say(f"{name:24s}{e[lift_end]:>8.2f}mm{e[approach_end - 1]:>12.2f}mm"
                     f"{log.latch_pos_mm[-1]:>8.3f}mm{settle:>14}")
        lag = 1000 * v
        at_latch = lag * 0.9 ** n_hold
        time_to_1mm = np.log(lag) / -np.log(0.9) * cfg.dt
        self.say(f"predicted (no feedforward): lag {lag:.0f} mm, at the latch {at_latch:.2f} mm, "
                 f"time to 1 mm {time_to_1mm:.1f} s")

        fig, ax = plt.subplots(figsize=(11, 3.6))
        colors = {"feedback only": BLUE, "feedback + feedforward": ORANGE}
        for name, log in logs.items():
            error = np.maximum(1000 * log.array("err_pos"), 1e-6)
            ax.semilogy(log.array("t"), error, color=colors[name], lw=1.5, label=name)
        # the three phases, in the background
        log = logs["feedback only"]
        t = log.array("t")
        phase = log.array("phase")
        for p, label in ((0, "lift"), (1, "transfer (joint space)"), (2, "approach + hold")):
            in_phase = phase == p
            if p == 1:
                background = "#eef0f3"
            else:
                background = "white"
            ax.axvspan(t[in_phase][0], t[in_phase][-1], color=background, lw=0, zorder=0)
            ax.text(t[in_phase].mean(), 3e2, label, ha="center", fontsize=8, color=MUTED)
        ax.axhline(1000 * v, color=MUTED, lw=1, ls="--")
        ax.text(t[0], 1000 * v * 1.15, " predicted lag v/λ = 30 mm", fontsize=8, color=MUTED)
        ax.set_ylim(1e-6, 1e3)
        ax.set_xlabel("time [s]")
        ax.set_ylabel("position error [mm]")
        ax.set_title("One step with λ = 1: the feedforward removes the lag of the Cartesian phases")
        ax.legend(loc="lower right")
        self.save(fig, "2_feedforward.png")

    # ------------------------------------------------------------------ 3. damping
    def damping(self):
        """The free gripper follows a straight line along the module, 0.5 m above it, away from the
        base. The elbow opens; when it is straight J loses rank (smallest singular value s -> 0).
        Pseudo-inverse: |q_dot| grows like 1 / s. Damped: |q_dot| <= |v| / (2 sigma), but only
        s^2 / (s^2 + sigma^2) of the velocity is realized, so the gripper falls behind."""
        base_s = -4.0
        end_s = 5.8
        speed = 0.05
        reach = 2 * self.arm.WRIST_C + 2 * self.arm.LIMB
        s_reach = base_s + np.sqrt(reach ** 2 - 0.5 ** 2)

        dampings = [0.0, 0.001, 0.01, 0.1]    # sigma^2 (0 = pseudo-inverse)
        runs = []
        for s2 in dampings:
            w = self.walker(ControllerParams(damping=s2))
            T0 = self.arm.fkine(w.q, w.base)
            w.line(T0, T0 * UP, 0.5 / 0.03)
            n0 = len(w.log)    # the line along the module starts here
            T_end = self.station.fixture(end_s, 90) * self.arm.FLIP * UP
            w.line(T0 * UP, T_end, (end_s - T0.t[0]) / speed)

            log = w.log
            q = log.array("q")[n0:]
            smallest_sv = []
            for q_k in q:
                singular_values = np.linalg.svd(self.arm.jacobian(q_k, w.base), compute_uv=False)
                smallest_sv.append(singular_values[-1])
            runs.append({
                "s": T0.t[0] + speed * (log.array("t")[n0:] - log.t[n0]),    # where the reference is
                "err": 1000 * log.array("err_pos")[n0:],
                "err_rot": log.array("err_rot")[n0:],
                "qd": np.abs(log.array("q_dot_demand")[n0:]).max(axis=1),
                "elbow": np.rad2deg(q[:, 3]),
                "sv": np.array(smallest_sv),
            })

        # the elbow is straight where its angle changes sign
        pinv = runs[0]
        sign_change = np.flatnonzero(np.diff(np.sign(pinv["elbow"])))[0]
        s_sing = pinv["s"][sign_change]
        self.say(f"\n== 3. Damping: straight line along the module, base at s = {base_s:g} m, joint limit 0.05 rad/s")
        self.say(f"the elbow becomes straight at s = {s_sing:.2f} m (distance {s_sing - base_s:.2f} m); "
                 f"reach limit 2c + 2L: s = {s_reach:.2f} m")
        self.say(f"{'sigma^2':>8}{'min s(J)':>10}{'max |qd| asked':>16}{'bound |v|/2sigma':>18}"
                 f"{'max err s<4':>13}{'limit hit at':>14}{'max err':>10}")
        for i in range(len(dampings)):
            s2 = dampings[i]
            r = runs[i]
            # |v* + lambda e| <= |v*| + lambda |e|, with lambda = 1
            v = speed + r["err"] / 1000 + r["err_rot"]
            if s2 > 0:
                bound = f"{(v / (2 * np.sqrt(s2))).max():.3f}"
            else:
                bound = "-"
            early = r["s"] < 4.0
            first_over_limit = np.flatnonzero(r["qd"] > 0.05)[0]
            hit = r["s"][first_over_limit]
            self.say(f"{s2:>8g}{r['sv'].min():>10.3f}{r['qd'].max():>11.3f}rad/s{bound:>18}"
                     f"{r['err'][early].max():>11.2f}mm{hit:>12.2f} m{r['err'].max():>8.0f}mm")

        fig, axes = plt.subplots(3, 1, figsize=(10, 7.5), sharex=True)
        colors = [BLUE, AQUA, ORANGE, RED]
        for i in range(len(dampings)):
            s2 = dampings[i]
            r = runs[i]
            if s2 == 0:
                label = "pseudo-inverse"
            else:
                label = f"damped, σ² = {s2:g}"
            axes[0].semilogy(r["s"], np.maximum(r["err"], 1e-3), color=colors[i], lw=1.5, label=label)
            axes[1].semilogy(r["s"], r["qd"], color=colors[i], lw=1.5)
            axes[2].semilogy(r["s"], r["sv"], color=colors[i], lw=1.5)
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
    def jacobian_norm(self, log):
        """RMS over the walk (every 20 samples) of the Frobenius norm of the position Jacobian."""
        step = log.array("step")
        squares = []
        for i in range(0, len(log.q), 20):
            J_pos = self.arm.jacobian(log.q[i], log.bases[step[i]])[:3]
            squares.append(np.sum(J_pos ** 2))
        return np.sqrt(np.mean(squares))

    def plot_noisy_walk(self, ax, name, log, color):
        """Plot the error of a noisy walk; print its RMS and its errors at the latches."""
        t = log.array("t")
        e = 1000 * log.array("err_pos")
        ax.semilogy(t, np.maximum(e, 1e-3), color=color, lw=1, label=name)
        rms = np.sqrt(np.mean(e ** 2))
        self.say(f"{name:22s} RMS error {rms:7.2f} mm   at the latches: "
                 + format_row(log.latch_pos_mm, "6.1f", " ") + " mm")

    def noise(self):
        """Noise on the joint speeds, std sigma. Open loop the joint errors add up: the gripper
        error grows like sigma ||J|| sqrt(dt t). Closed loop it stays near sigma ||J|| sqrt(dt / (lambda (2 - lambda dt)))."""
        sigma = 0.002
        lam = 1.0
        closed_cfg = WalkConfig(joint_noise_std=sigma)
        open_cfg = WalkConfig(joint_noise_std=sigma, joint_gain=0.0)
        dt = closed_cfg.dt
        closed_log = self.default_walk(ControllerParams(), closed_cfg, seed=1)
        open_log = self.default_walk(ControllerParams(gain=0.0), open_cfg, seed=1)
        self.say(f"\n== 4. Noise on the joint speeds, std {sigma} rad/s (4 % of the speed limit)")
        fig, ax = plt.subplots(figsize=(11, 3.8))

        # closed loop: the error stays near a constant level
        name = "closed loop (λ = 1)"
        self.plot_noisy_walk(ax, name, closed_log, BLUE)
        jn = self.jacobian_norm(closed_log)
        expected = 1000 * sigma * jn * np.sqrt(dt / (lam * (2 - lam * dt)))
        self.say(f"{'':22s} predicted RMS {expected:5.2f} mm  (||J_pos||_F = {jn:.1f} m)")
        ax.axhline(expected, color=BLUE, lw=1, ls="--")

        # open loop: the error grows like sqrt(time since the start of the action)
        name = "open loop (λ = 0)"
        self.plot_noisy_walk(ax, name, open_log, ORANGE)
        jn = self.jacobian_norm(open_log)
        t = open_log.array("t")
        step = open_log.array("step")
        n_actions = len(open_log.kinds)
        starts = []
        for k in range(n_actions):
            starts.append(t[step == k][0])
        tau = t - np.array(starts)[step]
        expected = 1000 * sigma * jn * np.sqrt(dt * tau)
        ax.semilogy(t, expected, color=ORANGE, lw=1, ls="--")
        expected_at_latches = []
        for k in range(n_actions):
            expected_at_latches.append(expected[step == k][-1])
        self.say(f"{'':22s} predicted at the latches: " + format_row(expected_at_latches, "6.1f", " ") + " mm")

        # one run is one draw of a random walk: compare the RMS over several runs with the prediction
        latches = []
        for seed in range(2, 10):
            log = self.default_walk(ControllerParams(gain=0.0), WalkConfig(joint_noise_std=sigma, joint_gain=0.0), seed=seed)
            latches.append(log.latch_pos_mm)
        rms = np.sqrt(np.mean(np.array(latches) ** 2, axis=0))
        self.say(f"{'':22s} RMS at the latches over 8 more runs: " + format_row(rms, "6.1f", " ") + " mm")

        ax.set_ylim(1e-2, 1e3)
        ax.set_xlabel("time [s]")
        ax.set_ylabel("position error [mm]")
        ax.set_title("Noisy joints (σ = 0.002 rad/s): dashed = prediction")
        ax.legend(loc="lower right")
        self.save(fig, "4_noise.png")

    # ------------------------------------------------------------------ 5. drift over the steps
    def drift(self, n_steps=16, seeds=4):
        """Encoder noise. The controller always takes its new base from the map of the station.
        If the latch pulls the gripper onto the fixture, the error of a step is forgotten at the
        next latch. If it does not, the true base is where the gripper arrived: its error moves
        the next step, whose error adds to it, and so on (random walk: at least like sqrt(N))."""
        sigma = 1e-4

        # fixtures around the module: 45 degrees further at every step, alternately at s = -2 and s = 2
        fixtures = []
        for k in range(n_steps + 2):
            if k % 2 == 0:
                s = -2.0
            else:
                s = 2.0
            fixtures.append((s, 90.0 - 45.0 * k))
        s0, phi0 = fixtures[0]
        s1, phi1 = fixtures[1]
        start = f"{s0},{phi0} {s1},{phi1}"    # the walker holds the first two fixtures
        targets = []
        for s, phi in fixtures[2:]:
            targets.append(self.station.fixture(s, phi))

        latch_errors = {}    # [mm] error of the gripper at each latch (one row per run)
        base_errors = {}     # [mm] distance of the true base from its fixture
        for aligns in (True, False):
            latch = np.zeros((seeds, n_steps))
            base_err = np.zeros((seeds, n_steps))
            for seed in range(seeds):
                config = WalkConfig(sensor_noise_std=sigma, latch_aligns=aligns)
                w = self.walker(config=config, seed=seed, start=start)
                for k in range(n_steps):
                    w.step_to(targets[k])
                    latch[seed, k] = w.log.latch_pos_mm[-1]
                    base_err[seed, k] = 1000 * np.linalg.norm(w.base.t - targets[k].t)
            latch_errors[aligns] = latch
            base_errors[aligns] = base_err

        n = np.arange(1, n_steps + 1)
        names = {True: "latch aligns the gripper", False: "latch does not align"}
        self.say(f"\n== 5. Encoder noise {sigma} rad, {n_steps} steps around the module (two turns), {seeds} runs each")
        self.say(f"{'':26s}{'latch error, steps 1-4':>24}{'steps 13-16':>14}{'true base off the fixture':>28}")
        for aligns in (True, False):
            latch = latch_errors[aligns]
            base_err = base_errors[aligns]
            self.say(f"{names[aligns]:26s}{latch[:, :4].mean():>22.2f}mm{latch[:, -4:].mean():>12.2f}mm"
                     f"{base_err[:, -1].mean():>26.2f}mm")
        # straight line in log-log: error = c * N^exponent
        fit = np.polyfit(np.log(n), np.log(latch_errors[False].mean(axis=0)), 1)
        exponent = fit[0]
        self.say(f"latch that does not align: the error grows like N^{exponent:.2f}")

        fig, ax = plt.subplots(figsize=(8, 4))
        colors = {True: BLUE, False: ORANGE}
        for aligns in (True, False):
            latch = latch_errors[aligns]
            for row in latch:
                ax.semilogy(n, row, color=colors[aligns], lw=0.8, alpha=0.4)
            ax.semilogy(n, latch.mean(axis=0), "o-", color=colors[aligns], lw=2, ms=5, label=names[aligns])
        ax.semilogy(n, np.exp(fit[1]) * n ** exponent, color=MUTED, lw=1, ls="--", label=f"fit ∝ N^{exponent:.2f}")
        ax.set_xlabel("step N")
        ax.set_ylabel("error of the gripper at the latch [mm]")
        ax.set_title(f"Encoder noise σ = {sigma:g} rad over two turns around the module (thin = single runs)")
        ax.legend()
        self.save(fig, "5_drift.png")

    # ------------------------------------------------------------------ 6. reach map
    def reach(self):
        """From a base, which fixtures can the free gripper hold? On a long module (no ends), a
        grid of fixtures every 0.5 m and 15 degrees. Holding a fixture straight, the yaw joints are
        0.8 m above both fixtures, so along the same line the reach is at most 2 c + 2 L = 9.6 m."""
        cfg = WalkConfig()
        long_module = Station(length=26.0)
        w = Walker(self.arm, long_module, config=cfg)
        w.base = long_module.fixture(0.0, 90.0)
        w.base_est = w.base
        q_ref = np.array([0, 0, 0.8, -1.6, 0.8, 0, 0.0])
        ds = np.arange(-10.0, 10.01, 0.5)
        phis = np.arange(-180.0, 180.0, 15.0)
        kind = np.full((len(phis), len(ds)), OUT_OF_REACH, dtype=int)
        cond = np.full(kind.shape, np.nan)    # cond(J) of the best posture clear of the module
        for i in range(len(phis)):
            for j in range(len(ds)):
                phi = phis[i]
                s = ds[j]
                angle_from_base = abs(((phi - 90 + 180) % 360) - 180)
                if abs(s) < 1.0 and angle_from_base < 30:
                    continue    # the base gripper stands there
                candidates = w.postures(long_module.fixture(s, phi) * self.arm.FLIP, q_ref)
                if len(candidates) == 0:
                    continue    # out of reach
                clear_conds = []
                for q in candidates:
                    if w.clearance(q, w.base) >= cfg.min_clearance:
                        clear_conds.append(w.cond(q))
                if len(clear_conds) == 0:
                    kind[i, j] = THROUGH_MODULE
                    continue
                cond[i, j] = min(clear_conds)
                if cond[i, j] <= cfg.max_cond:
                    kind[i, j] = GOOD
                else:
                    kind[i, j] = SINGULAR

        row = np.flatnonzero(phis == 90.0)[0]    # the line of fixtures of the base
        good = ds[kind[row] == GOOD]
        self.say("\n== 6. Reach from a base at phi = 90 deg (long module, grid 0.5 m x 15 deg)")
        n_good = int((kind == GOOD).sum())
        n_singular = int((kind == SINGULAR).sum())
        n_through = int((kind == THROUGH_MODULE).sum())
        n_out = int((kind == OUT_OF_REACH).sum())
        self.say(f"fixtures: {n_good} good, {n_singular} only near a singularity (cond > 50), "
                 f"{n_through} only with the arm through the module, {n_out} out of reach")
        self.say(f"along phi = 90: good from |ds| = {np.abs(good).min():.1f} to {np.abs(good).max():.1f} m "
                 f"(predicted limit 2c + 2L = {2 * self.arm.WRIST_C + 2 * self.arm.LIMB:.1f} m)")
        same_s = kind[:, np.abs(ds) <= 0.01].ravel()
        good_angles = []
        for i in range(len(phis)):
            if same_s[i] == GOOD:
                good_angles.append(str(int(phis[i])))
        self.say("same s, other angles: " + ", ".join(good_angles) + " deg are good")

        fig, ax = plt.subplots(figsize=(10, 4.6))
        extent = (ds[0] - 0.25, ds[-1] + 0.25, phis[0] - 7.5, phis[-1] + 7.5)
        # flat colors for the bad fixtures, then cond(J) of the good ones on top
        flat = {OUT_OF_REACH: "#f1f2f4", THROUGH_MODULE: "#f6c3ae", SINGULAR: "#9aa3ad"}
        rgb = np.zeros(kind.shape + (3,))
        for k, hex_color in flat.items():
            rgb[kind == k] = matplotlib.colors.to_rgb(hex_color)
        ax.imshow(rgb, origin="lower", extent=extent, aspect="auto", interpolation="nearest")
        good_cond = np.where(kind == GOOD, cond, np.nan)
        im = ax.imshow(good_cond, origin="lower", extent=extent, aspect="auto", interpolation="nearest",
                       cmap="Blues", vmin=0, vmax=cfg.max_cond)
        ax.plot(0, 90, marker="s", color=INK, ms=8)
        ax.text(0.4, 98, "base", fontsize=8, color=INK)
        ax.axvline(-9.6, color=INK, lw=1, ls=":")
        ax.axvline(9.6, color=INK, lw=1, ls=":")
        ax.set_xlabel("distance along the module from the base, Δs [m]")
        ax.set_ylabel("angle around the module, φ [deg]")
        ax.set_yticks(np.arange(-180, 181, 45))
        ax.set_title("Fixtures that the free gripper can hold from one base (dotted: 2c + 2L = 9.6 m)")
        ax.grid(False)
        fig.colorbar(im, ax=ax, label="cond(J), best clear posture", fraction=0.04, pad=0.02)
        legend = [Patch(color=flat[OUT_OF_REACH], label="out of reach"),
                  Patch(color=flat[THROUGH_MODULE], label="only through the module"),
                  Patch(color=flat[SINGULAR], label="only with cond(J) > 50")]
        ax.legend(handles=legend, loc="upper center", bbox_to_anchor=(0.5, -0.16), ncols=3, fontsize=8)
        self.save(fig, "6_reach.png")

    # ------------------------------------------------------------------ 7. transfer
    def transfer(self):
        """Default walk with the transfer in joint space (planned) or along a straight line (Cartesian)."""
        logs = {
            "joint space": self.default_walk(),
            "Cartesian line": self.default_walk(config=WalkConfig(transfer="cartesian")),
        }
        limit = ControllerParams().q_dot_limit
        self.say("\n== 7. Transfer between fixtures, default walk (5 steps)")
        self.say(f"{'':16s}{'time':>8}{'min clearance':>15}{'max cond(J)':>13}{'max |qd|/limit':>16}"
                 f"{'gripper path':>14}{'joint motion':>14}{'max latch err':>15}")
        for name, log in logs.items():
            in_transfer = log.array("phase") == 1
            step = log.array("step")
            x = log.array("x")
            q = log.array("q")
            clearance = log.array("clearance")
            # length of the gripper path and total joint motion, adding up the transfers of all the steps
            path = 0.0
            joint_motion = 0.0
            clearance_per_step = []
            for k in range(len(log.kinds)):
                this_transfer = in_transfer & (step == k)
                path += np.linalg.norm(np.diff(x[this_transfer], axis=0), axis=1).sum()
                joint_motion += np.abs(np.diff(q[this_transfer], axis=0)).sum()
                clearance_per_step.append(clearance[this_transfer].min())
            time_min = in_transfer.sum() * 0.1 / 60
            qd = np.abs(log.array("q_dot_demand")[in_transfer]).max(axis=1) / limit
            self.say(f"{name:16s}{time_min:>6.1f}min{clearance[in_transfer].min():>13.2f} m"
                     f"{log.array('cond')[in_transfer].max():>13.0f}{qd.max():>16.1f}{path:>12.1f} m"
                     f"{joint_motion:>10.1f} rad{max(log.latch_pos_mm):>12.2f} mm")
            self.say(f"{'':16s}min clearance per step: " + format_row(clearance_per_step, "5.2f", " ") + " m")

        fig, axes = plt.subplots(2, 1, figsize=(11, 5.5), sharex=False)
        colors = {"joint space": BLUE, "Cartesian line": ORANGE}
        for name, log in logs.items():
            t = log.array("t") / 60
            axes[0].plot(t, log.array("clearance"), color=colors[name], lw=1.5, label=name)
            axes[1].semilogy(t, log.array("cond"), color=colors[name], lw=1.5, label=name)
        axes[0].axhline(WalkConfig().min_clearance, color=RED, lw=1, ls="--")
        axes[0].axhline(0.0, color=INK, lw=0.8)
        axes[0].set_ylabel("clearance [m]")
        axes[0].set_title("Distance between the arm body and the module (below 0 = through the module)")
        axes[0].legend(loc="lower right")
        axes[1].set_ylabel("cond(J)")
        axes[1].set_xlabel("time [min]")
        axes[1].set_title("Condition number of the Jacobian")
        self.save(fig, "7_transfer.png")
        plotter = WalkPlotter(logs["Cartesian line"], self.arm, self.station)
        plotter.scene_figure(self.out / "7_transfer_cartesian_scene.png")
        plt.close("all")

    # ------------------------------------------------------------------ all
    def run(self, names):
        """Run the experiments in `names` (all of them if it is empty) and write summary.txt."""
        if len(names) == 0:
            names = self.ORDER
        for name in names:
            experiment = getattr(self, name)
            experiment()
        (self.out / "summary.txt").write_text("\n".join(self.lines) + "\n")
        print(f"\nfigures and summary.txt saved in {self.out}/")


if __name__ == "__main__":
    names = sys.argv[1:]
    for name in names:
        if name not in ExperimentSuite.ORDER:
            raise SystemExit(f"unknown experiment {name!r}; choose from {ExperimentSuite.ORDER}")
    ExperimentSuite().run(names)
