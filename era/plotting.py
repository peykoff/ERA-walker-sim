"""Figures of a walk: the 3D scene and the time plots."""

from __future__ import annotations

from typing import Optional

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.colors import LinearSegmentedColormap

from .arm import EraArm
from .payload import Payload
from .station import Station
from .walker import PHASES, WalkLog

BLUE, ORANGE, AQUA, RED = "#2a78d6", "#eb6834", "#1fa3a3", "#d03b3b"
INK, MUTED, GRID, SURFACE = "#1f2328", "#6b7280", "#e5e7eb", "#fcfcfb"
STEP_CMAP = LinearSegmentedColormap.from_list("steps", ["#a9cdf5", "#2a78d6", "#0f3d7a"])

plt.rcParams.update({
    "figure.facecolor": SURFACE, "axes.facecolor": SURFACE, "savefig.facecolor": SURFACE,
    "axes.edgecolor": GRID, "axes.labelcolor": MUTED, "xtick.color": MUTED, "ytick.color": MUTED,
    "text.color": INK, "axes.titlecolor": INK, "axes.grid": True, "grid.color": GRID,
    "axes.spines.top": False, "axes.spines.right": False, "font.size": 10, "axes.titlesize": 11,
    "legend.frameon": False,
})


class WalkPlotter:
    def __init__(self, log: WalkLog, arm: EraArm, station: Station, payload: Optional[Payload] = None) -> None:
        self.log, self.arm, self.station, self.payload = log, arm, station, payload
        self.step = log.array("step")
        self.n_steps = len(log.bases)

    # ------------------------------------------------------------------ helpers
    def _snapshots(self):
        """Skeleton of the arm at the start of the walk and at every latch, with its color."""
        log = self.log
        out = [(self.arm.skeleton(log.q[0], log.bases[0]), STEP_CMAP(0.0), "start")]
        for k in range(self.n_steps):
            i = int(np.flatnonzero(self.step == k)[-1])
            color = STEP_CMAP((k + 1) / self.n_steps)
            out.append((self.arm.skeleton(log.q[i], log.bases[k]), color, f"after action {k + 1}"))
        return out

    def _payload_boxes(self):
        """Edges of the payload box where it stood: (12 edges, is_final) for the start and every place."""
        import spatialmath as sm
        log, out = self.log, []
        if self.payload is None:
            return out
        poses = [self.payload.start] + [sm.SE3(log.payload[int(np.flatnonzero(self.step == k)[-1])], check=False)
                                        for k, kind in enumerate(log.kinds) if kind == "place"]
        for n, pose in enumerate(poses):
            c = self.payload.corners(pose)
            edges = [(c[i], c[(i + 1) % 4]) for i in range(4)] + [(c[4 + i], c[4 + (i + 1) % 4]) for i in range(4)]
            edges += [(c[i], c[i + 4]) for i in range(4)]
            out.append((np.array(edges), n == len(poses) - 1))
        return out

    def _payload_path(self) -> Optional[np.ndarray]:
        """Position of the payload over time, nan while it stands on the station."""
        if self.payload is None:
            return None
        p = np.array(self.log.payload)[:, :3, 3].copy()
        p[np.isnan(self.log.array("payload_clearance"))] = np.nan
        return p

    def _fixtures(self) -> np.ndarray:
        log = self.log
        first_tip = self.arm.fkine(log.q[0], log.bases[0]).t
        return np.array([log.bases[0].t, first_tip] + [T.t for T in log.targets])

    # ------------------------------------------------------------------ scene
    def scene_3d(self, ax) -> None:
        st = self.station
        u = np.linspace(0, 2 * np.pi, 40)
        xs = np.array([-st.length / 2, st.length / 2])
        U, X = np.meshgrid(u, xs)
        ax.plot_surface(X, st.radius * np.cos(U), st.radius * np.sin(U), color="#c9ced6", alpha=0.35,
                        linewidth=0, shade=True)
        x = self.log.array("x")
        ax.plot(*x.T, color=MUTED, lw=0.8, label="path of the free gripper")
        for sk, color, _ in self._snapshots():
            ax.plot(*sk.T, color=color, lw=2.5, marker="o", ms=3)
        if self.payload is not None:
            ax.plot(*self._payload_path().T, color=ORANGE, lw=1.5, label="path of the payload")
            for edges, final in self._payload_boxes():
                for e in edges:
                    ax.plot(*e.T, color=ORANGE, lw=1.6 if final else 0.8, alpha=1.0 if final else 0.6)
        f = self._fixtures()
        ax.scatter(*f.T, color=INK, s=22, depthshade=False, label="fixtures")
        lim = st.length / 2 + 1
        ax.set_xlim(-lim, lim); ax.set_ylim(-lim, lim); ax.set_zlim(-lim, lim)
        ax.set_box_aspect((1, 1, 1))
        ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]"); ax.set_zlabel("z [m]")
        ax.view_init(elev=22, azim=-58)
        ax.set_title("Walk on the module (darker = later)")
        ax.legend(loc="upper left", fontsize=8)

    def scene_end(self, ax) -> None:
        """View along the axis of the module: shows how the arm goes around it."""
        st = self.station
        u = np.linspace(0, 2 * np.pi, 100)
        ax.fill(st.radius * np.cos(u), st.radius * np.sin(u), color="#c9ced6", alpha=0.5, lw=0)
        x = self.log.array("x")
        ax.plot(x[:, 1], x[:, 2], color=MUTED, lw=0.8)
        for sk, color, _ in self._snapshots():
            ax.plot(sk[:, 1], sk[:, 2], color=color, lw=2.5, marker="o", ms=3)
        if self.payload is not None:
            p = self._payload_path()
            ax.plot(p[:, 1], p[:, 2], color=ORANGE, lw=1.5)
            for edges, final in self._payload_boxes():
                for e in edges:
                    ax.plot(e[:, 1], e[:, 2], color=ORANGE, lw=1.6 if final else 0.8, alpha=1.0 if final else 0.6)
        f = self._fixtures()
        ax.scatter(f[:, 1], f[:, 2], color=INK, s=22, zorder=5)
        ax.set_aspect("equal")
        ax.set_xlabel("y [m]"); ax.set_ylabel("z [m]")
        ax.set_title("Seen along the module axis")

    def scene_figure(self, path: Optional[str] = None):
        fig = plt.figure(figsize=(13, 6.2))
        self.scene_3d(fig.add_subplot(1, 2, 1, projection="3d"))
        self.scene_end(fig.add_subplot(1, 2, 2))
        fig.tight_layout()
        if path:
            fig.savefig(path, dpi=150)
        return fig

    # ------------------------------------------------------------------ time plots
    def _decorate(self, ax) -> None:
        """Shade the joint-space transfers and mark the latches."""
        t, phase = self.log.array("t"), self.log.array("phase")
        for k in range(self.n_steps):
            m = (self.step == k) & (phase == 1)
            if m.any():
                ax.axvspan(t[m][0], t[m][-1], color="#eef0f3", lw=0, zorder=0)
            ax.axvline(t[self.step == k][-1], color=MUTED, lw=0.8, ls=":")

    def timeline_figure(self, q_dot_limit: Optional[float], min_clearance: float, path: Optional[str] = None):
        log = self.log
        t = log.array("t")
        fig, axes = plt.subplots(4, 1, figsize=(11, 9), sharex=True)

        ax = axes[0]
        ax.plot(t, 1000 * log.array("err_pos"), color=BLUE, lw=1.5)
        ax.set_ylabel("position error [mm]")
        ax.set_title("Tracking error of the free gripper  (grey band = joint-space transfer, dotted line = end of the action)")
        top = ax.get_ylim()[1]
        for k, kind in enumerate(log.kinds):
            ax.text(t[self.step == k].mean(), top, kind, ha="center", va="top", fontsize=8, color=MUTED)

        ax = axes[1]
        ax.plot(t, log.array("clearance"), color=BLUE, lw=1.5, label="arm body")
        ax.axhline(min_clearance, color=RED, lw=1, ls="--")
        ax.text(t[-1], min_clearance, " wanted minimum", color=RED, va="bottom", ha="right", fontsize=8)
        ax.set_ylabel("clearance [m]")
        if self.payload is not None:
            ax.plot(t, log.array("payload_clearance"), color=ORANGE, lw=1.5, label="payload (while carried)")
            ax.legend(loc="lower left", ncols=2, fontsize=8)
            ax.set_title("Distance from the module")
        else:
            ax.set_title("Distance between the arm body and the module")
        ax.set_ylim(bottom=0)

        ax = axes[2]
        ax.semilogy(t, log.array("cond"), color=BLUE, lw=1.5)
        ax.set_ylabel("cond(J)")
        ax.set_title("Condition number of the Jacobian (high = close to a singularity)")

        ax = axes[3]
        qd = np.abs(log.array("q_dot_demand")).max(axis=1)
        if q_dot_limit:
            ax.plot(t, qd / q_dot_limit, color=BLUE, lw=1.5)
            ax.axhline(1.0, color=RED, lw=1, ls="--")
            ax.set_ylabel("max |q̇| / limit")
        else:
            ax.plot(t, qd, color=BLUE, lw=1.5)
            ax.set_ylabel("max |q̇| [rad/s]")
        ax.set_title("Fastest joint, as demanded by the control law")
        ax.set_xlabel("time [s]")

        for ax in axes:
            self._decorate(ax)
        fig.tight_layout()
        if path:
            fig.savefig(path, dpi=150)
        return fig
