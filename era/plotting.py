"""Figures of a walk: the 3D scene and the time plots."""

import matplotlib.pyplot as plt
import numpy as np
import spatialmath as sm
from matplotlib.colors import LinearSegmentedColormap

BLUE = "#2a78d6"
ORANGE = "#eb6834"
AQUA = "#1fa3a3"
RED = "#d03b3b"
INK = "#1f2328"
MUTED = "#6b7280"
GRID = "#e5e7eb"
SURFACE = "#fcfcfb"
STATION_GREY = "#c9ced6"
TRANSFER_GREY = "#eef0f3"
STEP_CMAP = LinearSegmentedColormap.from_list("steps", ["#a9cdf5", "#2a78d6", "#0f3d7a"])   # light = early, dark = late

plt.rcParams.update({
    "figure.facecolor": SURFACE,
    "axes.facecolor": SURFACE,
    "savefig.facecolor": SURFACE,
    "axes.edgecolor": GRID,
    "axes.labelcolor": MUTED,
    "xtick.color": MUTED,
    "ytick.color": MUTED,
    "text.color": INK,
    "axes.titlecolor": INK,
    "axes.grid": True,
    "grid.color": GRID,
    "axes.spines.top": False,
    "axes.spines.right": False,
    "font.size": 10,
    "axes.titlesize": 11,
    "legend.frameon": False,
})


class WalkPlotter:
    def __init__(self, log, arm, station, payload=None):
        self.log = log
        self.arm = arm
        self.station = station
        self.payload = payload
        self.step = log.array("step")
        self.n_steps = len(log.bases)

    # ------------------------------------------------------------------ helpers
    def last_sample(self, k):
        """Index of the last sample of action k."""
        return int(np.flatnonzero(self.step == k)[-1])

    def _snapshots(self):
        """Skeleton of the arm at the start of the walk and after every action, with its color."""
        log = self.log
        snapshots = [(self.arm.skeleton(log.q[0], log.bases[0]), STEP_CMAP(0.0))]
        for k in range(self.n_steps):
            i = self.last_sample(k)
            color = STEP_CMAP((k + 1) / self.n_steps)
            snapshots.append((self.arm.skeleton(log.q[i], log.bases[k]), color))
        return snapshots

    def _payload_boxes(self):
        """The payload box where it stood (at the start and after every place).

        One entry per box: (12 edges as pairs of points, True for the last box)."""
        if self.payload is None:
            return []
        poses = [self.payload.start]
        for k in range(len(self.log.kinds)):
            if self.log.kinds[k] == "place":
                i = self.last_sample(k)
                poses.append(sm.SE3(self.log.payload[i], check=False))

        boxes = []
        for n in range(len(poses)):
            c = self.payload.corners(poses[n])    # 0-3 bottom face, 4-7 top face
            edges = []
            for i in range(4):
                edges.append((c[i], c[(i + 1) % 4]))            # bottom face
            for i in range(4):
                edges.append((c[4 + i], c[4 + (i + 1) % 4]))    # top face
            for i in range(4):
                edges.append((c[i], c[i + 4]))                  # vertical edges
            is_last = n == len(poses) - 1
            boxes.append((np.array(edges), is_last))
        return boxes

    def _payload_path(self):
        """Position of the payload over time, nan while it stands on the station."""
        if self.payload is None:
            return None
        path = np.array(self.log.payload)[:, :3, 3].copy()
        standing = np.isnan(self.log.array("payload_clearance"))
        path[standing] = np.nan
        return path

    def _fixtures(self):
        """Positions of the fixtures used by the walk: the two at the start, then every target."""
        log = self.log
        first_tip = self.arm.fkine(log.q[0], log.bases[0]).t
        points = [log.bases[0].t, first_tip]
        for T in log.targets:
            points.append(T.t)
        return np.array(points)

    # ------------------------------------------------------------------ scene
    def scene_3d(self, ax):
        st = self.station
        # the module
        u = np.linspace(0, 2 * np.pi, 40)
        xs = np.array([-st.length / 2, st.length / 2])
        U, X = np.meshgrid(u, xs)
        ax.plot_surface(X, st.radius * np.cos(U), st.radius * np.sin(U), color=STATION_GREY, alpha=0.35,
                        linewidth=0, shade=True)
        # the free gripper and the arm
        x = self.log.array("x")
        ax.plot(x[:, 0], x[:, 1], x[:, 2], color=MUTED, lw=0.8, label="path of the free gripper")
        for skeleton, color in self._snapshots():
            ax.plot(skeleton[:, 0], skeleton[:, 1], skeleton[:, 2], color=color, lw=2.5, marker="o", ms=3)
        # the payload
        if self.payload is not None:
            p = self._payload_path()
            ax.plot(p[:, 0], p[:, 1], p[:, 2], color=ORANGE, lw=1.5, label="path of the payload")
            for edges, is_last in self._payload_boxes():
                if is_last:
                    width, alpha = 1.6, 1.0
                else:
                    width, alpha = 0.8, 0.6
                for e in edges:
                    ax.plot(e[:, 0], e[:, 1], e[:, 2], color=ORANGE, lw=width, alpha=alpha)
        # the fixtures
        f = self._fixtures()
        ax.scatter(f[:, 0], f[:, 1], f[:, 2], color=INK, s=22, depthshade=False, label="fixtures")

        lim = st.length / 2 + 1
        ax.set_xlim(-lim, lim)
        ax.set_ylim(-lim, lim)
        ax.set_zlim(-lim, lim)
        ax.set_box_aspect((1, 1, 1))
        ax.set_xlabel("x [m]")
        ax.set_ylabel("y [m]")
        ax.set_zlabel("z [m]")
        ax.view_init(elev=22, azim=-58)
        ax.set_title("Walk on the module (darker = later)")
        ax.legend(loc="upper left", fontsize=8)

    def scene_end(self, ax):
        """View along the axis of the module: shows how the arm goes around it."""
        st = self.station
        u = np.linspace(0, 2 * np.pi, 100)
        ax.fill(st.radius * np.cos(u), st.radius * np.sin(u), color=STATION_GREY, alpha=0.5, lw=0)
        x = self.log.array("x")
        ax.plot(x[:, 1], x[:, 2], color=MUTED, lw=0.8)
        for skeleton, color in self._snapshots():
            ax.plot(skeleton[:, 1], skeleton[:, 2], color=color, lw=2.5, marker="o", ms=3)
        if self.payload is not None:
            p = self._payload_path()
            ax.plot(p[:, 1], p[:, 2], color=ORANGE, lw=1.5)
            for edges, is_last in self._payload_boxes():
                if is_last:
                    width, alpha = 1.6, 1.0
                else:
                    width, alpha = 0.8, 0.6
                for e in edges:
                    ax.plot(e[:, 1], e[:, 2], color=ORANGE, lw=width, alpha=alpha)
        f = self._fixtures()
        ax.scatter(f[:, 1], f[:, 2], color=INK, s=22, zorder=5)
        ax.set_aspect("equal")
        ax.set_xlabel("y [m]")
        ax.set_ylabel("z [m]")
        ax.set_title("Seen along the module axis")

    def scene_figure(self, path=None):
        fig = plt.figure(figsize=(13, 6.2))
        self.scene_3d(fig.add_subplot(1, 2, 1, projection="3d"))
        self.scene_end(fig.add_subplot(1, 2, 2))
        fig.tight_layout()
        if path is not None:
            fig.savefig(path, dpi=150)
        return fig

    # ------------------------------------------------------------------ time plots
    def _decorate(self, ax):
        """Shade the joint-space transfers and mark the end of every action."""
        t = self.log.array("t")
        phase = self.log.array("phase")
        for k in range(self.n_steps):
            in_transfer = (self.step == k) & (phase == 1)
            if in_transfer.any():
                ax.axvspan(t[in_transfer][0], t[in_transfer][-1], color=TRANSFER_GREY, lw=0, zorder=0)
            ax.axvline(t[self.step == k][-1], color=MUTED, lw=0.8, ls=":")

    def timeline_figure(self, q_dot_limit, min_clearance, path=None):
        log = self.log
        t = log.array("t")
        fig, axes = plt.subplots(4, 1, figsize=(11, 9), sharex=True)

        # tracking error, with the kind of every action written on top
        ax = axes[0]
        ax.plot(t, 1000 * log.array("err_pos"), color=BLUE, lw=1.5)
        ax.set_ylabel("position error [mm]")
        ax.set_title("Tracking error of the free gripper  (grey band = joint-space transfer, dotted line = end of the action)")
        top = ax.get_ylim()[1]
        for k in range(len(log.kinds)):
            ax.text(t[self.step == k].mean(), top, log.kinds[k], ha="center", va="top", fontsize=8, color=MUTED)

        # clearance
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

        # conditioning
        ax = axes[2]
        ax.semilogy(t, log.array("cond"), color=BLUE, lw=1.5)
        ax.set_ylabel("cond(J)")
        ax.set_title("Condition number of the Jacobian (high = close to a singularity)")

        # fastest joint
        ax = axes[3]
        qd = np.abs(log.array("q_dot_demand")).max(axis=1)
        if q_dot_limit is None:
            ax.plot(t, qd, color=BLUE, lw=1.5)
            ax.set_ylabel("max |q̇| [rad/s]")
        else:
            ax.plot(t, qd / q_dot_limit, color=BLUE, lw=1.5)
            ax.axhline(1.0, color=RED, lw=1, ls="--")
            ax.set_ylabel("max |q̇| / limit")
        ax.set_title("Fastest joint, as demanded by the control law")
        ax.set_xlabel("time [s]")

        for ax in axes:
            self._decorate(ax)
        fig.tight_layout()
        if path is not None:
            fig.savefig(path, dpi=150)
        return fig
