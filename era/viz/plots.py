# region AI-generated, outside the course: maps of the missions (matplotlib)

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

from era.model.arm import SCALE
from era.model.payload import COLORS


def link(ax, a, b, arrow=False, **style):
    """Line from a to b, both (s, angle), on the unrolled module: the shorter way around, and
    a little bowed when the two points are on the same line along the module."""
    u = np.linspace(0, 1, 21)
    x = a[0] + u * (b[0] - a[0])
    turn = (b[1] - a[1] + 180) % 360 - 180
    bow = 0
    if abs(turn) < 1e-9:
        bow = min(4 * abs(b[0] - a[0]), 36)
    for shift in (-360, 0, 360):
        y = a[1] + shift + u * turn + 4 * bow * u * (1 - u)
        if y.max() >= -180 and y.min() <= 180:
            ax.plot(x, y, **style)
            if arrow and -180 <= y[10] < 180 and a != b:
                ax.annotate('', (x[10], y[10]), (x[8], y[8]),
                            arrowprops=dict(arrowstyle='-|>', color=style['color'], shrinkA=0, shrinkB=0))


def scatter(ax, points, **style):
    """Points (s, angle) as dots."""
    xs = []
    ys = []
    for s, angle in points:
        xs.append(s)
        ys.append(angle)
    ax.scatter(xs, ys, **style)


def walker_map(ax, graph, route, at, sockets, pads):
    ax.set_title('Walker', loc='left')
    scatter(ax, sockets, s=28, color='0.4', label='Socket', zorder=5)
    for base, targets in graph.steps.items():
        for target in targets:
            if base < target or base not in graph.steps[target]:
                link(ax, sockets[base], sockets[target], color='0.65', alpha=0.18, lw=0.75)
    ax.plot([], [], color='0.65', label='Walking edges')
    drawn = set()
    for k in range(len(route.states) - 1):
        a = route.states[k].base
        b = route.states[k + 1].base
        edge = frozenset((a, b))
        if a != b and edge not in drawn:
            drawn.add(edge)
            link(ax, sockets[a], sockets[b], color='tab:blue', ls='--', lw=2, zorder=4)
    if drawn:
        ax.plot([], [], color='tab:blue', ls='--', label='Planned steps')
    state = route.states[at]
    kind, i = state.tip
    scatter(ax, [sockets[state.base]], marker='s', s=105, color='tab:blue', label='Fixed end', zorder=6)
    if kind == 'socket':
        scatter(ax, [sockets[i]], s=90, facecolor='teal', edgecolor='teal', lw=2, label='End at socket', zorder=7)
    else:
        scatter(ax, [pads[i]], s=90, facecolor='none', edgecolor='teal', lw=2, label='Free end', zorder=7)


def cargo_map(ax, route, goals, at, pads):
    state = route.states[at]
    delivered = 0
    for i in range(len(goals)):
        if state.cargo[i] == goals[i]:
            delivered = delivered + 1
    ax.set_title(f'Cargo · {delivered}/{len(goals)} at goal', loc='left')
    scatter(ax, pads, marker='D', s=30, facecolor='none', edgecolor='0.5', label='Cargo pad', zorder=5)
    moved = False
    for i in range(len(goals)):
        color = COLORS[i]
        # pads where box i stands during the route: at the start and after every place
        positions = []
        for s in route.states:
            positions.append(s.cargo[i])
        stops = [positions[0]]
        for k in range(1, len(positions)):
            if positions[k - 1] is None and positions[k] is not None:
                stops.append(positions[k])
        for k in range(len(stops) - 1):
            link(ax, pads[stops[k]], pads[stops[k + 1]], arrow=True, color=color, lw=2, zorder=4)
            moved = True
        scatter(ax, [pads[goals[i]]], marker='*', s=170, facecolor='none', edgecolor=color,
                lw=1.5, label=f'Goal {i + 1}', zorder=6)
        pad = positions[at]
        if pad is None:    # held: where the free gripper is
            pad = state.tip[1]
        scatter(ax, [pads[pad]], marker='P', s=73, color=color, edgecolor='white', label=f'Cargo {i + 1}', zorder=7)
    if moved:
        ax.plot([], [], color='0.4', label='Planned cargo transfers')


def save_map(graph, route, goals, at, path):
    """Maps of the walker and of the cargo on the unrolled module, after `at` actions."""
    sockets = []
    for f in graph.fixtures:
        sockets.append(graph.module.place(f))
    pads = []
    for p in graph.pads:
        pads.append(graph.module.place(p))
    fig, axes = plt.subplots(1, 2, figsize=(12, 5.3), sharex=True, sharey=True, layout='constrained')
    walker_map(axes[0], graph, route, at, sockets, pads)
    cargo_map(axes[1], route, goals, at, pads)
    fig.suptitle(f'Module map · after {at} of {len(route.actions)} actions', x=0.06, ha='left')
    axes[0].set_ylabel('Around the module [deg]')
    limit = graph.module.half_length / SCALE + 0.3
    for ax in axes:
        ax.set_xlabel('Along the module [m]')
        ax.set_xlim(-limit, limit)
        ax.set_ylim(-180, 180)
        ax.set_yticks(np.arange(-180, 181, 45))
        ax.grid(alpha=0.25)
        ax.legend(loc='upper center', bbox_to_anchor=(0.5, -0.18), ncol=3, frameon=False)
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=150)
    plt.close(fig)

# endregion
