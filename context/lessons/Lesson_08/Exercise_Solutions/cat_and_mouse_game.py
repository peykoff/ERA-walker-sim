"""
Swift simulation of a cat and mouse game between unicycle robots.

- Mouse (red): wanders through random goals inside a square arena.
- Naive cat (orange): drives toward the position of the mouse, as measured now.
- Smart cat (blue): estimates the velocity of the mouse, and drives toward the
  point where the mouse is going.

The script is the referee: a race ends as soon as a cat gets closer than
catch_distance to the mouse. Then the next race starts: the mouse jumps to a
new random pose, and the cats go back to their starting pose, the same for
both of them, so that all the races are fair. At the end, the script plots
the number of races won by each cat, and the duration of each race.

Scenarios of the game (parameter `scenario` at the top of main()):
1. only the naive cat;
2. the naive cat and the smart cat;
3. as 2, with some noise on the measured position of the mouse.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Sequence, Tuple
import time

import numpy as np
import roboticstoolbox as rtb
import spatialgeometry as sg
import spatialmath as sm
import swift
import matplotlib as mtb
import matplotlib.pyplot as plt

mtb.rcParams.update(mtb.rcParamsDefault)

# Import the controllers
from unicycle_controllers import Mouse, NaiveCat, SmartCat

SWIFT_BROWSER = "browser"

# Visual parameters
FLOOR_HEIGHT = 0.02
COLOR_RED = (0.8, 0.2, 0.3, 1.0)  # mouse
COLOR_ORANGE = (1.0, 0.5, 0.0, 1.0)  # naive cat
COLOR_BLUE = (0.2, 0.5, 0.8, 1.0)  # smart cat
COLOR_HEAD = (0.8, 0.8, 0.8, 1.0)  # head of the robots, showing the heading
COLOR_WHITE = (1.0, 1.0, 1.0, 0.6)  # floor
COLOR_AIM = (0.2, 0.5, 0.8, 0.4)  # where the smart cat aims
COLOR_MEASURED = (0.8, 0.2, 0.3, 0.4)  # where the cats see the mouse
AIM_RADIUS = 0.06
MEASURED_RADIUS = 0.04
HIDDEN = sm.SE3(0.0, 0.0, -1.0)  # below the floor


@dataclass
class AgentVisual:
    """Swift geometry representing a single unicycle: a body, and a head showing the heading."""

    body: sg.Cuboid
    head: sg.Cuboid

    def update(self, base_pose: sm.SE3) -> None:
        pose = base_pose * sm.SE3(0.0, 0.0, 0.05 + FLOOR_HEIGHT)
        self.body.T = pose
        self.head.T = pose * sm.SE3(0.1, 0.0, 0.05)


def make_agent(color: Tuple[float, float, float, float]) -> AgentVisual:
    """Create the visual body for an agent."""
    body = sg.Cuboid(scale=[0.4, 0.2, 0.1], color=color)
    head = sg.Cuboid(scale=[0.05, 0.05, 0.01], color=COLOR_HEAD)
    return AgentVisual(body, head)


def state_to_pose(state: np.ndarray) -> sm.SE3:
    """Convert unicycle state (x, y, theta) to an SE(3) pose."""
    x, y, theta = state
    return sm.SE3(x, y, 0.0) * sm.SE3.Rz(theta)


def add_world_bounds(env: swift.Swift, bounds: Tuple[float, float, float, float]) -> sg.Cuboid:
    """Draw a translucent floor tile highlighting the workspace."""
    min_x, max_x, min_y, max_y = bounds
    width, depth = max_x - min_x, max_y - min_y
    floor = sg.Cuboid(scale=[width, depth, FLOOR_HEIGHT], color=COLOR_WHITE)
    floor.T = sm.SE3((min_x + max_x) / 2.0, (min_y + max_y) / 2.0, 0.01)
    env.add(floor)
    return floor


class UnicycleAgent:
    """Bundle unicycle kinematics and Swift visuals."""

    def __init__(self, name: str, start_state: Sequence[float], color: Tuple[float, float, float, float], dt: float) -> None:
        self.name = name
        self._robot = rtb.Unicycle(dt=dt)  # same sampling time as the simulation
        self._robot.init(np.array(start_state, dtype=float))
        self._visual = make_agent(color=color)

    def register(self, env: swift.Swift) -> None:
        env.add(self._visual.body)
        env.add(self._visual.head)
        self.update_visual()

    def state(self) -> np.ndarray:
        return np.asarray(self._robot.q, dtype=float)

    def position(self) -> np.ndarray:
        return self.state()[:2]

    def update_visual(self) -> None:
        self._visual.update(state_to_pose(self.state()))

    def apply_velocity_cmd(self, command: Sequence[float]) -> None:
        # Here we directly use the step function of the unicycle model
        # because of how the unicycles are defined in roboticstoolbox
        self._robot.step(np.array(command, dtype=float))
        self.update_visual()

    def teleport(self, pose: Sequence[float]) -> None:
        self._robot.init(np.array(pose, dtype=float))
        self.update_visual()


def main() -> None:
    # Exercise parameters
    scenario = 1  # 1: naive cat only, 2: + smart cat, 3: + noise on the measured position of the mouse
    filter_alpha = 1.0  # filter of the velocity estimated by the smart cat (1: no filter). Step 4 of the exercise: try 0.3
    noise_std = 0.10 if scenario >= 3 else 0.0  # sigma [m] of the noise on the measured position of the mouse

    # Simulation parameters
    dt = 0.05
    n_races = 20  # number of races to simulate
    catch_distance = 0.25  # [m] a cat catches the mouse when it gets closer than this
    race_timeout = 30.0  # [s] a race longer than this ends with no winner
    max_races_without_winner = 3  # stop if nobody catches the mouse in this many races in a row
    world_bounds = (-2.5, 2.5, -2.5, 2.5)  # min_x, max_x, min_y, max_y
    seed = None  # set an integer to repeat exactly the same game
    rng = np.random.default_rng(None if seed is None else seed + 1)  # noise of the measurements
    speed = 3.0  # speed of the animation in Swift (1 = real time); it does not change the results

    # Launch Swift viewer
    env = swift.Swift()
    env.launch(realtime=speed, browser=SWIFT_BROWSER)
    time.sleep(1.0)

    # Robots: both cats start each race from the same pose (x, y, theta)
    start_pose = [0.0, -2.0, np.pi / 2]
    min_start_distance = 1.0  # [m] the mouse never appears closer than this to the starting pose of the cats
    mouse_agent = UnicycleAgent("mouse", [0.0, 0.0, 0.0], COLOR_RED, dt)
    cat_agents = {"naive cat": UnicycleAgent("naive cat", start_pose, COLOR_ORANGE, dt)}
    if scenario >= 2:
        cat_agents["smart cat"] = UnicycleAgent("smart cat", start_pose, COLOR_BLUE, dt)

    add_world_bounds(env, world_bounds)
    mouse_agent.register(env)
    for agent in cat_agents.values():
        agent.register(env)

    # Controllers
    mouse = Mouse(
        linear_velocity_gain=0.6,
        angular_velocity_gain=2.0,
        world_bounds=world_bounds,
        goal_tolerance=0.15,
        seed=seed,
    )
    cat_params = dict(
        linear_velocity_gain=1.0,
        angular_velocity_gain=3.0,
        max_linear_velocity=0.6,
        max_angular_velocity=2.5,
    )
    cats = {"naive cat": NaiveCat(**cat_params)}
    if scenario >= 2:
        cats["smart cat"] = SmartCat(dt=dt, velocity_filter_alpha=filter_alpha, **cat_params)

    # Where the smart cat aims (blue sphere), and where the cats see the mouse (red sphere, only with noise)
    aim_marker = sg.Sphere(radius=AIM_RADIUS, pose=HIDDEN, color=COLOR_AIM)
    measured_marker = sg.Sphere(radius=MEASURED_RADIUS, pose=HIDDEN, color=COLOR_MEASURED)
    if "smart cat" in cats:
        env.add(aim_marker)
    if noise_std > 0:
        env.add(measured_marker)

    # Legend and live readout, in the side panel of Swift
    env.add(swift.Label("Red: mouse"))
    env.add(swift.Label("Orange: naive cat"))
    if "smart cat" in cats:
        env.add(swift.Label("Blue: smart cat (the blue sphere is where it aims)"))
    if noise_std > 0:
        env.add(swift.Label(f"Small red sphere: where the cats see the mouse (noise {100 * noise_std:.1f} cm)"))
    label_score = swift.Label("", compact=True)
    env.add(label_score)
    env.step(0.0)

    # Data recording
    races = []  # (duration [s], winner); the winner is None if nobody caught the mouse in time
    wins = {name: 0 for name in cats}
    t = 0.0
    race_start = 0.0
    races_without_winner = 0

    # Main loop: one race after the other
    while len(races) < n_races and races_without_winner < max_races_without_winner:
        # 1) Sense: the cats measure the position of the mouse (with some noise in scenario 3)
        mouse_state = mouse_agent.state()
        mouse_measured = mouse_state[:2] + rng.normal(0.0, noise_std, 2)

        # 2) Think: compute the commands
        mouse_cmd = mouse.compute_control(mouse_state)
        cat_cmds = {name: cats[name].compute_control(agent.state(), mouse_measured) for name, agent in cat_agents.items()}

        # 3) Act: apply the commands
        mouse_agent.apply_velocity_cmd(mouse_cmd)
        for name, agent in cat_agents.items():
            agent.apply_velocity_cmd(cat_cmds[name])
        t += dt

        # 4) Referee: is a cat close enough to the mouse? (true positions, not the measured ones)
        distances = {name: float(np.linalg.norm(agent.position() - mouse_agent.position())) for name, agent in cat_agents.items()}
        closest = min(distances, key=distances.get)
        winner = closest if distances[closest] < catch_distance else None

        if winner is not None or t - race_start >= race_timeout:
            duration = t - race_start
            races.append((duration, winner))
            if winner is not None:
                wins[winner] += 1
                races_without_winner = 0
            else:
                races_without_winner += 1
            print(f"race {len(races):2d}: {winner or 'nobody'} after {duration:.1f} s")

            # Next race: the mouse jumps to a new random pose (not too close to the cats),
            # the cats go back to the starting pose and forget the past
            for _ in range(100):
                new_pose = mouse.sample_pose()
                if np.hypot(new_pose[0] - start_pose[0], new_pose[1] - start_pose[1]) >= min_start_distance:
                    break
            mouse_agent.teleport(new_pose)
            mouse.reset_goal()
            for name, agent in cat_agents.items():
                agent.teleport(start_pose)
                cats[name].reset()
            race_start = t

        # Update the markers and the readout
        if "smart cat" in cats:
            aim_point = cats["smart cat"].aim_point
            aim_marker.T = HIDDEN if aim_point is None else sm.SE3(aim_point[0], aim_point[1], AIM_RADIUS + FLOOR_HEIGHT)
        if noise_std > 0:
            measured_marker.T = sm.SE3(mouse_measured[0], mouse_measured[1], MEASURED_RADIUS + FLOOR_HEIGHT)
        score = ", ".join(f"{name}: {wins[name]}" for name in cats)
        label_score.label = f"Race {min(len(races) + 1, n_races)} of {n_races} | wins: {score}"

        env.step(dt)

    # Cleanup
    env.close()

    if races_without_winner >= max_races_without_winner:
        print(f"Nobody caught the mouse in {max_races_without_winner} races in a row: stopping.")

    # Results
    durations = np.array([duration for duration, _ in races])
    print(f"{len(races)} races, median duration {np.median(durations):.1f} s")
    for name in cats:
        print(f"{name:9s}: {wins[name]:2d} wins")
    n_nobody = sum(winner is None for _, winner in races)
    if n_nobody > 0:
        print(f"nobody   : {n_nobody:2d} races")

    # Plot the results: who wins the races (left), and how long each race lasts (right).
    # The axes are fixed, so that the plots of the different scenarios can be compared side by side.
    colors = {"naive cat": "tab:orange", "smart cat": "tab:blue", None: "0.6"}
    outcomes = list(cats) + ([None] if n_nobody > 0 else [])  # None: nobody caught the mouse in time
    outcome_names = {name: name for name in cats}
    outcome_names[None] = "nobody"

    title = f"Scenario {scenario}: " + ("the naive cat alone" if len(cats) == 1 else "naive cat vs smart cat")
    details = []
    if noise_std > 0:
        details.append(f"noise {100 * noise_std:.1f} cm")
    if "smart cat" in cats and filter_alpha != 1.0:
        details.append(f"filter alpha = {filter_alpha}")
    if details:
        title += " (" + ", ".join(details) + ")"

    if len(cats) > 1:
        fig, (ax_wins, ax_races) = plt.subplots(1, 2, figsize=(12, 4.8), width_ratios=[1, 2.2], layout="constrained")

        # Races won by each cat (and races with no winner, if any)
        counts = [sum(winner == outcome for _, winner in races) for outcome in outcomes]
        y = np.arange(len(outcomes))
        ax_wins.barh(y, counts, height=0.3, color=[colors[outcome] for outcome in outcomes])
        for yi, count in zip(y, counts):
            ax_wins.text(count + 0.02 * n_races, yi, f"{count} of {len(races)}", va="center")
        ax_wins.set_yticks(y, [outcome_names[outcome] for outcome in outcomes])
        ax_wins.set_ylim(len(outcomes) - 0.4, -0.6)  # first cat on top
        ax_wins.set_xlim(0, 1.3 * n_races)  # room for the labels at the end of the bars
        ax_wins.set_xticks(np.linspace(0, n_races, 3 if n_races % 2 == 0 else 2))
        ax_wins.set_title("Races won", loc="left")
        ax_wins.set_xlabel("number of races")
        ax_wins.set_axisbelow(True)
        ax_wins.grid(axis="x", color="0.95")
        ax_wins.spines[["top", "right"]].set_visible(False)
    else:
        fig, ax_races = plt.subplots(figsize=(8.5, 4.8), layout="constrained")

    # Duration of each race, in the order of the races, colored by winner
    race_numbers = np.arange(1, len(races) + 1)
    ax_races.bar(race_numbers, durations, width=0.5, color=[colors[winner] for _, winner in races])
    median = float(np.median(durations))
    ax_races.axhline(median, color="0.2", lw=1)
    ax_races.annotate(f"median\n{median:.1f} s", xy=(1.0, median), xycoords=("axes fraction", "data"),
                      xytext=(6, 0), textcoords="offset points", va="center", ha="left")
    ax_races.set_xlim(0.3, n_races + 0.7)
    ax_races.set_xticks(np.arange(1, n_races + 1) if n_races <= 15 else np.arange(5, n_races + 1, 5))
    ax_races.set_ylim(0, 20.0 if durations.max() <= 20.0 else race_timeout)  # races last less than 20 s, except timeouts
    ax_races.set_yticks(np.arange(0.0, ax_races.get_ylim()[1] + 1.0, 5.0))
    ax_races.set_title("Duration of each race", loc="left")
    ax_races.set_xlabel("race")
    ax_races.set_ylabel("time to catch the mouse [s]")
    ax_races.set_axisbelow(True)  # grid behind the bars
    ax_races.grid(axis="y", color="0.95")
    ax_races.spines[["top", "right"]].set_visible(False)
    if len(outcomes) > 1:
        # One legend for the whole figure, below the plots
        handles = [mtb.patches.Patch(color=colors[outcome], label=f"won by {outcome_names[outcome]}" if outcome else "nobody (timeout)") for outcome in outcomes]
        fig.legend(handles=handles, loc="outside lower center", ncols=len(handles), frameon=False)

    fig.suptitle(title, fontsize=14)
    filename = f"cat_and_mouse_scenario{scenario}" + (f"_alpha{filter_alpha}" if filter_alpha != 1.0 else "") + ".png"
    plt.savefig(filename, dpi=150)
    print(f"Saved plot to {filename}")


if __name__ == "__main__":
    main()
