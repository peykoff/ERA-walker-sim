"""
Swift simulation in which two Panda arms track a target moving along a circle.

- Orange plate: the controller feeds back only the position error
  (resolved-rate motion control, as in the notebooks 4 and 6).
- Blue plate: the controller also uses the velocity of the target (feedforward).

The two robots use the same controller, with the same gain: the only
difference is the feedforward term.
"""

from __future__ import annotations

from typing import Optional, Sequence
import time

from dataclasses import dataclass
from typing import Tuple
import numpy as np
import roboticstoolbox as rtb
import spatialgeometry as sg
import spatialmath as sm
import swift
import matplotlib as mtb
import matplotlib.pyplot as plt

mtb.rcParams.update(mtb.rcParamsDefault)

# Import the controller and the reference trajectory
from arm_controller import ArmTrackingController, ArmTrackingParams

SWIFT_BROWSER = "browser"

# Visual parameters
COLOR_RED = (0.8, 0.2, 0.3, 1.0)  # target
COLOR_GREY = (0.5, 0.5, 0.5, 1.0)  # path of the target
COLOR_ORANGE = (1.0, 0.5, 0.0, 1.0)  # plate: position only
COLOR_BLUE = (0.2, 0.5, 0.8, 1.0)  # plate: position + feedforward
TARGET_RADIUS = 0.02
PATH_DOT_RADIUS = 0.005
N_PATH_DOTS = 24

# Arm agent
class ArmAgent:
    """Bundle robot model and Swift visualization."""

    def __init__(self, name: str, base: Optional[sm.SE3] = None, start_config: Optional[Sequence[float]] = None) -> None:
        self.name = name
        self._robot = rtb.models.Panda()
        self._robot.base = sm.SE3() if base is None else base
        self._robot.q = self._robot.qr if start_config is None else np.array(start_config, dtype=float)

    @property
    def robot(self) -> rtb.ERobot:
        return self._robot

    @property
    def base(self) -> sm.SE3:
        return self._robot.base

    def register(self, env: swift.Swift) -> None:
        env.add(self._robot)

    def ee_position_in_base(self) -> np.ndarray:
        """Position of the end-effector in the frame of the robot base."""
        return np.asarray(self._robot.fkine(self._robot.q, include_base=False).t, dtype=float)

    def to_world_point(self, p: np.ndarray) -> np.ndarray:
        """Express a point given in the frame of the robot base in the world frame."""
        return self.base.R @ p + self.base.t

    def apply_velocity_cmd(self, qdot: np.ndarray) -> None:
        self._robot.qd = qdot


# Reference trajectory
@dataclass
class CircleTrajectory:
    """Target moving at constant speed along a circle in the y-z plane.

    The circle is expressed in the frame of the robot base:

        x*(t) = c + R (0, cos(w t), sin(w t)),   with w = 2 pi / T
    """

    center: Tuple[float, float, float] = (0.5, 0.0, 0.4)  # c [m]
    radius: float = 0.15  # R [m]
    period: float = 6.0  # T [s], time of one lap

    @property
    def angular_velocity(self) -> float:
        """w = 2 pi / T [rad/s]."""
        return 2 * np.pi / self.period

    @property
    def speed(self) -> float:
        """Speed of the target, R w [m/s]."""
        return self.radius * self.angular_velocity

    def position(self, t: float) -> np.ndarray:
        """Position of the target x*(t) [m]."""
        w = self.angular_velocity
        return np.asarray(self.center, dtype=float) + self.radius * np.array([0.0, np.cos(w * t), np.sin(w * t)])

    def velocity(self, t: float) -> np.ndarray:
        """Velocity of the target x_dot*(t) [m/s], i.e. the time derivative of position(t)."""
        w = self.angular_velocity
        return self.radius * w * np.array([0.0, -np.sin(w * t), np.cos(w * t)])


# Main simulation
def main() -> None:
    # Simulation parameters
    dt = 0.05
    simulation_time = 18.0  # seconds (3.0 laps)

    # Reference trajectory, the same in the frame of each robot base
    trajectory = CircleTrajectory(center=(0.5, 0.0, 0.4), radius=0.15, period=6.0)

    # Controller parameters, the same for the two robots (except for the feedforward)
    gain = 1.5  # lambda: try also 3 and 6
    pinv_damping = 0.01  # sigma^2: try also 0.2

    env = swift.Swift()
    env.launch(realtime=True, browser=SWIFT_BROWSER)
    time.sleep(1.0)

    # Two Pandas side by side, 1 m apart along y
    cases = [
        # (name, base of the robot, color of the plate, feedforward)
        ("position only", sm.SE3(0.0, 0.5, 0.0), COLOR_ORANGE, False),
        ("position + feedforward", sm.SE3(0.0, -0.5, 0.0), COLOR_BLUE, True),
    ]

    # Save the agents, controllers and targets in lists (of size 2), to organize and update them in the main loop more easily
    agents, controllers, targets = [], [], []
    for name, base, color, feedforward in cases:
        # Create the agent and register it in Swift, with a colored plate under the robot
        agent = ArmAgent(name, base=base)
        agent.register(env)
        env.add(sg.Cuboid(scale=[0.6, 0.6, 0.02], pose=base * sm.SE3(0.0, 0.0, 0.01), color=color))

        # Create the controller for this agent, with the same gain and damping, but different feedforward
        params = ArmTrackingParams(gain=gain, pinv_damping=pinv_damping, feedforward=feedforward)
        agents.append(agent)
        controllers.append(ArmTrackingController(params=params))

        # Create the target (red sphere) and its path (grey dots) for visualization in Swift
        for t_dot in np.linspace(0.0, trajectory.period, N_PATH_DOTS, endpoint=False):
            # Position of one point on the target path in the world frame
            p = agent.to_world_point(trajectory.position(t_dot))
            env.add(sg.Sphere(radius=PATH_DOT_RADIUS, pose=sm.SE3(p), color=COLOR_GREY))
        
        # Target itself is a red sphere, initially at the first point of the path
        target = sg.Sphere(radius=TARGET_RADIUS, pose=sm.SE3(agent.to_world_point(trajectory.position(0.0))), color=COLOR_RED)
        env.add(target)
        targets.append(target)

    # Legend and live readout, in the side panel of Swift (Swift cannot write text in the 3D scene)
    env.add(swift.Label("Orange plate: position only"))
    env.add(swift.Label("Blue plate: position + feedforward"))
    label_time = swift.Label("", compact=True)
    env.add(label_time)
    labels = []
    for agent in agents:
        label = swift.Label("", compact=True)
        env.add(label)
        labels.append(label)
    env.step(0.0)  # initial step to update visuals

    # Data recording
    time_log = []
    dist_logs = [[] for _ in agents]
    ee_logs = [[] for _ in agents]

    # Main control loop
    steps = int(simulation_time / dt)
    for k in range(steps):
        # Simulation time [s]
        t = k * dt

        # Iterate over the two robots scenarios to compute the control and update the visualization
        for i, (agent, controller, target, label) in enumerate(zip(agents, controllers, targets, labels)):
            # Desired position and velocity of the target, in the frame of the robot base
            x_des = trajectory.position(t)
            x_dot_des = trajectory.velocity(t)

            # Compute the joint velocities q_dot
            q_dot, _ = controller.compute_qdot(robot=agent.robot, x_des=x_des, x_dot_des=x_dot_des)

            # Distance from the target, measured here (independently of the controller), in the frame of the base
            p = agent.ee_position_in_base()
            dist = float(np.linalg.norm(x_des - p))

            agent.apply_velocity_cmd(q_dot)
            target.T = sm.SE3(agent.to_world_point(x_des))  # Swift draws in the world frame
            label.label = f"{agent.name}, distance from the target: {1000 * dist:.1f} mm"

            # Log data
            dist_logs[i].append(dist)
            ee_logs[i].append(p)

        label_time.label = f"t = {t:.1f} s"
        time_log.append(t)
        env.step(dt)

    # Cleanup viewer
    env.close()

    # Convert logs to arrays
    time_log = np.array(time_log)
    dist_logs = [np.array(d) for d in dist_logs]
    ee_logs = [np.array(p) for p in ee_logs]

    # Steady state: after the first lap
    steady = time_log >= trajectory.period
    for agent, dist in zip(agents, dist_logs):
        print(f"{agent.name:23s}: mean distance from the target after the first lap: {1000 * dist[steady].mean():.1f} mm")

    # Plot results
    colors = ["tab:orange", "tab:blue"]
    fig, axs = plt.subplots(1, 2, figsize=(13, 5))
    fig.suptitle(rf"Tracking a target moving along a circle ($\lambda$ = {gain}, $\sigma^2$ = {pinv_damping})", fontsize=14)

    # Distance from the target over time
    for agent, dist, color in zip(agents, dist_logs, colors):
        axs[0].plot(time_log, 1000 * dist, color=color, label=agent.name)
    axs[0].set_title("Distance from the target")
    axs[0].set_xlabel("t [s]")
    axs[0].set_ylabel("distance [mm]")
    axs[0].grid(color="0.95")
    axs[0].legend()

    # Paths of the end-effector in the y-z plane, after the first lap (frame of the robot base)
    s = np.linspace(0.0, trajectory.period, 200)
    circle = np.array([trajectory.position(si) for si in s])
    axs[1].plot(circle[:, 1], circle[:, 2], "k--", lw=1, label="target")
    for agent, p, color in zip(agents, ee_logs, colors):
        axs[1].plot(p[steady, 1], p[steady, 2], color=color, label=agent.name)
    axs[1].set_title("End-effector paths after the first lap")
    axs[1].set_xlabel("y [m]")
    axs[1].set_ylabel("z [m]")
    axs[1].set_aspect("equal")
    axs[1].grid(color="0.95")
    axs[1].legend(loc="center left", bbox_to_anchor=(1.02, 0.5))

    fig.align_labels()
    plt.tight_layout(rect=[0, 0.03, 1, 0.95])
    plt.savefig("arm_tracking.png", dpi=150)
    print("Saved plot to arm_tracking.png")


if __name__ == "__main__":
    main()
