"""Shared measured acceptance for pipelined and whole-trajectory opening."""
from dataclasses import dataclass
import math
from typing import Any

SINGLE_GRASP_ANGLE_TOLERANCE = math.radians(1.0)
# Opening accuracy and stationary-window motion are independent requirements.
# Widening the accepted final angle must not also admit a less stable door.
SINGLE_GRASP_STABILITY_ANGLE_TOLERANCE = 0.005


@dataclass(frozen=True)
class SingleGraspObservation:
    """Measured grasp inputs only; never a complete collision-planning scene."""

    positions: dict[str, float]
    timestamp: float
    measured_angle: float
    world_from_model: Any
    hinge_pose: Any
    hinge_axis: Any
    door_pose: Any
    contact_obstacles: tuple[Any, ...]


def validate_grasp_observation(contact, inclination_dot, grasp_error, config):
    if inclination_dot < math.cos(config.alignment_tolerance_rad)-1e-12 and not contact['retained']:
        raise RuntimeError('door-axis inclination drift exceeds the model alignment tolerance')
    if contact['established']:
        if not contact['retained']:
            raise RuntimeError('revolute_door lost established opposing grasp contacts')
    elif grasp_error > config.alignment_tolerance_m:
        raise RuntimeError(f'revolute_door captured EE/door position drifted: {grasp_error:.6f} m')


@dataclass(frozen=True)
class TerminalWindow:
    since: float | None = None
    low: float = 0.
    high: float = 0.
    samples: int = 0


def update_terminal_window(window, *, timestamp, angle, target, tolerance, radius, config):
    """Original non-latched, in-band, stationary >=0.5 s / >=3 samples gate."""
    if abs(target-angle) > tolerance:
        return TerminalWindow(None, window.low, window.high, 0), False
    room = .1*min(tolerance, SINGLE_GRASP_STABILITY_ANGLE_TOLERANCE,
                  config.alignment_tolerance_rad,
                  config.alignment_tolerance_m/max(config.alignment_tolerance_m, radius))
    low, high = min(window.low, angle), max(window.high, angle)
    if window.since is None or high-low > room:
        updated = TerminalWindow(timestamp, angle, angle, 1)
    else:
        updated = TerminalWindow(window.since, low, high, window.samples+1)
    done = (updated.samples >= 3 and
            timestamp-updated.since+1e-12 >= max(.5, 5*config.dt))
    return updated, done


class SingleGraspMonitor:
    """Observe actual states only; never solve a QP or alter the planned path."""
    def __init__(self, execution, state):
        from .grasp_contact import GraspContactWitness
        self.execution = execution
        self.robot = execution.robot
        self.config = execution.config
        self.motion = execution.motion
        self.witness = GraspContactWitness(self.robot, self.motion.contact, self.config.alignment_tolerance_m)
        self.window = TerminalWindow()
        self.timestamp = None
        self.samples = 0
        self.maximum_gap_s = 0.
        self.last = None
        self.hinge_in_tool = None
        self.ee_in_door = None
        self.observe(state)

    def observe(self, state: Any) -> dict[str, Any] | None:
        return self._observe(state, state.obstacles)

    def observe_grasp(self, observation: SingleGraspObservation) -> dict[str, Any] | None:
        return self._observe(observation, observation.contact_obstacles)

    def _observe(self, state: Any, contact_obstacles: tuple[Any, ...]) -> dict[str, Any] | None:
        import numpy as np
        if self.timestamp is not None and state.timestamp <= self.timestamp:
            return None  # A repeated capture is not another fresh observation.
        positions, _, _ = self.execution._captured_model_positions(state)
        self.robot.update(self.robot.configuration(positions))
        root = state.world_from_model
        hinge = root.inverse()*state.hinge_pose
        door = root.inverse()*state.door_pose
        current = self.robot.pose(self.motion.ee)
        axis = root.rotation.T @ state.hinge_axis
        if self.hinge_in_tool is None:
            self.hinge_in_tool = current.rotation.T @ axis
            self.ee_in_door = door.actInv(current.translation)
        reference = door.act(self.ee_in_door)
        error = float(np.linalg.norm(current.translation-reference))
        contact = self.witness.observe(contact_obstacles)
        dot = float(axis @ (current.rotation @ self.hinge_in_tool))
        validate_grasp_observation(contact, dot, error, self.config)
        radius = float(np.linalg.norm(np.cross(axis, reference-hinge.translation)))
        self.window, done = update_terminal_window(self.window, timestamp=state.timestamp,
            angle=state.measured_angle, target=self.motion.door.target_angle_rad,
            tolerance=SINGLE_GRASP_ANGLE_TOLERANCE, radius=radius, config=self.config)
        if self.timestamp is not None:
            self.maximum_gap_s = max(self.maximum_gap_s, state.timestamp-self.timestamp)
        self.timestamp = state.timestamp
        self.samples += 1
        self.last = {'sim_time_s':state.timestamp, 'measured_angle_rad':state.measured_angle,
            'angle_error_rad':self.motion.door.target_angle_rad-state.measured_angle,
            'angle_tolerance_rad':SINGLE_GRASP_ANGLE_TOLERANCE, 'grasp_contact':contact,
            'grasp_error_m':error, 'terminal_samples':self.window.samples,
            'terminal_since_s':self.window.since, 'terminal_ready':done,
            'fresh_samples':self.samples, 'maximum_observation_gap_s':self.maximum_gap_s}
        return self.last
