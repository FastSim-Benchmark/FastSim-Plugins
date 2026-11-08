"""Small measured terminal corrections after the single global opening plan."""
import math
from dataclasses import dataclass, replace
import numpy as np
import pinocchio as pin


def terminal_start_configuration(execution, previous_positions, measured):
    robot = execution.robot
    before = execution._synchronize_unowned_geometry(robot.configuration(previous_positions), measured)
    positions = robot.positions(before)
    # Passive linkages have no drive reference to interpolate. Their captured
    # state can differ from the old trajectory snapshot under grasp load.
    # Actuated held joints retain their acknowledged command, including preload.
    positions.update({name: measured[name] for name in execution._passive_joints})
    return robot.configuration(positions)


class TerminalAngleFeedback:
    """Keep a fixed world anchor and learn a bounded angular load offset."""
    def __init__(self, target_angle, dt):
        self.target_angle, self.dt = target_angle, dt
        self.anchor = None
        self.initial_angle = None
        self.bias = 0.
        self.timestamp = None

    def target(self, state, world_tool):
        if self.anchor is None:
            self.anchor = world_tool.copy()
            self.initial_angle = state.measured_angle
        if self.timestamp is not None and state.timestamp <= self.timestamp:
            raise RuntimeError('terminal feedback requires fresh observations')
        self.timestamp = state.timestamp
        error = self.target_angle-state.measured_angle
        if abs(error) > math.radians(3.):
            raise RuntimeError('terminal feedback left its three-degree correction neighborhood')
        # The angle acceptance band remains one degree. This bounded integral
        # is a control target, never a replacement for measured acceptance.
        self.bias = float(np.clip(self.bias + self.dt*error, -.03, .03))
        delta = self.target_angle-self.initial_angle+self.bias
        axis = np.asarray(state.hinge_axis)
        rotation = pin.exp3(axis*delta)
        pivot = state.hinge_pose.translation
        return pin.SE3(rotation, pivot-rotation@pivot)*self.anchor


@dataclass(frozen=True)
class EndpointHoldCommand:
    """A checked drive reference; measured completion belongs to the monitor."""
    positions: dict[str, float]


class FullDoorTerminalServo:
    def __init__(self, execution, previous_positions, swept_names):
        from .bounded_frame_plan import BoundedFramePlanner
        if execution.solver is not None or execution.command_q is not None:
            raise RuntimeError('full trajectory terminal servo requires an unused contact controller')
        self.execution = execution
        execution._initial_command_positions = dict(previous_positions)
        execution._full_terminal_feedback = TerminalAngleFeedback(
            execution.motion.door.target_angle_rad, execution.config.dt)
        self.planner = BoundedFramePlanner(execution.robot, execution._prepared_solver, execution.config)
        self.swept_names = set(swept_names)
        self.minimum_base_clearance = None
        self.dwell_deadline = None
        self.dwell_finished = False

    def should_hold_endpoint(self, state):
        from .single_grasp_acceptance import SINGLE_GRASP_ANGLE_TOLERANCE
        if self.dwell_finished or self.execution.solver is not None:
            return False
        if abs(self.execution.motion.door.target_angle_rad-state.measured_angle) > SINGLE_GRASP_ANGLE_TOLERANCE:
            self.dwell_finished = True
            return False
        if self.dwell_deadline is None:
            self.dwell_deadline = state.timestamp+2.
        if state.timestamp >= self.dwell_deadline:
            self.dwell_finished = True
            return False
        return True

    def hold_endpoint(self, state, previous_positions):
        # The already applied global endpoint retains every actuated reference.
        # Give passive contact dynamics a bounded chance to satisfy the original
        # quiet window before introducing another integrated QP controller.
        command = EndpointHoldCommand(dict(previous_positions))
        command, diagnostics = self._validate_command(state, previous_positions, command)
        diagnostics.update(endpoint_dwell_active=True, endpoint_dwell_deadline_sim_s=self.dwell_deadline)
        return command, diagnostics

    def step(self, state, previous_positions):
        command = self.execution.step(state, close_on_done=False)
        command, diagnostics = self._validate_command(state, previous_positions, command)
        diagnostics['endpoint_dwell_active'] = False
        return command, diagnostics

    def _validate_command(self, state, previous_positions, command):
        from ..._continuation_geometry import validate_samples
        from fastsim_wholebody_qp.model import distance
        execution, robot = self.execution, self.execution.robot
        measured, _, _ = execution._captured_model_positions(state)
        before = terminal_start_configuration(execution, previous_positions, measured)
        # The controller's done branch can return an earlier command_q. Its
        # passive coordinates are geometry metadata, not drive targets. Bind
        # both ends to this capture even when no new QP command was produced.
        after = terminal_start_configuration(execution, command.positions, measured)
        command = replace(command, positions=dict(command.positions) |
                          {name: measured[name] for name in execution._passive_joints})
        # Keep corrections local to the already solved endpoint, and check the
        # exact interpolation which will be sent to the drives.
        change = pin.difference(robot.model, before, after)
        if not np.isfinite(change).all() or np.max(np.abs(change)) > .03:
            raise RuntimeError('terminal feedback exceeded its per-command correction bound')
        count = max(2, math.ceil(execution.config.dt/(1/60)), math.ceil(np.max(abs(change))/.005))
        samples = [(pin.interpolate(robot.model, before, after, i/count), execution.config.dt*i/count)
                   for i in range(count+1)]
        held = {n: robot.positions(after)[n] for n in execution._held_positions}
        failure, checks = validate_samples(self.planner, samples, state.obstacles, held)
        if failure:
            mismatches = {n: (robot.positions(before)[n], value) for n, value in held.items()
                          if abs(robot.positions(before)[n]-value) > 1e-6}
            raise RuntimeError(f'terminal correction collision validation failed: {failure}; '
                               f'{self.planner._continuation_collision_detail}; held={mismatches}')
        # Preserve the global planner's additional base/door clearance margin.
        for q, elapsed in samples:
            robot.update(q)
            for g, pose in zip(robot.geometry.geometryObjects, robot.geom_data.oMg):
                if robot.model.frames[g.parentFrame].name != 'mobile_base_link':
                    continue
                for obstacle in state.obstacles:
                    if obstacle.name not in self.swept_names:
                        continue
                    predicted = pin.SE3(pin.exp3(obstacle.angular_velocity*elapsed)@obstacle.pose.rotation,
                                        obstacle.pose.translation+obstacle.linear_velocity*elapsed)
                    gap = distance(g.geometry, pose, obstacle.shape, predicted)[0]
                    if self.minimum_base_clearance is None:
                        self.minimum_base_clearance = {}
                    key = (g.name, obstacle.name)
                    threshold = self.minimum_base_clearance.setdefault(
                        key, min(max(.02, execution.config.safe_distance), max(0., gap-1e-5)))
                    if not math.isfinite(gap) or gap < threshold-1e-6:
                        raise RuntimeError(f'terminal correction base/door clearance failed: {gap} < {threshold}')
        robot.update(after)
        return command, {'collision_samples':len(samples), 'collision_checks':checks,
                         'angle_bias_rad':execution._full_terminal_feedback.bias,
                         'feedback_active':execution.diagnostics.get('full_terminal_feedback_active', False),
                         'maximum_command_delta':float(np.max(abs(change)))}
