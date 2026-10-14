"""Measured jaw release and a conservative, whole-tool withdrawal certificate."""

from __future__ import annotations

import math
from typing import Any


class IncrementalRelease:
    """Release a grasp without prescribing a full-open aperture or changing FK.

    All collision geometry on the tool's terminal joint and its descendants is
    checked. Carrier joints and other branches are not translated with the tool.
    Scene exemptions apply to individual (frame, obstacle) pairs, except that
    the grasped handle is always checked even if contact was previously allowed.
    Robot self-collision remains the enclosing motion solver's responsibility.
    """

    def __init__(self, config: Any, motion: Any, robot: Any, pull: Any) -> None:
        import numpy as np

        self.config, self.motion, self.robot, self.pull = config, motion, robot, pull
        model = robot.model
        if not model.existFrame(pull.frame):
            raise ValueError(f"release tool frame absent from robot: {pull.frame}")
        parent = model.frames[model.getFrameId(pull.frame)].parentJoint
        if parent == 0:
            raise ValueError("release requires a terminal tool on a controlled joint")

        def on_tool(joint: int) -> bool:
            while joint and joint != parent:
                joint = model.parents[joint]
            return bool(joint == parent)

        self.geometry = tuple(g for g in robot.geometry.geometryObjects if on_tool(g.parentJoint))
        if not self.geometry:
            raise ValueError("release requires measured terminal tool collision geometry")
        if not pull.open_joints:
            raise ValueError("release requires independent gripper opening joints")
        self.tolerances: dict[str, float] = {}
        for name, target in pull.open_joints.items():
            if name not in robot.independent:
                raise ValueError(f"release opening joint absent or not independent: {name}")
            index = model.getJointId(name)
            joint = model.joints[index]
            if index == parent or not on_tool(index):
                raise ValueError(f"release opening joint is not a tool descendant: {name}")
            if (joint.nq != 1
                    or not model.lowerPositionLimit[joint.idx_q] <= target <= model.upperPositionLimit[joint.idx_q]):
                raise ValueError(f"invalid release opening target: {name}")
            self.tolerances[name] = (config.alignment_tolerance_m if joint.shortname().startswith("JointModelP")
                                     else config.alignment_tolerance_rad)
        self._data = model.createData()
        self._started: float | None = None
        self._last_time: float | None = None
        self._last_observed_time: float | None = None
        self._directions: dict[str, float] = {}
        self._progress_positions: dict[str, float] = {}
        self.targets: dict[str, float] = {}
        self.pose_offset = np.zeros(3)
        self.handle_clearance: float | None = None
        self.other_clearance: float | None = None
        self.path_clear = False
        self.progress_time: float | None = None
        self.required_other_clearance = config.safe_distance + config.alignment_tolerance_m
        self._physical_opening_fraction = .25

    def _physical_opening_step(self, name: str) -> float:
        """The physical admission cap also sets meaningful measured progress."""
        return self.tolerances[name]*self._physical_opening_fraction

    def start(self, state: Any) -> None:
        """Begin from the captured jaw positions; never assume a commanded pose."""
        import numpy as np

        if not math.isfinite(state.timestamp):
            raise ValueError("release requires a finite measurement timestamp")
        positions = {name: float(state.positions[name]) for name in self.pull.open_joints}
        if not all(math.isfinite(value) for value in positions.values()):
            raise ValueError("release requires finite measured gripper positions")
        self._started = self.progress_time = state.timestamp
        self._last_time = None
        self._last_observed_time = None
        self._progress_positions = positions
        self._directions = {
            name: float(np.sign(target - positions[name])) for name, target in self.pull.open_joints.items()
        }
        self.targets = {}
        self.pose_offset = np.zeros(3)
        self.handle_clearance = self.other_clearance = None
        self.path_clear = False

    def observe_progress(self, state: Any, *, measured_positions: Any = None) -> bool:
        """Account only fresh measured driver motion toward its opening limit.

        The serial policy observes before its stall gate and numerical search;
        update may observe that same capture again without renewing the clock.
        """
        if self._started is None:
            raise RuntimeError("release must be started before observing progress")
        timestamp = state.timestamp
        if (not math.isfinite(timestamp) or timestamp < self._started
                or (self._last_observed_time is not None and timestamp < self._last_observed_time)):
            raise ValueError("release progress requires fresh measured state")
        source = state.positions if measured_positions is None else measured_positions
        positions = {name: float(source[name]) for name in self.pull.open_joints}
        if not all(math.isfinite(value) for value in positions.values()):
            raise ValueError("release requires finite measured gripper positions")
        if timestamp == self._last_observed_time:
            return False
        self._last_observed_time = timestamp
        progressed = False
        for name, limit in self.pull.open_joints.items():
            previous, measured = self._progress_positions[name], positions[name]
            direction = self._directions[name]
            threshold = self._physical_opening_step(name)*.25
            if direction*(limit-previous) > 0 and direction*(measured-previous) > threshold:
                self.progress_time = timestamp
                self._progress_positions[name] = measured
                progressed = True
        return progressed

    def update(self, state: Any, obstacles: Any, withdrawal: Any) -> bool:
        """Request one small opening step, or certify measured partial release."""
        return self._update(state, obstacles, withdrawal, completion_progress=True)

    def _update_unloading(self, state: Any, obstacles: Any, withdrawal: Any) -> bool:
        """Check current clearance without treating it as new jaw progress."""
        return self._update(state, obstacles, withdrawal, completion_progress=False)

    def _next_opening_targets(self, state: Any) -> dict[str, float]:
        """Propose one measured increment; physical admission remains separate."""
        if self._started is None:
            raise RuntimeError("release must be started before requesting opening")
        if not math.isfinite(state.timestamp) or state.timestamp < self._started:
            raise ValueError("release requires a finite measured opening timestamp")
        targets = {}
        for name, limit in self.pull.open_joints.items():
            measured = float(state.positions[name])
            if not math.isfinite(measured):
                raise ValueError("release requires finite measured gripper positions")
            remaining = limit-measured
            if self._directions[name]*remaining > 1e-9:
                increment = min(self.tolerances[name]*.25, abs(remaining))
                targets[name] = measured+math.copysign(increment, remaining)
        return targets

    def _measure_clearance(self, positions: Any, obstacles: Any) -> tuple[
        list[float], list[float], list[tuple[Any, Any, Any]], list[tuple[float, Any, Any]], Any,
    ]:
        """Measure whole-tool geometry without advancing release state or clocks."""
        import pinocchio as pin
        from fastsim_wholebody_qp.model import distance

        obstacles = tuple(obstacles)
        if sum(item.name == self.motion.contact.geometry for item in obstacles) != 1:
            raise ValueError("release requires exactly one captured handle collision geometry")
        pin.forwardKinematics(self.robot.model, self._data, self.robot.configuration(positions))
        handle_gaps: list[float] = []
        other_gaps: list[float] = []
        pairs: list[tuple[Any, Any, Any]] = []
        other_witnesses: list[tuple[float, Any, Any]] = []
        for geometry in self.geometry:
            frame = self.robot.model.frames[geometry.parentFrame].name
            pose = self._data.oMi[geometry.parentJoint] * geometry.placement
            for obstacle in obstacles:
                is_handle = obstacle.name == self.motion.contact.geometry
                if not is_handle and frame in obstacle.allowed_frames:
                    continue
                gap, first, second = distance(geometry.geometry, pose, obstacle.shape, obstacle.pose)
                if not math.isfinite(gap):
                    raise ValueError("release requires finite collision distances")
                (handle_gaps if is_handle else other_gaps).append(gap)
                pairs.append((geometry.geometry, pose, obstacle))
                if not is_handle:
                    other_witnesses.append((gap, first, second))
        tool = self.robot.model.frames[self.robot.model.getFrameId(self.pull.frame)]
        actual = self._data.oMi[tool.parentJoint]*tool.placement
        return handle_gaps, other_gaps, pairs, other_witnesses, actual

    def _measure_withdrawal(self, positions: Any, obstacles: Any, withdrawal: Any) -> tuple[
        float, float | None, list[tuple[float, Any, Any]], bool,
    ]:
        """Check one current raw ray without updating clocks, targets or progress."""
        import numpy as np

        withdrawal = np.asarray(withdrawal, dtype=float)
        if withdrawal.shape != (3,) or not np.all(np.isfinite(withdrawal)):
            raise ValueError("release withdrawal must be a finite 3-vector")
        handle, other, pairs, witnesses, _ = self._measure_clearance(positions, obstacles)
        handle_gap, other_gap = min(handle), min(other) if other else None
        clear = handle_gap >= self.config.safe_distance and (
            other_gap is None or other_gap >= self.config.safe_distance
        )
        return handle_gap, other_gap, witnesses, clear and all(
            self._translation_clear(*pair, withdrawal) for pair in pairs
        )

    def _update(self, state: Any, obstacles: Any, withdrawal: Any, *, completion_progress: bool) -> bool:
        import numpy as np

        if self._started is None:
            raise RuntimeError("release must be started before update")
        if (not math.isfinite(state.timestamp) or state.timestamp < self._started
                or (self._last_time is not None and state.timestamp <= self._last_time)):
            raise ValueError("release requires fresh measured state")
        withdrawal = np.asarray(withdrawal, dtype=float)
        if withdrawal.shape != (3,) or not np.all(np.isfinite(withdrawal)):
            raise ValueError("release withdrawal must be a finite 3-vector")
        obstacles = tuple(obstacles)
        if sum(item.name == self.motion.contact.geometry for item in obstacles) != 1:
            raise ValueError("release requires exactly one captured handle collision geometry")
        self.observe_progress(state)
        # Private FK follows this measurement even if another solver most
        # recently used the shared robot model for a speculative configuration.
        self._last_time = state.timestamp
        self.targets = {}
        self.pose_offset = np.zeros(3)
        self.handle_clearance, self.other_clearance, other_witnesses, self.path_clear = self._measure_withdrawal(
            state.positions, obstacles, withdrawal,
        )
        if self.path_clear:
            if state.timestamp > self._started:
                if completion_progress:
                    self.progress_time = state.timestamp
                return True
            return False
        if other_witnesses:
            gap, first, second = min(other_witnesses, key=lambda item: item[0])
            away = first - second
            norm = float(np.linalg.norm(away))
            room = min(self.config.alignment_tolerance_m,
                       max(0., self.handle_clearance - self.config.safe_distance))
            correction = min(room, max(0., self.required_other_clearance - gap))
            if norm > 1e-12:
                self.pose_offset = away / norm * math.copysign(correction, gap)
        # A fresh capture follows every small jaw movement. The enclosing QP
        # first restores working clearance through a bounded pose correction.
        if ((self.other_clearance is None or self.other_clearance >= self.config.safe_distance)
                and np.linalg.norm(self.pose_offset) <= 1e-12):
            self.targets = self._next_opening_targets(state)
        return False

    def _translation_clear(self, shape: Any, pose: Any, obstacle: Any, withdrawal: Any) -> bool:
        """Bound every unsampled interval using 1-Lipschitz signed distance."""
        import numpy as np
        from fastsim_wholebody_qp.model import distance

        length = float(np.linalg.norm(withdrawal))
        direction = withdrawal / length if length > 1e-12 else np.zeros(3)
        travelled = 0.0
        for _ in range(128):
            candidate = pose.copy()
            candidate.translation += direction * travelled
            clearance = distance(shape, candidate, obstacle.shape, obstacle.pose)[0] - self.config.safe_distance
            if not math.isfinite(clearance) or clearance < 0:
                return False
            remaining = length - travelled
            if remaining <= clearance:
                return True
            if clearance <= 1e-9:
                return False
            travelled += clearance * .9
        return False
