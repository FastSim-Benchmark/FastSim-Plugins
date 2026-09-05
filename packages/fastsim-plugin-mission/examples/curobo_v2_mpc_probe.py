"""Bounded CUDA solver probe; feedback is ideal command replay, not a simulator."""

from __future__ import annotations

import json
import statistics
import time

import torch
from curobo.model_predictive_control import ModelPredictiveControl, ModelPredictiveControlCfg
from curobo.types import JointState


def main() -> None:
    config = ModelPredictiveControlCfg.create(
        robot="franka.yml", optimization_dt=0.02, interpolation_steps=4,
    )
    mpc = ModelPredictiveControl(config)
    try:
        state = mpc.default_joint_state.clone().unsqueeze(0)
        mpc.setup(state)
        goal = mpc.compute_kinematics(state).tool_poses.as_goal(mpc.tool_frames).clone()
        goal.position[..., 1] += 0.1
        desired = goal.position.clone()
        if not mpc.update_goal_tool_poses(goal, run_ik=False):
            raise RuntimeError("MPC rejected the probe goal")
        times = []
        for _ in range(20):
            started = time.perf_counter()
            result = mpc.optimize_action_sequence(state)
            torch.cuda.synchronize()
            times.append(time.perf_counter() - started)
            if not bool(torch.all(result.success)) or result.action_sequence is None:
                raise RuntimeError("MPC did not return a feasible command window")
            window = result.action_sequence
            state = JointState.from_position(window.position[:, -1, :].clone(), joint_names=mpc.joint_names)
            state.velocity = window.velocity[:, -1, :].clone()
            state.acceleration = window.acceleration[:, -1, :].clone()
        actual = mpc.compute_kinematics(state).tool_poses.as_goal(mpc.tool_frames).position
        print(json.dumps({
            "feedback": "ideal_command_replay", "physical_acceptance": False,
            "gpu": torch.cuda.get_device_name(), "robot": "franka.yml", "iterations": 20,
            "target_offset_m": 0.1, "command_dt_s": result.action_dt,
            "command_window_shape": list(window.position.shape),
            "final_position_error_m": float(torch.linalg.vector_norm(desired - actual)),
            "first_solve_s": times[0], "warm_median_s": statistics.median(times[1:]),
            "last_success_field": result.success.tolist(),
            "last_feasible_field": None if result.feasible is None else result.feasible.tolist(),
        }, indent=2))
    finally:
        mpc.destroy()


if __name__ == "__main__":
    main()
