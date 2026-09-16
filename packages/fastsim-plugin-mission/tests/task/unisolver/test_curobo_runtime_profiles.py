"""Native profile switching, including output projection and captured holds."""

import copy
import os
from dataclasses import replace
from pathlib import Path

import pytest
import yaml

from fastsim_plugin_mission.task.unisolver.arm import BatchIkRequest, FkRequest, IkRequest, JointPlanRequest, PlanStatus
from fastsim_plugin_mission.task.unisolver.backends.curobo import CuroboBackend, CuroboConfig
from fastsim_plugin_mission.task.unisolver.core import FrameId, JointState
from fastsim_plugin_mission.task.unisolver.core.errors import ConfigurationError


@pytest.mark.skipif(not os.environ.get("FASTSIM_RUN_CUROBO_RUNTIME_PROFILES"), reason="requires native cuRobo and CUDA")
def test_native_runtime_profiles_keep_one_planner_and_project_hard_locks():
    from curobo.content import get_assets_path, get_robot_configs_path

    robot = yaml.safe_load((Path(get_robot_configs_path()) / "franka.yml").read_text())
    model = robot["robot_cfg"]["kinematics"]
    model["urdf_path"] = str(Path(get_assets_path()) / model["urdf_path"])
    cspace = model["cspace"]
    original_names = cspace["joint_names"]
    indices = [index for index, name in enumerate(original_names) if name not in model.get("lock_joints", {})]
    for key, value in cspace.items():
        if isinstance(value, list) and len(value) == len(original_names):
            cspace[key] = [value[index] for index in indices]
    names = tuple(cspace["joint_names"])
    cspace["max_acceleration"] = [5.0] * len(names)
    cspace["max_jerk"] = [50.0] * len(names)
    cspace["null_space_weight"] = cspace["cspace_distance_weight"] = [1.0] * len(names)
    full = CuroboConfig(robot, joint_velocity_limits={name: 0.5 for name in names},
                        use_cuda_graph=True, publish_model_descriptor=True, collision_cache={"obb": 8, "mesh": 8})
    subset_robot = copy.deepcopy(robot)
    subset = subset_robot["robot_cfg"]["kinematics"]
    subset.setdefault("lock_joints", {})[names[0]] = 0.0
    for key, value in subset["cspace"].items():
        if isinstance(value, list) and len(value) == len(names):
            subset["cspace"][key] = value[1:]
    arm = replace(full, robot_config=subset_robot, joint_velocity_limits={name: 0.25 for name in names[1:]})
    backend = CuroboBackend.from_profiles((full, arm))
    try:
        backend.prepare()
        planner = backend._motion
        objects = planner, planner.ik_solver, planner.trajopt_solver, planner.graph_planner
        for profile in (arm, full, arm):
            backend.activate_profile(profile)
            active = profile.robot_config["robot_cfg"]["kinematics"]["cspace"]
            stale = JointState("franka", FrameId.world(), backend.joint_names,
                               tuple(active.get("default_joint_position", active.get("retract_config"))))
            with pytest.raises(ConfigurationError, match="captured locks must be bound"):
                backend.solve_fk(FkRequest(stale))
            locks = dict(backend.locked_joint_positions)
            if names[0] in locks:
                locks[names[0]] = 0.2
            backend.apply_locked_joint_positions(tuple(sorted(locks.items())))
            config = profile.robot_config["robot_cfg"]["kinematics"]["cspace"]
            start = JointState("franka", FrameId.world(), backend.joint_names,
                               tuple(config.get("default_joint_position", config.get("retract_config"))))
            goal_position = list(start.position)
            goal_position[start.joint_names.index(names[1])] += 0.1
            goal = replace(start, position=tuple(goal_position))
            result = backend.plan_to_joints(JointPlanRequest(start, goal))
            if result.status is not PlanStatus.SUCCESS:
                pytest.fail(str(dict(result.diagnostics)))
            assert result.status is PlanStatus.SUCCESS, dict(result.diagnostics)
            assert result.trajectory.joint_names == start.joint_names
            pose = backend.solve_fk(FkRequest(start)).end_effector_pose
            ik = backend.solve_ik(IkRequest((pose,), start))
            assert ik.status is PlanStatus.SUCCESS, ik
            assert ik.solution.joint_names == start.joint_names
            batch = backend.solve_batch_ik(BatchIkRequest((pose, pose), start))
            assert all(item.status is PlanStatus.SUCCESS for item in batch.results)
            assert [item.solution.goal_index for item in batch.results] == [0, 1]
            assert objects == (backend._motion, planner.ik_solver, planner.trajopt_solver, planner.graph_planner)
            assert backend._ik is None
    finally:
        backend.close()
