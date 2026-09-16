"""Construct numeric solver doubles for adapter tests without asset IO.

Authored configuration is covered by tests/solver/test_direct_robot_models.py.
These fixtures exercise existing capture/control failures with synthetic models.
"""
from dataclasses import replace
from pathlib import Path
from types import MappingProxyType

from fastsim.plan import freeze
from fastsim.plugins import PluginContractError

from fastsim_plugin_mission.factory import MissionPluginFactory
from fastsim_plugin_mission.robot_configuration import compile_solver_assets
from fastsim_plugin_mission.task.errors import ConfigurationError
from fastsim_plugin_mission.task.solver.configuration import _backend_config
from fastsim_plugin_mission.task.solver.models import TaskSolverBackend, TaskSolverConfiguration, TaskSolverRole
from fastsim_plugin_mission.task.solver.robot_models import NumericMotionProfile, RobotModelDefinition
from fastsim_plugin_mission.trajectory.config import decode_trajectory_profiles


def model_fixture(alias="arm", names=("joint1", "joint2"), tools=("arm",), locks=()):
    names = tuple(dict.fromkeys((*names, *locks)))
    limits = {q: dict.fromkeys(names, value) for q, value in (("velocity", 10.), ("acceleration", 20.), ("jerk", 100.))}
    planar = names[:3] if names[:3] == ("base_x", "base_y", "base_yaw") else ()
    model = RobotModelDefinition(alias, {}, names, tools, "base_link", limits,
                                {n: "m" if n in {"base_x", "base_y"} else "rad" for n in names}, {}, planar)
    return model, NumericMotionProfile(tuple(locks), MappingProxyType({}))


def numeric_configuration(specs):
    backends = []
    for key, spec in specs.items():
        compiled = compile_solver_assets(spec) if "profile" in spec else None
        raw = ({"backend": compiled.backend, "role": compiled.role, "config": compiled.config}
               if compiled is not None else spec)
        backend, role = raw["backend"], TaskSolverRole(raw["role"])
        expected = (
            "navigation" if backend == "fastsim_navigation" else "wholebody" if backend == "wholebody_qp" else "arm"
        )
        if role.value != expected:
            raise ConfigurationError("solver.role", f"{backend} requires role {expected!r}")
        config = _backend_config(backend, raw["config"], "solver.config")
        if backend == "fastsim_navigation":
            alias, names, tools = "mobile_robot", ("base_x", "base_y", "base_yaw"), ("base_link",)
        elif backend == "lula":
            alias, names, tools = (
                "arm",
                tuple((config.robot_description or {}).get("cspace", ("joint1", "joint2"))),
                (config.end_effector_frame,),
            )
        elif backend == "wholebody_qp":
            from fastsim_wholebody_qp import RobotModel
            names = (tuple(RobotModel(Path(config.urdf_path), config.tool_frame).independent)
                     if Path(config.urdf_path).is_file() else ("joint1", "joint2"))
            alias, tools = "arm", (config.tool_frame,)
        else:
            raw_model = config.robot_config
            if hasattr(raw_model, "get"):
                kin = raw_model.get("robot_cfg", raw_model).get("kinematics", {})
                names = tuple(kin.get("cspace", {}).get("joint_names", ("joint1", "joint2")))
                tools = tuple(kin.get("tool_frames", (kin.get("ee_link", "arm"),)))
            else:
                names, tools = ("joint1", "joint2"), ("arm",)
            alias = "arm"
        locks = tuple(
            dict.fromkeys(
                (
                    *getattr(config, "locked_joints", {}),
                    *getattr(config, "physical_hold_positions", {}),
                    *getattr(config, "capture_lock_joints", ()),
                    *getattr(config, "held_joints", ()),
                )
            )
        )
        model, motion = model_fixture(alias, names, tools, locks)
        backends.append(
            TaskSolverBackend(
                key,
                backend,
                role,
                config,
                robot_model=model,
                motion=motion,
                robot_key=None if compiled is None else compiled.robot_key,
                robot_reference_link=None if compiled is None else compiled.robot_reference_link,
                trajectory_limits=None if compiled is None else compiled.trajectory_limits,
            )
        )
    return TaskSolverConfiguration(tuple(backends), ())


class NumericFixtureFactory(MissionPluginFactory):
    def create(self, binding):
        specs = binding.config.get("solvers", {})
        if not specs or "robots" in binding.config:
            return super().create(binding)
        try:
            configuration = numeric_configuration(specs)
        except ConfigurationError as error:
            raise PluginContractError(f"invalid Mission solver configuration: {error}") from error
        plugin = super().create(replace(binding, config=freeze({**dict(binding.config), "solvers": {}})))
        plugin._binding = binding
        plugin._solver_configuration = configuration
        plugin._solver_backends = {s.key: s.backend for s in configuration.solvers}
        limits = {s.key: s.trajectory_limits for s in configuration.solvers if s.trajectory_limits is not None}
        plugin._trajectory_profiles = {**plugin._trajectory_profiles, **decode_trajectory_profiles(limits)}
        return plugin


def numeric_plugin_factory():
    return NumericFixtureFactory()


def bind_solver_model(plugin, key="arm_solver", names=("joint1", "joint2"), locks=(), tools=("arm",)):
    """Install the full synthetic model independently of the control grant under test."""
    existing = next((item for item in plugin._solver_configuration.solvers if item.key == key), None)
    if existing is None:
        existing = numeric_configuration({key: {"backend": "curobo", "role": "arm",
                                               "config": {"robot_config": {"robot_cfg": {}}}}}).solvers[0]
    model, motion = model_fixture("arm", names, tools, locks)
    updated = replace(existing, robot_model=model, motion=motion)
    others = tuple(item for item in plugin._solver_configuration.solvers if item.key != key)
    plugin._solver_configuration = replace(plugin._solver_configuration, solvers=(*others, updated))
    plugin._solver_backends = {item.key: item.backend for item in plugin._solver_configuration.solvers}
    return plugin
