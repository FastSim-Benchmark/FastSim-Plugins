from __future__ import annotations

import copy
import logging
import math
import time
from collections.abc import Callable, Mapping
from hashlib import sha256
from pathlib import Path
from threading import RLock
from typing import Any

from fastsim_plugin_mission.task.unisolver.arm.context import ArmPlanningContext
from fastsim_plugin_mission.task.unisolver.arm.model import (
    ArmSolverModelDescriptor,
    ArmSolverReferenceLink,
)
from fastsim_plugin_mission.task.unisolver.arm.protocols import ArmMpcSession
from fastsim_plugin_mission.task.unisolver.arm.types import (
    ArmMpcStartRequest,
    BatchIkRequest,
    BatchIkResult,
    FkRequest,
    FkResult,
    IkRequest,
    IkResult,
    IkSolution,
    JointPlanRequest,
    JointTrajectory,
    MotionPlanResult,
    PlanStatus,
    PosePlanRequest,
)
from fastsim_plugin_mission.task.unisolver.backends.curobo.bindings import (
    CuroboBindings,
    load_ik_bindings,
    load_model_bindings,
    load_motion_bindings,
    load_mpc_bindings,
)
from fastsim_plugin_mission.task.unisolver.backends.curobo.config import CuroboConfig
from fastsim_plugin_mission.task.unisolver.backends.curobo.robot_config import load_robot_config
from fastsim_plugin_mission.task.unisolver.backends.curobo.world import CuroboWorldMaterializer
from fastsim_plugin_mission.task.unisolver.core.attachments import ArmContextError, ArmContextErrorCode
from fastsim_plugin_mission.task.unisolver.core.capabilities import Capability, SolverDescriptor
from fastsim_plugin_mission.task.unisolver.core.collision_world import (
    CollisionObject,
    CollisionPolicy,
    CollisionWorld,
    LinkPoseUpdate,
    ObjectPoseUpdate,
    WorldUpdateError,
    WorldUpdateErrorCode,
    replace_collision_world,
)
from fastsim_plugin_mission.task.unisolver.core.collision_world import (
    remove_collision_objects as remove_world_objects,
)
from fastsim_plugin_mission.task.unisolver.core.collision_world import (
    update_link_poses as apply_link_pose_updates,
)
from fastsim_plugin_mission.task.unisolver.core.collision_world import (
    update_object_poses as apply_object_pose_updates,
)
from fastsim_plugin_mission.task.unisolver.core.collision_world import (
    upsert_collision_objects as apply_object_upserts,
)
from fastsim_plugin_mission.task.unisolver.core.errors import (
    ConfigurationError,
    FrameMismatchError,
    UnsupportedCapabilityError,
)
from fastsim_plugin_mission.task.unisolver.core.models import (
    JointState,
    Pose,
    RobotRootState,
    RobotStateUpdateError,
    RobotStateUpdateErrorCode,
    Transform,
)
from fastsim_plugin_mission.task.unisolver.core.result import Err, Ok, Result

_LOG = logging.getLogger(__name__)


def _framed_model_value(tag: str, payload: str) -> str:
    return f"{tag}{len(payload)}:{payload}"


def _canonical_model_value(value: object) -> str | None:
    if value is None:
        return "n"
    if type(value) is bool:
        return "b1" if value else "b0"
    if type(value) is int:
        return _framed_model_value("i", str(value))
    if type(value) is float:
        return (
            _framed_model_value("f", value.hex())
            if math.isfinite(value)
            else None
        )
    if isinstance(value, str):
        return _framed_model_value("s", value)
    if isinstance(value, Path):
        return _framed_model_value("p", str(value))
    if isinstance(value, (list, tuple)):
        encoded_items: list[str] = []
        for item in value:
            encoded = _canonical_model_value(item)
            if encoded is None:
                return None
            encoded_items.append(encoded)
        return _framed_model_value("l", "".join(encoded_items))
    if isinstance(value, Mapping):
        keys = tuple(value.keys())
        if any(not isinstance(key, str) for key in keys):
            return None
        encoded_items = []
        for key in sorted(key for key in keys if isinstance(key, str)):
            encoded = _canonical_model_value(value[key])
            if encoded is None:
                return None
            encoded_items.append(_framed_model_value("k", key) + encoded)
        return _framed_model_value("m", "".join(encoded_items))
    return None


def _model_names(value: object, *, allow_empty: bool = False) -> tuple[str, ...] | None:
    if not isinstance(value, (list, tuple)):
        return None
    names: list[str] = []
    for item in value:
        if not isinstance(item, str) or not item or item != item.strip():
            return None
        names.append(item)
    result = tuple(names)
    if (not result and not allow_empty) or len(result) != len(set(result)):
        return None
    return result


def _native_model_payload(model: object) -> Mapping[str, object] | None:
    kinematics = getattr(model, "kinematics_config", None)
    if kinematics is None:
        return None
    limits = getattr(kinematics, "joint_limits", None)
    cspace = getattr(kinematics, "cspace", None)
    lock_state = getattr(kinematics, "lock_jointstate", None)
    return {
        "base_link": getattr(model, "base_link", None),
        "ee_link": getattr(model, "ee_link", None),
        "joint_names": getattr(model, "joint_names", None),
        "link_names": getattr(model, "link_names", None),
        "retract_config": _tolist(getattr(model, "retract_config", None)),
        "fixed_transforms": _tolist(
            getattr(kinematics, "fixed_transforms", None)
        ),
        "link_map": _tolist(getattr(kinematics, "link_map", None)),
        "joint_map": _tolist(getattr(kinematics, "joint_map", None)),
        "joint_map_type": _tolist(getattr(kinematics, "joint_map_type", None)),
        "joint_offset_map": _tolist(
            getattr(kinematics, "joint_offset_map", None)
        ),
        "store_link_map": _tolist(getattr(kinematics, "store_link_map", None)),
        "link_chain_map": _tolist(getattr(kinematics, "link_chain_map", None)),
        "link_spheres": _tolist(getattr(kinematics, "link_spheres", None)),
        "link_sphere_idx_map": _tolist(
            getattr(kinematics, "link_sphere_idx_map", None)
        ),
        "total_spheres": getattr(kinematics, "total_spheres", None),
        "joint_limits": {
            "joint_names": getattr(limits, "joint_names", None),
            "position": _tolist(getattr(limits, "position", None)),
            "velocity": _tolist(getattr(limits, "velocity", None)),
            "acceleration": _tolist(getattr(limits, "acceleration", None)),
            "jerk": _tolist(getattr(limits, "jerk", None)),
            "effort": _tolist(getattr(limits, "effort", None)),
        },
        "cspace": {
            "joint_names": getattr(cspace, "joint_names", None),
            "retract_config": _tolist(getattr(cspace, "retract_config", None)),
            "cspace_distance_weight": _tolist(
                getattr(cspace, "cspace_distance_weight", None)
            ),
            "null_space_weight": _tolist(
                getattr(cspace, "null_space_weight", None)
            ),
        },
        "locked_joint_state": (
            None
            if lock_state is None
            else {
                "joint_names": getattr(lock_state, "joint_names", None),
                "position": _tolist(getattr(lock_state, "position", None)),
            }
        ),
    }


def _native_model_descriptor(
    robot_config: Mapping[str, object],
    model: object,
) -> ArmSolverModelDescriptor | None:
    root_link = getattr(model, "base_link", None)
    joint_names = _model_names(getattr(model, "joint_names", None))
    link_names = _model_names(getattr(model, "link_names", None), allow_empty=True)
    payload = _native_model_payload(model)
    if (
        not isinstance(root_link, str)
        or not root_link
        or root_link != root_link.strip()
        or joint_names is None
        or link_names is None
        or payload is None
    ):
        return None
    canonical = _canonical_model_value(
        {
            "schema": "fastsim_plugin_mission.task-curobo-loaded-model-v1",
            "resolved_robot_config": robot_config,
            "native_model": payload,
            "published_reference_links": (
                {
                    "link_id": root_link,
                    "solver_root_to_link_neutral": {
                        "position": (0.0, 0.0, 0.0),
                        "quaternion_wxyz": (1.0, 0.0, 0.0, 0.0),
                    },
                },
            ),
        }
    )
    if canonical is None:
        return None
    model_sha256 = sha256(canonical.encode("utf-8")).hexdigest()
    return ArmSolverModelDescriptor(
        model_id=f"curobo:{root_link}:{model_sha256[:16]}",
        model_sha256=model_sha256,
        root_link=root_link,
        joint_names=joint_names,
        reference_links=(ArmSolverReferenceLink(root_link, Transform()),),
        multi_robot_isolation=False,
    )


def _load_native_robot_model(
    robot_config: Mapping[str, object],
    bindings: CuroboBindings,
    device: str,
) -> tuple[object | None, object | None]:
    tensor_device_cls = bindings.tensor_device_cls
    robot_config_cls = bindings.robot_config_cls
    robot_model_cls = bindings.robot_model_cls
    from_dict = getattr(robot_config_cls, "from_dict", None)
    if (
        not callable(tensor_device_cls)
        or not callable(from_dict)
        or not callable(robot_model_cls)
    ):
        return None, None
    tensor_args = tensor_device_cls(device=device)
    native_config = from_dict(copy.deepcopy(dict(robot_config)), tensor_args)
    native_kinematics = getattr(native_config, "kinematics", None)
    if native_kinematics is None:
        return native_config, None
    return native_config, robot_model_cls(native_kinematics)


def _tolist(value: Any) -> Any:
    if value is None:
        return None
    if hasattr(value, "detach"):
        value = value.detach()
    if hasattr(value, "cpu"):
        value = value.cpu()
    if hasattr(value, "tolist"):
        return value.tolist()
    return value


def _scalar(value: Any, index: int | None = None) -> Any:
    if value is None:
        return None
    value = _tolist(value)
    while isinstance(value, (list, tuple)):
        if not value:
            return None
        value = value[0 if index is None else index]
        index = None
    if hasattr(value, "item"):
        value = value.item()
    return value


def _vector(value: Any, length: int) -> tuple[float, ...]:
    value = _tolist(value)
    while isinstance(value, list) and len(value) == 1 and isinstance(value[0], list):
        value = value[0]
    result = tuple(float(item) for item in value)
    if len(result) != length:
        raise RuntimeError(f"cuRobo returned vector length {len(result)}, expected {length}")
    return result


def _matrix(value: Any) -> tuple[tuple[float, ...], ...] | None:
    if value is None:
        return None
    value = _tolist(value)
    while (
        isinstance(value, list)
        and len(value) == 1
        and isinstance(value[0], list)
        and value[0]
        and isinstance(value[0][0], list)
    ):
        value = value[0]
    if value and not isinstance(value[0], list):
        value = [value]
    return tuple(tuple(float(item) for item in row) for row in value)


def _successful(result: Any) -> bool:
    success = getattr(result, "success", None)
    if success is None:
        return False
    return _any_truthy(_tolist(success))


def _any_truthy(value: Any) -> bool:
    if isinstance(value, (list, tuple)):
        return any(_any_truthy(item) for item in value)
    if hasattr(value, "item"):
        value = value.item()
    return bool(value)


def _status_from_result(result: Any) -> PlanStatus:
    if _successful(result):
        return PlanStatus.SUCCESS
    text = str(getattr(result, "status", "")).lower()
    return PlanStatus.TIMEOUT if "timeout" in text else PlanStatus.INFEASIBLE


class CuroboBackend:
    """Standalone cuRobo arm solver.

    The backend owns cuRobo and CUDA state only. The caller supplies framed
    robot state, goals and explicit collision-world updates, and remains
    responsible for robot I/O.
    """

    descriptor = SolverDescriptor(
        backend_id="curobo",
        backend_version="0.1",
        capabilities=frozenset(
            {
                Capability.ARM_IK,
                Capability.ARM_FK,
                Capability.ARM_MOTION_PLANNING,
                Capability.ARM_REALTIME_MPC,
                Capability.WORLD_COLLISION_CONTROL,
            }
        ),
        thread_safe=False,
    )
    def __init__(
        self,
        config: CuroboConfig,
        *,
        model_bindings_loader: Callable[[], CuroboBindings] = load_model_bindings,
        motion_bindings_loader: Callable[[], CuroboBindings] = load_motion_bindings,
        ik_bindings_loader: Callable[[], CuroboBindings] = load_ik_bindings,
        mpc_bindings_loader: Callable[[], CuroboBindings] = load_mpc_bindings,
    ) -> None:
        if not isinstance(config, CuroboConfig):
            raise TypeError("config must be a CuroboConfig")
        self.config = config
        self.robot_config = load_robot_config(config)
        self._solver_robot_config: object = self.robot_config
        self._native_robot_model: object | None = None
        if config.publish_model_descriptor is True:
            model_bindings = model_bindings_loader()
            native_config, native_model = _load_native_robot_model(
                self.robot_config,
                model_bindings,
                config.device,
            )
            if native_config is not None and native_model is not None:
                self._solver_robot_config = native_config
                self._native_robot_model = native_model
                model_descriptor = _native_model_descriptor(
                    self.robot_config,
                    native_model,
                )
                if model_descriptor is not None:
                    self._arm_model_descriptor = model_descriptor
                    self.__class__ = _DescribedCuroboBackend
        self._motion_bindings_loader = motion_bindings_loader
        self._ik_bindings_loader = ik_bindings_loader
        self._mpc_bindings_loader = mpc_bindings_loader
        self._motion_bindings: CuroboBindings | None = None
        self._ik_bindings: CuroboBindings | None = None
        self._mpc_bindings: CuroboBindings | None = None
        self._motion: Any | None = None
        self._ik: Any | None = None
        self._mpc: Any | None = None
        self._motion_world_key: tuple[Any, ...] | None = None
        self._ik_world_key: tuple[Any, ...] | None = None
        self._mpc_world_key: tuple[Any, ...] | None = None
        self._source_world: CollisionWorld | None = None
        self._robot_root: RobotRootState | None = None
        self._arm_planning_context: ArmPlanningContext | None = None
        self._closed = False
        self._active_mpc_session: Any | None = None
        self._lock = RLock()

    @property
    def joint_names(self) -> tuple[str, ...]:
        try:
            names = self.robot_config["robot_cfg"]["kinematics"]["cspace"][
                "joint_names"
            ]
        except (KeyError, TypeError) as exc:
            raise ConfigurationError(
                "robot config requires robot_cfg.kinematics.cspace.joint_names"
            ) from exc
        return tuple(str(name) for name in names)

    @property
    def locked_joints(self) -> dict[str, float]:
        values = self.robot_config["robot_cfg"]["kinematics"].get(
            "lock_joints", {}
        )
        return {str(name): float(value) for name, value in values.items()}

    @property
    def plannable_joint_names(self) -> tuple[str, ...]:
        locked = self.locked_joints
        return tuple(name for name in self.joint_names if name not in locked)

    def supports(self, capability: Capability) -> bool:
        return Capability(capability) in self.descriptor.capabilities

    def close(self) -> None:
        with self._lock:
            if self._active_mpc_session is not None:
                self._active_mpc_session.close()
            for solver in (self._mpc, self._motion, self._ik):
                reset = getattr(solver, "reset", None)
                if callable(reset):
                    reset()
            self._mpc = self._motion = self._ik = None
            self._arm_planning_context = None
            self._closed = True

    def __enter__(self) -> CuroboBackend:
        self._assert_open()
        return self

    def __exit__(self, *_args: object) -> None:
        self.close()

    def _assert_open(self) -> None:
        if self._closed:
            raise RuntimeError("cuRobo backend is closed")

    @property
    def collision_world(self) -> CollisionWorld | None:
        """The complete source world most recently accepted explicitly."""

        return self._source_world

    @property
    def robot_root_state(self) -> RobotRootState | None:
        return self._robot_root

    @property
    def arm_planning_context(self) -> ArmPlanningContext | None:
        return self._arm_planning_context

    def apply_arm_planning_context(
        self,
        context: ArmPlanningContext,
    ) -> Result[None, ArmContextError]:
        """Atomically install a complete Task-pushed planning context."""

        if not isinstance(context, ArmPlanningContext):
            return Err(
                ArmContextError(
                    ArmContextErrorCode.INVALID_CONTEXT,
                    "context must be an ArmPlanningContext",
                )
            )
        with self._lock:
            current_context = self._arm_planning_context
            if current_context is not None:
                if context.revision < current_context.revision:
                    return Err(
                        ArmContextError(
                            ArmContextErrorCode.STALE_REVISION,
                            "arm planning context revision regressed from "
                            f"{current_context.revision} to {context.revision}",
                        )
                    )
                if context.revision == current_context.revision:
                    if context == current_context:
                        return Ok(None)
                    return Err(
                        ArmContextError(
                            ArmContextErrorCode.REVISION_CONFLICT,
                            f"arm planning context revision {context.revision} "
                            "has conflicting contents",
                        )
                    )
            if context.attachments.attachments:
                return Err(
                    ArmContextError(
                        ArmContextErrorCode.UNSUPPORTED_ATTACHMENTS,
                        "cuRobo attached-object materialization is not implemented",
                    )
                )
            world_result = replace_collision_world(
                self._source_world,
                context.collision_world,
            )
            match world_result:
                case Err(error):
                    return Err(_arm_context_world_error(error))
                case Ok(world):
                    candidate_world = world
            root_error = _arm_context_root_error(
                self._robot_root,
                context.robot_root,
            )
            if root_error is not None:
                return Err(root_error)
            self._source_world = candidate_world
            self._robot_root = context.robot_root
            self._arm_planning_context = context
            self._invalidate_world_keys()
            return Ok(None)

    def update_collision_world(
        self,
        world: CollisionWorld,
    ) -> Result[None, WorldUpdateError]:
        with self._lock:
            if self._robot_root is not None and world.frame_id != self._robot_root.frame_id:
                return Err(
                    WorldUpdateError(
                        WorldUpdateErrorCode.FRAME_MISMATCH,
                        "collision world and robot root must use the same frame",
                    )
                )
            result = replace_collision_world(self._source_world, world)
            match result:
                case Ok(value):
                    self._source_world = value
                    self._arm_planning_context = None
                    self._invalidate_world_keys()
                    return Ok(None)
                case Err(error):
                    return Err(error)

    def upsert_collision_objects(
        self,
        objects: tuple[CollisionObject, ...],
        *,
        world_revision: int,
    ) -> Result[None, WorldUpdateError]:
        with self._lock:
            if self._source_world is None:
                return Err(_missing_world_error())
            result = apply_object_upserts(
                self._source_world,
                objects,
                world_revision=world_revision,
            )
            return self._accept_world_mutation(result)

    def update_object_poses(
        self,
        updates: tuple[ObjectPoseUpdate, ...],
        *,
        world_revision: int,
    ) -> Result[None, WorldUpdateError]:
        with self._lock:
            if self._source_world is None:
                return Err(_missing_world_error())
            result = apply_object_pose_updates(
                self._source_world,
                updates,
                world_revision=world_revision,
            )
            return self._accept_world_mutation(result)

    def update_link_poses(
        self,
        updates: tuple[LinkPoseUpdate, ...],
        *,
        world_revision: int,
    ) -> Result[None, WorldUpdateError]:
        with self._lock:
            if self._source_world is None:
                return Err(_missing_world_error())
            result = apply_link_pose_updates(
                self._source_world,
                updates,
                world_revision=world_revision,
            )
            return self._accept_world_mutation(result)

    def remove_collision_objects(
        self,
        object_ids: tuple[str, ...],
        *,
        world_revision: int,
    ) -> Result[None, WorldUpdateError]:
        with self._lock:
            if self._source_world is None:
                return Err(_missing_world_error())
            result = remove_world_objects(
                self._source_world,
                object_ids,
                world_revision=world_revision,
            )
            return self._accept_world_mutation(result)

    def update_robot_root(
        self,
        state: RobotRootState,
    ) -> Result[None, RobotStateUpdateError]:
        with self._lock:
            current = self._robot_root
            if current is not None:
                if state.robot_id != current.robot_id or state.frame_id != current.frame_id:
                    return Err(
                        RobotStateUpdateError(
                            RobotStateUpdateErrorCode.ROBOT_MISMATCH
                            if state.robot_id != current.robot_id
                            else RobotStateUpdateErrorCode.FRAME_MISMATCH,
                            "robot root identity or frame changed",
                        )
                    )
                if state.revision < current.revision:
                    return Err(
                        RobotStateUpdateError(
                            RobotStateUpdateErrorCode.STALE_REVISION,
                            f"robot root revision regressed from {current.revision} "
                            f"to {state.revision}",
                        )
                    )
                if state.revision == current.revision and state != current:
                    return Err(
                        RobotStateUpdateError(
                            RobotStateUpdateErrorCode.REVISION_CONFLICT,
                            f"robot root revision {state.revision} has conflicting contents",
                        )
                    )
            if self._source_world is not None and state.frame_id != self._source_world.frame_id:
                return Err(
                    RobotStateUpdateError(
                        RobotStateUpdateErrorCode.FRAME_MISMATCH,
                        "robot root and collision world must use the same frame",
                    )
                )
            self._robot_root = state
            self._arm_planning_context = None
            self._invalidate_world_keys()
            return Ok(None)

    def _accept_world_mutation(
        self,
        result: Result[CollisionWorld, WorldUpdateError],
    ) -> Result[None, WorldUpdateError]:
        match result:
            case Ok(value):
                self._source_world = value
                self._arm_planning_context = None
                self._invalidate_world_keys()
                return Ok(None)
            case Err(error):
                return Err(error)

    def _invalidate_world_keys(self) -> None:
        self._motion_world_key = None
        self._ik_world_key = None
        self._mpc_world_key = None

    @staticmethod
    def _world_key(
        world: CollisionWorld | None,
        robot_root: RobotRootState,
        policy: CollisionPolicy,
    ) -> tuple[Any, ...]:
        return (
            world,
            robot_root.robot_id,
            robot_root.frame_id.value,
            robot_root.revision,
            robot_root.pose.position,
            robot_root.pose.quaternion,
            tuple(sorted(policy.disabled_collision_ids)),
        )

    def _world(
        self,
        bindings: CuroboBindings,
        world: CollisionWorld | None,
        robot_root: RobotRootState,
        policy: CollisionPolicy,
    ) -> Any:
        return CuroboWorldMaterializer(bindings.world_config_cls).materialize(
            world,
            robot_root,
            policy,
            filter_radius=self.config.world_filter_radius,
        )

    def _request_root(
        self,
        state: JointState,
        robot_root: RobotRootState | None,
    ) -> RobotRootState:
        root = robot_root or self._robot_root
        if root is None:
            return RobotRootState.identity(state.robot_id, state.frame_id)
        if root.robot_id != state.robot_id:
            raise ValueError("robot root belongs to another robot")
        if root.frame_id != state.frame_id:
            raise FrameMismatchError("robot root and joint state use different frames")
        return root

    @staticmethod
    def _world_pose_in_robot_frame(
        pose: Pose,
        robot_root: RobotRootState,
    ) -> Transform:
        return pose.relative_to(robot_root.pose)

    @staticmethod
    def _robot_pose_in_world(
        position: tuple[float, ...],
        quaternion: tuple[float, ...],
        robot_root: RobotRootState,
    ) -> Pose:
        return robot_root.pose.compose(
            Transform(
                tuple(position),  # type: ignore[arg-type]
                tuple(quaternion),  # type: ignore[arg-type]
            )
        )

    def _ensure_motion(
        self,
        world: CollisionWorld | None,
        robot_root: RobotRootState,
        policy: CollisionPolicy,
    ) -> tuple[CuroboBindings, Any]:
        self._assert_open()
        if self._motion is None:
            bindings = self._motion_bindings_loader()
            self._motion_bindings = bindings
            native_world = self._world(bindings, world, robot_root, policy)
            tensor_args = self._tensor_args(bindings)
            config_cls = bindings.motion_gen_config_cls
            solver_cls = bindings.motion_gen_cls
            if config_cls is None or solver_cls is None:
                raise ConfigurationError("cuRobo motion bindings are incomplete")
            config = config_cls.load_from_robot_config(
                self._solver_robot_config,
                native_world,
                self_collision_check=True,
                self_collision_opt=True,
                interpolation_dt=self.config.interpolation_dt,
                collision_checker_type=bindings.collision_checker_mesh,
                collision_activation_distance=self.config.collision_activation_distance,
                use_cuda_graph=self.config.use_cuda_graph,
                collision_cache=dict(self.config.collision_cache),
                ik_seed=self.config.seed,
                graph_seed=self.config.seed,
                **({"tensor_args": tensor_args} if tensor_args is not None else {}),
            )
            solver = solver_cls(config)
            self._motion = solver
            if self.config.warmup:
                solver.warmup(
                    warmup_js_trajopt=self.config.warmup_js_trajopt,
                    enable_graph=self.config.warmup_graph,
                )
            self._motion_world_key = self._world_key(world, robot_root, policy)
        else:
            cached_bindings = self._motion_bindings
            if cached_bindings is None:
                raise ConfigurationError("cuRobo motion bindings were lost")
            bindings = cached_bindings
            self._sync_world(
                "motion", bindings, self._motion, world, robot_root, policy
            )
        return bindings, self._motion

    def _ensure_ik(
        self,
        world: CollisionWorld | None,
        robot_root: RobotRootState,
        policy: CollisionPolicy,
    ) -> tuple[CuroboBindings, Any]:
        self._assert_open()
        if self._ik is None:
            bindings = self._ik_bindings_loader()
            self._ik_bindings = bindings
            native_world = self._world(bindings, world, robot_root, policy)
            tensor_args = self._tensor_args(bindings)
            config_cls = bindings.ik_solver_config_cls
            solver_cls = bindings.ik_solver_cls
            if config_cls is None or solver_cls is None:
                raise ConfigurationError("cuRobo IK bindings are incomplete")
            config = config_cls.load_from_robot_config(
                self._solver_robot_config,
                native_world,
                self_collision_check=True,
                self_collision_opt=True,
                collision_checker_type=bindings.collision_checker_mesh,
                collision_activation_distance=self.config.collision_activation_distance,
                use_cuda_graph=False,
                num_seeds=self.config.ik_num_seeds,
                collision_cache=dict(self.config.collision_cache),
                seed=self.config.seed,
                **({"tensor_args": tensor_args} if tensor_args is not None else {}),
            )
            self._ik = solver_cls(config)
            self._ik_world_key = self._world_key(world, robot_root, policy)
        else:
            cached_bindings = self._ik_bindings
            if cached_bindings is None:
                raise ConfigurationError("cuRobo IK bindings were lost")
            bindings = cached_bindings
            self._sync_world("ik", bindings, self._ik, world, robot_root, policy)
        return bindings, self._ik

    def _ensure_mpc(
        self,
        world: CollisionWorld | None,
        robot_root: RobotRootState,
        policy: CollisionPolicy,
    ) -> tuple[CuroboBindings, Any]:
        self._assert_open()
        if self._mpc is None:
            bindings = self._mpc_bindings_loader()
            self._mpc_bindings = bindings
            native_world = self._world(bindings, world, robot_root, policy)
            tensor_args = self._tensor_args(bindings)
            config_cls = bindings.mpc_solver_config_cls
            solver_cls = bindings.mpc_solver_cls
            if config_cls is None or solver_cls is None:
                raise ConfigurationError("cuRobo MPC bindings are incomplete")
            config = config_cls.load_from_robot_config(
                self._solver_robot_config,
                native_world,
                use_mppi=self.config.mpc_use_mppi,
                use_lbfgs=self.config.mpc_use_lbfgs,
                use_cuda_graph=False,
                self_collision_check=True,
                collision_checker_type=bindings.collision_checker_mesh,
                collision_activation_distance=(
                    self.config.mpc_collision_activation_distance
                ),
                step_dt=self.config.interpolation_dt,
                **({"tensor_args": tensor_args} if tensor_args is not None else {}),
            )
            self._mpc = solver_cls(config)
            self._mpc_world_key = self._world_key(world, robot_root, policy)
        else:
            cached_bindings = self._mpc_bindings
            if cached_bindings is None:
                raise ConfigurationError("cuRobo MPC bindings were lost")
            bindings = cached_bindings
            self._sync_world("mpc", bindings, self._mpc, world, robot_root, policy)
        return bindings, self._mpc

    def _tensor_args(self, bindings: CuroboBindings) -> Any | None:
        if bindings.tensor_device_cls is None:
            return None
        return bindings.tensor_device_cls(device=self.config.device)

    def _sync_world(
        self,
        kind: str,
        bindings: CuroboBindings,
        solver: Any,
        world: CollisionWorld | None,
        robot_root: RobotRootState,
        policy: CollisionPolicy,
    ) -> None:
        key_name = f"_{kind}_world_key"
        key = self._world_key(world, robot_root, policy)
        if getattr(self, key_name) == key:
            return
        update = getattr(solver, "update_world", None)
        if not callable(update):
            raise RuntimeError(f"cuRobo {kind} solver cannot update its world")
        clear = getattr(solver, "clear_world_cache", None)
        if not callable(clear):
            checker = getattr(solver, "world_coll_checker", None)
            clear = getattr(checker, "clear_cache", None)
        if callable(clear):
            clear()
        update(self._world(bindings, world, robot_root, policy))
        setattr(self, key_name, key)

    def _joint_state(
        self,
        state: JointState,
        bindings: CuroboBindings,
        *,
        realtime: bool = False,
        expected_names: tuple[str, ...] | None = None,
    ) -> Any:
        torch = bindings.torch
        position = torch.as_tensor(
            state.position, device=self.config.device, dtype=torch.float32
        ).unsqueeze(0)
        if realtime:
            velocity = (
                torch.zeros_like(position)
                if state.velocity is None
                else torch.as_tensor(
                    state.velocity, device=self.config.device, dtype=torch.float32
                ).unsqueeze(0)
            )
            result = bindings.joint_state_cls(
                position=position,
                velocity=velocity,
                acceleration=torch.zeros_like(position),
                jerk=torch.zeros_like(position),
                joint_names=list(state.joint_names),
            )
        else:
            result = bindings.joint_state_cls.from_position(
                position=position,
                joint_names=list(state.joint_names),
            )
        names = expected_names or self.plannable_joint_names
        reorder = getattr(result, "get_ordered_joint_state", None)
        return reorder(list(names)) if callable(reorder) and names else result

    def _pose(
        self,
        goals: tuple[Pose, ...],
        bindings: CuroboBindings,
        robot_root: RobotRootState,
        *,
        goalset: bool,
    ) -> Any:
        torch = bindings.torch
        relative_goals = tuple(
            self._world_pose_in_robot_frame(goal, robot_root) for goal in goals
        )
        if goalset:
            position = torch.as_tensor(
                [goal.position for goal in relative_goals],
                device=self.config.device,
                dtype=torch.float32,
            ).unsqueeze(0)
            quaternion = torch.as_tensor(
                [goal.quaternion for goal in relative_goals],
                device=self.config.device,
                dtype=torch.float32,
            ).unsqueeze(0)
        else:
            position = torch.as_tensor(
                relative_goals[0].position,
                device=self.config.device,
                dtype=torch.float32,
            )
            quaternion = torch.as_tensor(
                relative_goals[0].quaternion,
                device=self.config.device,
                dtype=torch.float32,
            )
        return bindings.pose_cls(position=position, quaternion=quaternion)

    def _batch_pose(
        self,
        goals: tuple[Pose, ...],
        bindings: CuroboBindings,
        robot_root: RobotRootState,
    ) -> Any:
        torch = bindings.torch
        relative_goals = tuple(
            self._world_pose_in_robot_frame(goal, robot_root) for goal in goals
        )
        return bindings.pose_cls(
            position=torch.as_tensor(
                [goal.position for goal in relative_goals],
                device=self.config.device,
                dtype=torch.float32,
            ),
            quaternion=torch.as_tensor(
                [goal.quaternion for goal in relative_goals],
                device=self.config.device,
                dtype=torch.float32,
            ),
        )

    def solve_ik(self, request: IkRequest) -> IkResult:
        with self._lock:
            robot_root = self._request_root(request.current_state, request.robot_root)
            world = self._source_world
            bindings, solver = self._ensure_ik(
                world, robot_root, request.collision_policy
            )
            retract = None
            if request.retract_position is not None:
                retract = bindings.torch.as_tensor(
                    request.retract_position,
                    device=self.config.device,
                    dtype=bindings.torch.float32,
                ).unsqueeze(0)
            started = time.perf_counter()
            result = solver.solve_single(
                goal_pose=self._pose(
                    request.goals,
                    bindings,
                    robot_root,
                    goalset=len(request.goals) > 1,
                ),
                seed_config=None,
                retract_config=retract,
            )
            elapsed = time.perf_counter() - started
            status = _status_from_result(result)
            if status is not PlanStatus.SUCCESS:
                return IkResult(
                    status=status,
                    solve_time_s=elapsed,
                    diagnostics={"backend_status": str(getattr(result, "status", ""))},
                )
            joint_names = tuple(str(name) for name in result.js_solution.joint_names)
            solution = IkSolution(
                joint_names=joint_names,
                position=_vector(result.js_solution.position[0], len(joint_names)),
                position_error=_float_or_none(getattr(result, "position_error", None)),
                rotation_error=_float_or_none(getattr(result, "rotation_error", None)),
                goal_index=_int_or_none(getattr(result, "goalset_index", None)),
            )
            return IkResult(
                status=status,
                solution=solution,
                solve_time_s=_float_or_none(getattr(result, "solve_time", None))
                or elapsed,
            )

    def solve_batch_ik(self, request: BatchIkRequest) -> BatchIkResult:
        with self._lock:
            robot_root = self._request_root(request.current_state, request.robot_root)
            world = self._source_world
            bindings, solver = self._ensure_ik(
                world, robot_root, request.collision_policy
            )
            retract = None
            if request.retract_position is not None:
                retract = bindings.torch.as_tensor(
                    request.retract_position,
                    device=self.config.device,
                    dtype=bindings.torch.float32,
                ).unsqueeze(0).expand(len(request.goals), -1).contiguous()
            result = solver.solve_batch(
                goal_pose=self._batch_pose(request.goals, bindings, robot_root),
                seed_config=None,
                retract_config=retract,
            )
            successes = _tolist(result.success)
            positions = _tolist(result.js_solution.position)
            position_errors = _tolist(getattr(result, "position_error", None))
            rotation_errors = _tolist(getattr(result, "rotation_error", None))
            joint_names = tuple(str(name) for name in result.js_solution.joint_names)
            results = []
            for index in range(len(request.goals)):
                success = _any_truthy(successes[index])
                solution = None
                if success:
                    solution = IkSolution(
                        joint_names=joint_names,
                        position=tuple(float(value) for value in positions[index]),
                        position_error=_indexed_float(position_errors, index),
                        rotation_error=_indexed_float(rotation_errors, index),
                        goal_index=index,
                    )
                results.append(
                    IkResult(
                        status=PlanStatus.SUCCESS if success else PlanStatus.INFEASIBLE,
                        solution=solution,
                        solve_time_s=_float_or_none(getattr(result, "solve_time", None)),
                    )
                )
            return BatchIkResult(tuple(results))

    def solve_fk(self, request: FkRequest) -> FkResult:
        with self._lock:
            robot_root = self._request_root(request.state, request.robot_root)
            bindings, solver = self._ensure_ik(
                self._source_world, robot_root, CollisionPolicy()
            )
            positions = dict(zip(request.state.joint_names, request.state.position, strict=False))
            positions.update(
                {name: value for name, value in self.locked_joints.items() if name not in positions}
            )
            expected = tuple(str(name) for name in solver.joint_names)
            missing = [name for name in expected if name not in positions]
            if missing:
                raise ValueError(f"FK state is missing joints: {missing}")
            tensor = bindings.torch.as_tensor(
                [positions[name] for name in expected],
                device=self.config.device,
                dtype=bindings.torch.float32,
            )
            result = solver.fk(tensor)
            ee = self._robot_pose_in_world(
                _vector(result.ee_position, 3),
                _vector(result.ee_quaternion, 4),
                robot_root,
            )
            link_names = tuple(str(name) for name in getattr(result, "link_names", ()))
            link_positions = _tolist(getattr(result, "links_position", []))
            link_quaternions = _tolist(getattr(result, "links_quaternion", []))
            while (
                link_positions
                and len(link_positions) == 1
                and isinstance(link_positions[0][0], list)
            ):
                link_positions = link_positions[0]
                link_quaternions = link_quaternions[0]
            requested = set(request.link_names)
            links = {
                name: self._robot_pose_in_world(
                    tuple(link_positions[index]),
                    tuple(link_quaternions[index]),
                    robot_root,
                )
                for index, name in enumerate(link_names)
                if not requested or name in requested
            }
            missing_links = sorted(requested - set(links))
            if missing_links:
                raise ValueError(f"cuRobo FK did not return links: {missing_links}")
            return FkResult(end_effector_pose=ee, link_poses=links)

    def plan_to_pose(self, request: PosePlanRequest) -> MotionPlanResult:
        with self._lock:
            robot_root = self._request_root(request.start_state, request.robot_root)
            world = self._source_world
            bindings, solver = self._ensure_motion(
                world, robot_root, request.collision_policy
            )
            expected = tuple(str(name) for name in solver.kinematics.joint_names)
            start = self._joint_state(
                request.start_state, bindings, expected_names=expected
            )
            goalset = len(request.goals) > 1
            goal = self._pose(
                request.goals, bindings, robot_root, goalset=goalset
            )
            options = request.options
            plan_config_cls = bindings.motion_plan_config_cls
            if plan_config_cls is None:
                raise ConfigurationError("cuRobo motion-plan bindings are incomplete")
            plan_config = plan_config_cls(
                max_attempts=options.max_attempts,
                timeout=options.timeout_s,
                enable_graph=options.enable_graph,
                enable_graph_attempt=options.graph_attempt,
                finetune_dt_scale=options.finetune_dt_scale,
                check_start_validity=options.check_start_validity,
            )
            started = time.perf_counter()
            result = (
                solver.plan_goalset(start, goal, plan_config)
                if goalset
                else solver.plan_single(start, goal, plan_config)
            )
            elapsed = time.perf_counter() - started
            return self._motion_result(request.start_state, result, elapsed)

    def plan_to_joints(self, request: JointPlanRequest) -> MotionPlanResult:
        with self._lock:
            robot_root = self._request_root(request.start_state, request.robot_root)
            world = self._source_world
            bindings, solver = self._ensure_motion(
                world, robot_root, request.collision_policy
            )
            expected = tuple(str(name) for name in solver.kinematics.joint_names)
            start = self._joint_state(
                request.start_state, bindings, expected_names=expected
            )
            goal = self._joint_state(
                request.goal_state, bindings, expected_names=expected
            )
            options = request.options
            plan_config_cls = bindings.motion_plan_config_cls
            if plan_config_cls is None:
                raise ConfigurationError("cuRobo motion-plan bindings are incomplete")
            plan_config = plan_config_cls(
                max_attempts=options.max_attempts,
                timeout=options.timeout_s,
                enable_graph=options.enable_graph,
                enable_graph_attempt=options.graph_attempt,
                finetune_dt_scale=options.finetune_dt_scale,
                check_start_validity=options.check_start_validity,
            )
            started = time.perf_counter()
            result = solver.plan_single_js(start, goal, plan_config)
            elapsed = time.perf_counter() - started
            return self._motion_result(request.start_state, result, elapsed)

    def _motion_result(
        self,
        state: JointState,
        result: Any,
        elapsed: float,
    ) -> MotionPlanResult:
        status = _status_from_result(result)
        if status is not PlanStatus.SUCCESS:
            return MotionPlanResult(
                status=status,
                planning_time_s=elapsed,
                diagnostics={
                    "backend_status": str(getattr(result, "status", "")),
                    "attempts": _scalar(getattr(result, "attempts", None)),
                    "debug_info": str(getattr(result, "debug_info", "")),
                },
            )
        trajectory = result.get_interpolated_plan()
        names = tuple(str(name) for name in trajectory.joint_names)
        positions = _matrix(trajectory.position)
        if positions is None:
            raise RuntimeError("cuRobo returned a successful plan without positions")
        typed_trajectory = JointTrajectory(
            frame_id=state.frame_id,
            joint_names=names,
            position=positions,
            velocity=_matrix(getattr(trajectory, "velocity", None)),
            acceleration=_matrix(getattr(trajectory, "acceleration", None)),
            jerk=_matrix(getattr(trajectory, "jerk", None)),
            dt=self.config.interpolation_dt,
        )
        return MotionPlanResult(
            status=status,
            trajectory=typed_trajectory,
            selected_goal_index=_int_or_none(getattr(result, "goalset_index", None)),
            planning_time_s=elapsed,
            position_error=_float_or_none(getattr(result, "position_error", None)),
            rotation_error=_float_or_none(getattr(result, "rotation_error", None)),
            diagnostics={"backend_status": str(getattr(result, "status", ""))},
        )

    def start_arm_mpc(self, request: ArmMpcStartRequest) -> ArmMpcSession:
        from fastsim_plugin_mission.task.unisolver.backends.curobo.mpc import CuroboArmMpcSession

        with self._lock:
            if self._active_mpc_session is not None:
                raise RuntimeError("cuRobo backend already owns an active MPC session")
            robot_root = self._request_root(request.current_state, request.robot_root)
            world = self._source_world
            bindings, solver = self._ensure_mpc(
                world, robot_root, request.collision_policy
            )
            session = CuroboArmMpcSession(self, bindings, solver, request)
            self._active_mpc_session = session
            return session

    def _release_mpc_session(self, session: Any) -> None:
        with self._lock:
            if self._active_mpc_session is session:
                self._active_mpc_session = None

    def require(self, capability: Capability) -> CuroboBackend:
        capability = Capability(capability)
        if capability not in self.descriptor.capabilities:
            raise UnsupportedCapabilityError(
                f"cuRobo backend does not implement {capability.value}"
            )
        return self


class _DescribedCuroboBackend(CuroboBackend):
    """A cuRobo instance whose native model attestation completed."""

    @property
    def arm_model_descriptor(self) -> ArmSolverModelDescriptor:
        return self._arm_model_descriptor


def _missing_world_error() -> WorldUpdateError:
    return WorldUpdateError(
        WorldUpdateErrorCode.WORLD_NOT_INITIALIZED,
        "update_collision_world() must be called before incremental updates",
    )


def _arm_context_world_error(error: WorldUpdateError) -> ArmContextError:
    code = (
        ArmContextErrorCode.STALE_REVISION
        if error.code is WorldUpdateErrorCode.STALE_REVISION
        else ArmContextErrorCode.REVISION_CONFLICT
        if error.code is WorldUpdateErrorCode.REVISION_CONFLICT
        else ArmContextErrorCode.FRAME_MISMATCH
        if error.code is WorldUpdateErrorCode.FRAME_MISMATCH
        else ArmContextErrorCode.INVALID_CONTEXT
    )
    return ArmContextError(code, error.message)


def _arm_context_root_error(
    current: RobotRootState | None,
    candidate: RobotRootState,
) -> ArmContextError | None:
    if current is None:
        return None
    if candidate.robot_id != current.robot_id:
        return ArmContextError(
            ArmContextErrorCode.ROBOT_MISMATCH,
            "arm planning context robot identity changed",
        )
    if candidate.frame_id != current.frame_id:
        return ArmContextError(
            ArmContextErrorCode.FRAME_MISMATCH,
            "arm planning context frame changed",
        )
    if candidate.revision < current.revision:
        return ArmContextError(
            ArmContextErrorCode.STALE_REVISION,
            f"robot root revision regressed from {current.revision} "
            f"to {candidate.revision}",
        )
    if candidate.revision == current.revision and candidate != current:
        return ArmContextError(
            ArmContextErrorCode.REVISION_CONFLICT,
            f"robot root revision {candidate.revision} has conflicting contents",
        )
    return None


def _float_or_none(value: Any) -> float | None:
    value = _scalar(value)
    try:
        return None if value is None else float(value)
    except (TypeError, ValueError):
        return None


def _int_or_none(value: Any) -> int | None:
    value = _scalar(value)
    try:
        return None if value is None else int(value)
    except (TypeError, ValueError):
        return None


def _indexed_float(values: Any, index: int) -> float | None:
    if values is None:
        return None
    value = values[index]
    while isinstance(value, (list, tuple)):
        if not value:
            return None
        value = value[0]
    try:
        return float(value)
    except (TypeError, ValueError):
        return None
