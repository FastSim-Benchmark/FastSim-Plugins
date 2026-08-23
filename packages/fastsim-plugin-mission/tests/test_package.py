from pathlib import Path

import scenario
import ruletask
from scenario import (
    CompileStorage,
    ControlChunk,
    GeometryAttachment,
    GeometryPlanningSnapshot,
    GeometrySnapshotRequest,
    ScenarioMotionIntent,
    ScenarioPrepareStorage,
    ScenarioRuntimeStore,
    ServiceBackedRuntimeStore,
    project_navigation_footprint,
)
from scenario.compat import (
    CONTRACT_ORIGIN,
    PlannerClient as CompatPlannerClient,
    PluginCompileContext as CompatPluginCompileContext,
    PluginPrepareContext as CompatPluginPrepareContext,
    PoseResolverClient as CompatPoseResolverClient,
    ScenarioReadContext as CompatScenarioReadContext,
    WIRE_COMPATIBLE,
)
from ruletask import (
    ActionType,
    CarrierMode,
    MotionHandle,
    PoseMotion,
    PoseResolutionRequest,
    PhysicalRobotModel,
    PhysicalRobotSnapshot,
    PhysicalTrajectoryProvenance,
    PhysicalTrajectoryProvenanceError,
    PhysicalTrajectoryProvenanceErrorCode,
    ProjectionDefinition,
    ProjectedMotionAdmissionError,
    ProjectedMotionAdmissionErrorCode,
    ProjectedMotionAdmissionPort,
    SimulatorPort,
    SnapshotHandle,
    SolverPort,
    TaskCodec,
    TaskExecution,
    TaskExecutionEngine,
    TaskExecutionHost,
    TaskPhysicalPlanningSnapshotProvider,
    TaskProjectionBinding,
    TaskProjectionSafetyAttestation,
    TaskProjectionSafetyEvidenceError,
    TaskProjectionSafetyEvidenceErrorCode,
    TaskProjectionSafetyEvidenceProvider,
    TaskProjectionSafetyEvidenceRequest,
    TaskSolverModelDescriptor,
    TaskSolverReferenceLink,
    validate_physical_trajectory_provenance,
    Err,
    Ok,
    __version__,
)
from ruletask.unisolver import (
    ArmSolverModelDescriptor,
    ArmSolverModelDescriptorProvider,
    ArmSolverReferenceLink,
)


def test_package_imports() -> None:
    assert __version__ == "0.1.0"
    assert ActionType.PICK.value == "pick"
    assert ruletask.__name__ == "ruletask"
    assert PoseMotion.__module__ == "ruletask.motions.models"
    assert TaskCodec.__module__ == "ruletask.config.codec"
    assert TaskExecution.__module__ == "ruletask.runtime.execution"
    assert TaskExecutionEngine.__module__ == "ruletask.runtime.engine"
    assert TaskExecutionHost.__module__ == "ruletask.runtime.host"
    assert SolverPort.__module__ == "ruletask.ports.solver"
    assert SimulatorPort.__module__ == "ruletask.ports.simulator"
    assert MotionHandle.__module__ == "ruletask.ports.models"
    assert PoseResolutionRequest.__module__ == "ruletask.ports.models"
    assert SnapshotHandle.__module__ == "ruletask.ports.models"
    assert PhysicalRobotModel.__module__ == "ruletask.ports.kinematics"
    assert PhysicalRobotSnapshot.__module__ == "ruletask.ports.kinematics"
    assert PhysicalTrajectoryProvenance.__module__ == "ruletask.ports.models"
    assert PhysicalTrajectoryProvenanceError.__module__ == "ruletask.ports.models"
    assert (
        PhysicalTrajectoryProvenanceErrorCode.__module__
        == "ruletask.ports.models"
    )
    assert validate_physical_trajectory_provenance.__module__ == "ruletask.ports.models"
    assert ProjectionDefinition.__module__ == "ruletask.solver.projection"
    assert ProjectedMotionAdmissionPort.__module__ == "ruletask.ports.simulator"
    assert ProjectedMotionAdmissionError.__module__ == "ruletask.ports.simulator"
    assert (
        ProjectedMotionAdmissionErrorCode.__module__
        == "ruletask.ports.simulator"
    )
    assert CarrierMode.FROZEN.value == "frozen"
    assert TaskProjectionBinding.__module__ == "ruletask.solver.models"
    assert TaskProjectionSafetyAttestation.__module__ == "ruletask.solver.models"
    assert TaskProjectionSafetyEvidenceError.__module__ == "ruletask.solver.models"
    assert (
        TaskProjectionSafetyEvidenceErrorCode.__module__
        == "ruletask.solver.models"
    )
    assert TaskProjectionSafetyEvidenceProvider.__module__ == "ruletask.solver.models"
    assert TaskProjectionSafetyEvidenceRequest.__module__ == "ruletask.solver.models"
    assert TaskSolverModelDescriptor.__module__ == "ruletask.solver.models"
    assert TaskSolverReferenceLink.__module__ == "ruletask.solver.models"
    assert (
        TaskPhysicalPlanningSnapshotProvider.__module__
        == "ruletask.solver.models"
    )
    assert Ok(1).value == 1
    assert Err("failure").error == "failure"
    assert not hasattr(ruletask, "UniSolverSession")
    assert len(ruletask.__all__) == len(set(ruletask.__all__))
    assert len(scenario.__all__) == len(set(scenario.__all__))
    assert scenario.PLUGIN_ID == "plugin://fastsim/mission"
    assert GeometrySnapshotRequest.__module__ == "scenario.geometry"
    assert GeometryPlanningSnapshot.__module__ == "scenario.geometry"
    assert GeometryAttachment.__module__ == "scenario.geometry"
    assert project_navigation_footprint.__module__ == "scenario.footprint"
    assert ScenarioMotionIntent.__module__ == "scenario.control"
    assert ControlChunk is ScenarioMotionIntent
    assert ScenarioRuntimeStore.__module__ == "scenario.runtime_store"
    assert ScenarioPrepareStorage.__module__ == "scenario.plugin"
    assert ServiceBackedRuntimeStore.__module__ == "scenario.runtime_store"
    assert CompileStorage.__module__ == "scenario.context"
    assert CONTRACT_ORIGIN == "scenario-internal/0.1"
    assert WIRE_COMPATIBLE is False
    assert CompatPlannerClient is scenario.PlannerClient
    assert CompatPoseResolverClient is scenario.PoseResolverClient
    assert CompatScenarioReadContext is scenario.ScenarioReadContext
    assert CompatPluginCompileContext is scenario.PluginCompileContext
    assert CompatPluginPrepareContext is scenario.PluginPrepareContext


def test_unisolver_is_nested_under_ruletask() -> None:
    project_root = Path(__file__).resolve().parents[1]

    assert not (project_root / "task_execution").exists()
    assert not (project_root / "agent").exists()
    assert not (project_root / "unisolver").exists()
    assert (project_root / "ruletask").is_dir()
    assert (project_root / "ruletask" / "unisolver").is_dir()
    assert ArmSolverModelDescriptor.__module__ == "ruletask.unisolver.arm.model"
    assert (
        ArmSolverModelDescriptorProvider.__module__
        == "ruletask.unisolver.arm.model"
    )
    assert ArmSolverReferenceLink.__module__ == "ruletask.unisolver.arm.model"
