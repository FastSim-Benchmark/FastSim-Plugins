"""Atomic assessment metrics and execution scoring from authoritative evidence.

The domain modules have no simulator dependency. Import the package-root
``evaluation_scene`` or ``evaluation_wait`` module for public FastSim adapters.
"""

from fastsim_plugin_mission.evaluation.config import (
    AggregateSpec,
    EvaluationConfigurationError,
    EvaluationProgram,
    LinearScore,
    MetricSpec,
    PassFailScore,
)
from fastsim_plugin_mission.evaluation.engine import aggregate_report, evaluate_all, evaluate_metric
from fastsim_plugin_mission.evaluation.models import (
    AttachmentFact,
    EvaluationError,
    EvaluationReadError,
    EvaluationReport,
    EvaluationSnapshot,
    EvidenceStamp,
    JointFact,
    MetricResult,
    PoseFact,
)
from fastsim_plugin_mission.evaluation.service import EvaluationService, EvaluationSource

__all__ = [
    "AggregateSpec",
    "AttachmentFact",
    "EvaluationConfigurationError",
    "EvaluationError",
    "EvaluationProgram",
    "EvaluationReadError",
    "EvaluationReport",
    "EvaluationService",
    "EvaluationSnapshot",
    "EvaluationSource",
    "EvidenceStamp",
    "JointFact",
    "LinearScore",
    "MetricResult",
    "MetricSpec",
    "PassFailScore",
    "PoseFact",
    "aggregate_report",
    "evaluate_all",
    "evaluate_metric",
]
