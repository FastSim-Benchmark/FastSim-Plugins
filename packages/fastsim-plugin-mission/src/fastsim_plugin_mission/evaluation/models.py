"""Immutable evidence and metric results, independent of a simulator SDK."""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass
from typing import TYPE_CHECKING, Literal, TypeAlias

if TYPE_CHECKING:
    from .place_surface import PlaceSurfaceEvidence

Vector3: TypeAlias = tuple[float, float, float]
Quaternion: TypeAlias = tuple[float, float, float, float]
Validity: TypeAlias = Literal["valid", "unavailable", "invalid"]


@dataclass(frozen=True, slots=True)
class EvidenceStamp:
    run_id: str
    generation: int
    sim_tick: int
    sim_time_s: float
    sequence: int
    world_revision: int
    catalog_revision: int
    catalog_sha256: str
    attachment_revision: int
    captured_monotonic_ns: int

    def __post_init__(self) -> None:
        if type(self.run_id) is not str or not self.run_id.strip():
            raise ValueError("evidence requires a run ID")
        for field, minimum in (
            ("generation", 1),
            ("sim_tick", 0),
            ("sequence", 1),
            ("world_revision", 1),
            ("catalog_revision", 1),
            ("attachment_revision", 1),
            ("captured_monotonic_ns", 0),
        ):
            value = getattr(self, field)
            if type(value) is not int or value < minimum:
                raise ValueError(f"invalid evidence {field}")
        if type(self.sim_time_s) not in (int, float) or not math.isfinite(self.sim_time_s) or self.sim_time_s < 0:
            raise ValueError("evidence sim_time_s must be finite and non-negative")
        if (
            type(self.catalog_sha256) is not str
            or len(self.catalog_sha256) != 64
            or any(character not in "0123456789abcdef" for character in self.catalog_sha256)
        ):
            raise ValueError("evidence requires a SHA-256 catalog digest")


@dataclass(frozen=True, slots=True)
class PoseFact:
    entity_id: str
    link_id: str | None
    frame_id: str
    xyz_m: Vector3
    quat_xyzw: Quaternion
    linear_m_s: Vector3


@dataclass(frozen=True, slots=True)
class JointFact:
    entity_id: str
    joint_id: str
    position: float
    unit: str


@dataclass(frozen=True, slots=True)
class AttachmentFact:
    parent_entity_id: str
    child_entity_id: str
    parent_link_id: str | None = None
    child_link_id: str | None = None


@dataclass(frozen=True, slots=True)
class FluidContainmentFact:
    """A same-stamp geometric count from public particle and cup-pose reads.

    The complete particle buffer stays in native Record evidence. Its digest
    binds this compact derived count without duplicating it in every sidecar.
    Unavailable fluid evidence never fabricates a zero count.
    """

    fluid_entity_id: str
    container_entity_id: str
    geometry_sha256: str
    particle_count: int | None = None
    contained_particles: int | None = None
    positions_sha256: str | None = None
    error: str | None = None

    def __post_init__(self) -> None:
        for name in ("fluid_entity_id", "container_entity_id"):
            if type(getattr(self, name)) is not str or not getattr(self, name):
                raise ValueError("fluid containment requires entity identifiers")
        for name in ("geometry_sha256", "positions_sha256"):
            value = getattr(self, name)
            if value is None and name == "positions_sha256":
                continue
            if (type(value) is not str or len(value) != 64
                    or any(c not in "0123456789abcdef" for c in value)):
                raise ValueError("fluid containment requires SHA256 evidence")
        if self.error is not None:
            if type(self.error) is not str or not self.error:
                raise ValueError("fluid containment error must be explicit")
            if any(v is not None for v in (self.particle_count, self.contained_particles, self.positions_sha256)):
                raise ValueError("unavailable fluid evidence cannot contain a numeric count")
        elif (type(self.particle_count) is not int or self.particle_count <= 0
              or type(self.contained_particles) is not int
              or not 0 <= self.contained_particles <= self.particle_count
              or self.positions_sha256 is None):
            raise ValueError("fluid containment count is incomplete or invalid")


@dataclass(frozen=True, slots=True)
class EvaluationSnapshot:
    """One complete, atomic read; an absent attachment is meaningful only here."""

    evidence: EvidenceStamp
    entities: tuple[str, ...]
    link_owners: tuple[tuple[str, str], ...]
    poses: tuple[PoseFact, ...]
    joints: tuple[JointFact, ...]
    attachments: tuple[AttachmentFact, ...]
    fluid_containments: tuple[FluidContainmentFact, ...] = ()
    surface_evidence: tuple[PlaceSurfaceEvidence, ...] = ()

    def __post_init__(self) -> None:
        if type(self.evidence) is not EvidenceStamp:
            raise ValueError("snapshot requires an exact evidence stamp")
        for name in ("entities", "link_owners", "poses", "joints", "attachments", "fluid_containments", "surface_evidence"):
            if type(getattr(self, name)) is not tuple:
                raise ValueError(f"snapshot {name} must be an immutable tuple")
        if any(type(entity) is not str or not entity.strip() for entity in self.entities):
            raise ValueError("snapshot entity IDs must be non-empty strings")
        if len(set(self.entities)) != len(self.entities):
            raise ValueError("snapshot contains duplicate entities")
        for link in self.link_owners:
            if (
                type(link) is not tuple
                or len(link) != 2
                or type(link[0]) is not str
                or not link[0]
                or link[1] not in self.entities
            ):
                raise ValueError("snapshot link owners must name known entities")
        if len({link for link, _ in self.link_owners}) != len(self.link_owners):
            raise ValueError("snapshot contains duplicate link owners")
        if any(type(pose) is not PoseFact for pose in self.poses):
            raise ValueError("snapshot poses must be exact PoseFact values")
        if any(type(joint) is not JointFact for joint in self.joints):
            raise ValueError("snapshot joints must be exact JointFact values")
        if any(type(attachment) is not AttachmentFact for attachment in self.attachments):
            raise ValueError("snapshot attachments must be exact AttachmentFact values")
        if any(type(value) is not FluidContainmentFact for value in self.fluid_containments):
            raise ValueError("snapshot fluid containments must be exact immutable values")
        if len({(x.fluid_entity_id, x.container_entity_id) for x in self.fluid_containments}) != len(self.fluid_containments):
            raise ValueError("snapshot contains duplicate fluid/container pairs")
        if any(x.container_entity_id not in self.entities for x in self.fluid_containments):
            raise ValueError("snapshot fluid container must be a known physical entity")
        if self.surface_evidence:
            from .place_surface import PlaceSurfaceEvidence

            if any(type(value) is not PlaceSurfaceEvidence for value in self.surface_evidence):
                raise ValueError("snapshot surface evidence must be exact immutable values")
            if len({value.atomic_task_id for value in self.surface_evidence}) != len(self.surface_evidence):
                raise ValueError("snapshot contains duplicate placement surface tasks")
            owners = dict(self.link_owners)
            for value in self.surface_evidence:
                if value.validity != "valid":
                    continue
                if value.object_entity_id not in self.entities or value.support_entity_id not in self.entities:
                    raise ValueError("valid surface evidence must reference known snapshot entities")
                if value.support_link_id is not None and owners.get(value.support_link_id) != value.support_entity_id:
                    raise ValueError("valid surface evidence references an unknown or mismatched support link")
        if len({(pose.entity_id, pose.link_id) for pose in self.poses}) != len(self.poses):
            raise ValueError("snapshot contains duplicate poses")
        if len({(joint.entity_id, joint.joint_id) for joint in self.joints}) != len(self.joints):
            raise ValueError("snapshot contains duplicate joints")
        link_owners = dict(self.link_owners)
        for pose in self.poses:
            if pose.entity_id not in self.entities or (
                pose.link_id is not None and link_owners.get(pose.link_id) != pose.entity_id
            ):
                raise ValueError("snapshot pose references an unknown entity or mismatched link")
        if any(joint.entity_id not in self.entities for joint in self.joints):
            raise ValueError("snapshot joint references an unknown entity")
        for attachment in self.attachments:
            if attachment.parent_entity_id == attachment.child_entity_id:
                raise ValueError("snapshot attachment endpoints must differ")
            for entity_id, link_id in (
                (attachment.parent_entity_id, attachment.parent_link_id),
                (attachment.child_entity_id, attachment.child_link_id),
            ):
                if entity_id not in self.entities or (link_id is not None and link_owners.get(link_id) != entity_id):
                    raise ValueError("snapshot attachment references an unknown entity or mismatched link")


@dataclass(frozen=True, slots=True)
class EvaluationError:
    code: str
    message: str


class EvaluationReadError(RuntimeError):
    """A read failed before a valid atomic snapshot could be materialized."""

    def __init__(self, error: EvaluationError, evidence: EvidenceStamp | None = None) -> None:
        self.error = error
        self.evidence = evidence
        super().__init__(f"{error.code}: {error.message}")


@dataclass(frozen=True, slots=True)
class MetricResult:
    metric_id: str
    value: float | bool | None
    unit: str
    direction: Literal["lower", "boolean"]
    score: float | None
    passed: bool | None
    evidence: EvidenceStamp | None
    validity: Validity
    error: EvaluationError | None = None

    def to_document(self) -> dict[str, object]:
        """Stable, JSON/YAML-safe node outputs without stringifying typed values."""
        return asdict(self)


@dataclass(frozen=True, slots=True)
class EvaluationReport:
    metrics: tuple[MetricResult, ...]
    score: float | None
    passed: bool | None
    evidence: EvidenceStamp | None
    validity: Validity
    error: EvaluationError | None = None

    def to_document(self) -> dict[str, object]:
        result: dict[str, object] = asdict(self)
        result["metrics"] = {metric.metric_id: metric.to_document() for metric in self.metrics}
        return result
