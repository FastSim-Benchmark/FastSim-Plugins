"""Public, read-only SceneQuery adapter; no control or planning session is opened."""

from __future__ import annotations

import math
import time
from collections.abc import Callable

from fastsim.api.scene import SceneQueryError, SceneQueryService, validate_scene_state_against

from fastsim_plugin_mission.evaluation.models import (
    AttachmentFact,
    EvaluationError,
    EvaluationReadError,
    EvaluationSnapshot,
    EvidenceStamp,
    JointFact,
    PoseFact,
)


class SceneQueryEvaluationSource:
    """Read complete catalog/state and fence them to this execution generation.

    Instantiate a new source after an explicit world restore/reset. This source
    remembers only evidence fences, never metric values or attempt results.
    The freshness clock must share the producer's monotonic time domain.
    """

    def __init__(
        self,
        service: SceneQueryService,
        *,
        max_age_s: float = 0.25,
        expected_run_id: str | None = None,
        expected_generation: int | None = None,
        clock_ns: Callable[[], int] = time.monotonic_ns,
    ) -> None:
        if type(max_age_s) not in (int, float) or not math.isfinite(max_age_s) or max_age_s < 0:
            raise ValueError("max_age_s must be finite and non-negative")
        if expected_run_id is not None and (type(expected_run_id) is not str or not expected_run_id.strip()):
            raise ValueError("expected_run_id must be non-empty")
        if expected_generation is not None and (type(expected_generation) is not int or expected_generation < 1):
            raise ValueError("expected_generation must be positive")
        self._service = service
        self._max_age_s = max_age_s
        self._run_id = expected_run_id
        self._generation = expected_generation
        self._clock_ns = clock_ns
        self._previous: EvidenceStamp | None = None

    async def snapshot(self) -> EvaluationSnapshot:
        # Static catalog and committed state may advance between calls. The
        # public validator rejects that race rather than combining publications.
        try:
            catalog = self._service.catalog()
            state = self._service.state()
            validate_scene_state_against(catalog, state)
        except SceneQueryError as error:
            raise EvaluationReadError(EvaluationError("SCENE_QUERY_UNAVAILABLE", str(error))) from error
        except (TypeError, ValueError) as error:
            raise EvaluationReadError(EvaluationError("SCENE_FACTS_INVALID", str(error))) from error
        evidence = EvidenceStamp(
            state.run_id,
            state.generation,
            state.sim_tick,
            state.sim_time_s,
            state.sequence,
            state.world_revision,
            state.catalog_revision,
            state.catalog_content_sha256,
            state.attachment_revision,
            state.captured_monotonic_ns,
        )
        self._validate_evidence(evidence)
        owners = {link.link_id: link.entity_id for link in catalog.links}
        poses = tuple(
            PoseFact(
                item.entity_id,
                None,
                item.pose.frame_id,
                item.pose.xyz_m,
                item.pose.quat_xyzw,
                item.twist.linear_m_s,
            )
            for item in state.entity_states
        ) + tuple(
            PoseFact(
                owners[item.link_id],
                item.link_id,
                item.pose.frame_id,
                item.pose.xyz_m,
                item.pose.quat_xyzw,
                item.twist.linear_m_s,
            )
            for item in state.link_states
        )
        facts = EvaluationSnapshot(
            evidence,
            tuple(entity.entity_id for entity in catalog.entities),
            tuple(owners.items()),
            poses,
            tuple(
                JointFact(item.entity_id, joint_id, position, unit)
                for item in state.articulation_states
                for joint_id, position, unit in zip(item.joint_ids, item.positions, item.position_units, strict=True)
            ),
            tuple(
                AttachmentFact(item.parent_entity_id, item.child_entity_id, item.parent_link_id, item.child_link_id)
                for item in state.attachments
            ),
        )
        self._run_id = evidence.run_id
        self._generation = evidence.generation
        self._previous = evidence
        return facts

    def _validate_evidence(self, evidence: EvidenceStamp) -> None:
        error: EvaluationError | None = None
        if self._run_id is not None and self._run_id != evidence.run_id:
            error = EvaluationError("RUN_CHANGED", "scene read belongs to a different execution")
        elif self._generation is not None and self._generation != evidence.generation:
            error = EvaluationError("GENERATION_CHANGED", "reset/restore requires a new evaluation source")
        previous = self._previous
        if error is None and previous is not None:
            if any(
                getattr(evidence, field) < getattr(previous, field)
                for field in (
                    "sim_tick",
                    "sim_time_s",
                    "sequence",
                    "world_revision",
                    "catalog_revision",
                    "attachment_revision",
                    "captured_monotonic_ns",
                )
            ):
                error = EvaluationError("EVIDENCE_REGRESSION", "scene evidence regressed within this generation")
            elif evidence.sequence == previous.sequence and evidence != previous:
                error = EvaluationError("EVIDENCE_CONFLICT", "one sequence must identify one immutable publication")
        now = self._clock_ns()
        if error is None:
            if type(now) is not int or now < evidence.captured_monotonic_ns:
                error = EvaluationError(
                    "CLOCK_MISMATCH", "cannot establish observation age in the monotonic clock domain"
                )
            elif (now - evidence.captured_monotonic_ns) / 1_000_000_000 > self._max_age_s:
                error = EvaluationError("EVIDENCE_STALE", "scene snapshot exceeds the configured maximum age")
        if error is not None:
            raise EvaluationReadError(error, evidence)


__all__ = ["SceneQueryEvaluationSource"]
