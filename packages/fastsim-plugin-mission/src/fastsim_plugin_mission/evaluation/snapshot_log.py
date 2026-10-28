"""Portable, lossless Mission evaluation snapshots for same-run replay."""

from __future__ import annotations

import json
from dataclasses import asdict
from types import SimpleNamespace

from .models import AttachmentFact, EvaluationSnapshot, EvidenceStamp, FluidContainmentFact, JointFact, PoseFact


def encode_snapshot(snapshot: EvaluationSnapshot) -> str:
    return json.dumps(
        {
            "evidence": asdict(snapshot.evidence),
            "entities": snapshot.entities,
            "link_owners": snapshot.link_owners,
            "poses": [asdict(value) for value in snapshot.poses],
            "joints": [asdict(value) for value in snapshot.joints],
            "attachments": [asdict(value) for value in snapshot.attachments],
            **({"fluid_containments": [asdict(value) for value in snapshot.fluid_containments]}
               if snapshot.fluid_containments else {}),
            **({"surface_evidence": [asdict(value) for value in snapshot.surface_evidence]}
               if snapshot.surface_evidence else {}),
        },
        ensure_ascii=False,
        separators=(",", ":"),
        allow_nan=False,
    )


def decode_snapshot(line: str) -> EvaluationSnapshot:
    raw = json.loads(line)
    surface_evidence = ()
    if raw.get("surface_evidence"):
        from .place_surface import PlaceSurfaceEvidence, SurfaceStamp

        facts = []
        for item in raw["surface_evidence"]:
            item = dict(item)
            item["stamp"] = SurfaceStamp(**item["stamp"]) if item.get("stamp") is not None else None
            for field in ("object_point_m", "support_point_m"):
                if item.get(field) is not None:
                    item[field] = tuple(item[field])
            item["geometry_id_sha256"] = tuple(tuple(pair) for pair in item.get("geometry_id_sha256", ()))
            facts.append(PlaceSurfaceEvidence(**item))
        surface_evidence = tuple(facts)
    return EvaluationSnapshot(
        EvidenceStamp(**raw["evidence"]),
        tuple(raw["entities"]),
        tuple(tuple(item) for item in raw["link_owners"]),
        tuple(
            PoseFact(
                item["entity_id"],
                item["link_id"],
                item["frame_id"],
                tuple(item["xyz_m"]),
                tuple(item["quat_xyzw"]),
                tuple(item["linear_m_s"]),
            )
            for item in raw["poses"]
        ),
        tuple(JointFact(**item) for item in raw["joints"]),
        tuple(AttachmentFact(**item) for item in raw["attachments"]),
        tuple(FluidContainmentFact(**item) for item in raw.get("fluid_containments", [])),
        surface_evidence,
    )


def encode_catalog(catalog: object) -> str:
    return (
        json.dumps(
            {
                "links": [
                    {"entity_id": item.entity_id, "authored_name": item.authored_name, "link_id": item.link_id}
                    for item in catalog.links
                ],
                "articulations": [
                    {
                        "entity_id": art.entity_id,
                        "joints": [
                            {
                                "authored_name": joint.authored_name,
                                "joint_id": joint.joint_id,
                                "position_unit": joint.position_unit,
                                "joint_type": joint.joint_type,
                                "child_link_id": joint.child_link_id,
                            }
                            for joint in art.joints
                        ],
                    }
                    for art in catalog.articulations
                ],
            },
            ensure_ascii=False,
            indent=2,
        )
        + "\n"
    )


def decode_catalog(content: str) -> SimpleNamespace:
    raw = json.loads(content)
    return SimpleNamespace(
        links=tuple(SimpleNamespace(**item) for item in raw["links"]),
        articulations=tuple(
            SimpleNamespace(
                entity_id=art["entity_id"],
                joints=tuple(SimpleNamespace(**item) for item in art["joints"]),
            )
            for art in raw["articulations"]
        ),
    )
