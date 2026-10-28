"""Join public collision-surface evidence to the exact scoring snapshot."""

import time
from dataclasses import replace

from .place_surface import PlaceSurfaceEvidence, PlaceSurfaceReader
from .placement_policy import requires_surface


class PlaceSurfaceSnapshotSource:
    """Keep missing, stale or unsupported geometry explicit and recoverable.

    This adapter never prepares assets, accesses a backend, or advances physics.
    The base source and the native public services must describe the same cut.
    """

    def __init__(self, base, scene, frames, geometry, atoms, *, run_id, plan_digest):
        self.base, self.scene, self.frames = base, scene, frames
        self.atoms = tuple(a for a in atoms if requires_surface(a))
        self.reader = PlaceSurfaceReader(geometry if frames is not None else None, self.atoms,
                                        expected_run_id=run_id, expected_plan_digest=plan_digest)
        self.prepare_error = None
        self.prepare_retry_at = None
        self.previous_stamp = None
        self.previous_facts = ()
        self.support_link_ids = {}
        scope = set()
        for atom in self.atoms:
            rule = atom.get("support_surface") or {}
            support = rule.get("support_entity_id", rule.get("entity_id"))
            if support:
                scope.update((atom["object_entity_id"], support))
                if atom.get("goal_reference_entity_id"):
                    scope.add(atom["goal_reference_entity_id"])
        self.entity_scope = tuple(sorted(scope))

    @staticmethod
    def _same_physical_cut(first, second):
        fields = ("run_id", "generation", "sim_tick", "sim_time_s", "sequence", "world_revision",
                  "catalog_revision", "attachment_revision", "captured_monotonic_ns")
        return all(getattr(first, key) == getattr(second, key) for key in fields)

    @staticmethod
    def _scoped_poses_match(snapshot, catalog, state):
        # Scoped public catalogs have their own SHA; compare the actual physical
        # values against the full scoring snapshot as well as its immutable cut.
        facts = {(p.entity_id, p.link_id): p for p in snapshot.poses}
        owners = {link.link_id: link.entity_id for link in catalog.links}
        values = [(item.entity_id, None, item) for item in state.entity_states]
        values += [(owners[item.link_id], item.link_id, item) for item in state.link_states]
        for entity, link, item in values:
            fact = facts.get((entity, link))
            if (fact is None or fact.frame_id != item.pose.frame_id or fact.xyz_m != item.pose.xyz_m
                    or fact.quat_xyzw != item.pose.quat_xyzw or fact.linear_m_s != item.twist.linear_m_s):
                return False
        return True

    async def prepare(self):
        if not self.atoms:
            return
        try:
            catalog = self.scene.catalog()
            for atom in self.atoms:
                rule = atom.get("support_surface") or {}
                support = rule.get("support_entity_id", rule.get("entity_id"))
                link = rule.get("support_link_id", rule.get("link_id"))
                matches = [item.link_id for item in catalog.links
                           if item.entity_id == support and link in (item.link_id, item.authored_name)] if link else []
                if len(matches) == 1:
                    self.support_link_ids[atom["id"]] = matches[0]
            await self.reader.prepare()
            self.prepare_error = None
            self.prepare_retry_at = None
        except Exception as error:
            # A model can still run and its other atoms can still be scored.
            # An unavailable placement surface is never replaced by root distance.
            self.prepare_error = "surface_geometry_prepare_unavailable:" + type(error).__name__
            # Retry transient service availability, at most once per second.
            # Invalid identities/types/hashes remain fail-closed for this Run.
            self.prepare_retry_at = (time.monotonic() + 1.
                                     if isinstance(error, (RuntimeError, OSError)) else None)

    def _unavailable(self, reason):
        return tuple(PlaceSurfaceEvidence(
            atomic_task_id=a["id"], object_entity_id=a["object_entity_id"],
            support_entity_id=(a.get("support_surface") or {}).get("support_entity_id"),
            support_link_id=self.support_link_ids.get(a["id"], (a.get("support_surface") or {}).get("support_link_id")),
            threshold_m=(a.get("support_surface") or {}).get("threshold_m", .005),
            binding_source=(a.get("support_surface") or {}).get("binding_source"), reason=reason,
        ) for a in self.atoms)

    async def snapshot(self):
        if not self.atoms:
            return await self.base.snapshot()
        if self.prepare_retry_at is not None and time.monotonic() >= self.prepare_retry_at:
            await self.prepare()
        snapshot = await self.base.snapshot()
        if snapshot.evidence == self.previous_stamp and self.previous_facts:
            # Inference pauses can return the same immutable physical cut many
            # times. Reuse only verified facts for that exact cut, never an
            # unavailable read that might recover on a later poll.
            return replace(snapshot, surface_evidence=self.previous_facts)
        if self.prepare_error:
            facts = self._unavailable(self.prepare_error)
        elif self.frames is None:
            facts = self._unavailable("public_geometry_or_frame_service_unavailable")
        else:
            try:
                catalog, state = self.scene.catalog(), self.scene.state()
                cut = snapshot.evidence
                fields = ("run_id", "generation", "sim_tick", "sim_time_s", "sequence", "world_revision",
                          "catalog_revision", "attachment_revision")
                if (any(getattr(cut, key) != getattr(state, key) for key in fields)
                        or cut.captured_monotonic_ns != state.captured_monotonic_ns
                        or cut.catalog_sha256 != state.catalog_content_sha256):
                    facts = self._unavailable("surface_and_score_snapshot_mismatch")
                else:
                    from fastsim.api.frames import FrameKind, FrameQuery
                    from fastsim.api.scene import SceneQuery
                    from fastsim.api.geometry import GeometryQuery

                    # The public validator explicitly supports world/base/link
                    # projections directly from committed SceneState. Excluding
                    # unrelated robot frames avoids a synchronous lookup for
                    # every robot joint/EE/sensor on every scoring sample.
                    compact_frames = (self.frames.catalog(FrameQuery(entity_ids=self.entity_scope))
                                      if self.entity_scope else None)
                    if (compact_frames is not None and all(f.kind in (FrameKind.WORLD, FrameKind.BASE, FrameKind.LINK)
                                                           for f in compact_frames.frames)):
                        query = SceneQuery(entity_ids=self.entity_scope)
                        compact_catalog, compact_state = self.scene.catalog(query), self.scene.state(query)
                        if (tuple(e.entity_id for e in compact_catalog.entities) != self.entity_scope
                                or not self._same_physical_cut(state, compact_state)
                                or not self._scoped_poses_match(snapshot, compact_catalog, compact_state)):
                            return replace(snapshot, surface_evidence=self._unavailable("surface_scoped_score_snapshot_mismatch"))
                        facts = self.reader.read(compact_catalog, compact_state, compact_frames,
                                                 geometry_query=GeometryQuery(entity_ids=self.entity_scope))
                        if facts and all(f.validity == "valid" for f in facts):
                            self.previous_stamp, self.previous_facts = snapshot.evidence, facts
                        return replace(snapshot, surface_evidence=facts)

                    # Articulated/named-frame supports retain the original full
                    # closure and strictly stamped public lookup path.
                    frame_catalog = self.frames.catalog()
                    worlds = [f.frame_id for f in frame_catalog.frames if f.kind is FrameKind.WORLD]
                    if len(worlds) != 1:
                        return replace(snapshot, surface_evidence=self._unavailable("surface_world_frame_unavailable"))
                    # Geometry projection must also close EE, tool, joint and
                    # sensor frames; root/link-only test scenes are insufficient.
                    frame_transforms = tuple(self.frames.lookup(
                        worlds[0], f.frame_id, generation=state.generation,
                    ) for f in frame_catalog.frames)
                    facts = self.reader.read(catalog, state, frame_catalog, frame_transforms)
                    if any(f.validity == "valid" and (
                            f.stamp is None or any(getattr(f.stamp, key) != getattr(cut, key) for key in fields)
                    ) for f in facts):
                        facts = self._unavailable("surface_and_score_snapshot_mismatch")
            except Exception as error:
                facts = self._unavailable("surface_geometry_read_unavailable:" + type(error).__name__)
        if facts and all(f.validity == "valid" for f in facts):
            self.previous_stamp, self.previous_facts = snapshot.evidence, facts
        return replace(snapshot, surface_evidence=facts)

    def close(self):
        close = getattr(self.base, "close", None)
        if callable(close):
            close()


__all__ = ["PlaceSurfaceSnapshotSource"]
