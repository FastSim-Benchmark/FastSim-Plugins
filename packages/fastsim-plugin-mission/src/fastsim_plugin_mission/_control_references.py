"""Position references actually applied by this Mission control session."""

from collections.abc import Mapping

from fastsim.control import ChunkResult, ControlChunk, TerminalPolicy


class ControlReferences:
    def __init__(self) -> None:
        self._values: dict[tuple[str, int, str, str, str], float] = {}

    def clear(self) -> None:
        self._values.clear()

    def invalidate(self, chunk: ControlChunk) -> None:
        """Forget only axes whose application by this transaction is unproven."""
        for track in chunk.tracks:
            for frame in track.frames:
                for name in frame.axes:
                    self._values.pop((chunk.run_id, chunk.generation, chunk.session_id,
                                      track.resource.entity_id.value, name), None)

    def record(self, chunk: ControlChunk, result: ChunkResult) -> None:
        # An unapplied rejection leaves the preceding drive reference intact.
        if result.applied_frames == 0:
            return
        complete = result.applied_frames == result.planned_frames
        if not complete or chunk.execution.terminal is not TerminalPolicy.HOLD:
            self.invalidate(chunk)
            return
        for track in chunk.tracks:
            frame = track.frames[-1]
            for name, value in zip(frame.axes, frame.values, strict=True):
                key = (chunk.run_id, chunk.generation, chunk.session_id,
                       track.resource.entity_id.value, name)
                self._values[key] = value

    def positions(self, run_id: str, generation: int, session_id: str, entity_id: str) -> dict[str, float]:
        scope = (run_id, generation, session_id, entity_id)
        return {key[-1]: value for key, value in self._values.items() if key[:-1] == scope}

    def forget_positions(
        self, run_id: str, generation: int, session_id: str, entity_id: str, names: tuple[str, ...],
    ) -> None:
        """Invalidate an ambiguous public-client application in its exact scope."""
        for name in names:
            self._values.pop((run_id, generation, session_id, entity_id, name), None)

    def record_completed_positions(
        self, run_id: str, generation: int, session_id: str, entity_id: str, positions: Mapping[str, float],
    ) -> None:
        """Bridge a fully applied physical-joints transaction owned by this plugin.

        The caller must verify terminal convergence before transferring the
        known HOLD references from its public client to its QP session.
        """
        for name, value in positions.items():
            self._values[run_id, generation, session_id, entity_id, name] = value
