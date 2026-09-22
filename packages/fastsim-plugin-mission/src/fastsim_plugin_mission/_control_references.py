"""Position references actually applied by this Mission control session."""

from collections.abc import Mapping

from fastsim.control import ChunkResult, ControlChunk, TerminalPolicy


class ControlReferences:
    def __init__(self) -> None:
        self._values: dict[tuple[str, int, str, str, str], float] = {}

    def clear(self) -> None:
        self._values.clear()

    def record(self, chunk: ControlChunk, result: ChunkResult) -> None:
        # An unapplied rejection leaves the preceding drive reference intact.
        if result.applied_frames == 0:
            return
        complete = result.applied_frames == result.planned_frames
        for track in chunk.tracks:
            frame = track.frames[-1]
            for name, value in zip(frame.axes, frame.values, strict=True):
                key = (chunk.run_id, chunk.generation, chunk.session_id,
                       track.resource.entity_id.value, name)
                if complete and chunk.execution.terminal is TerminalPolicy.HOLD:
                    self._values[key] = value
                else:
                    self._values.pop(key, None)

    def positions(self, run_id: str, generation: int, session_id: str, entity_id: str) -> dict[str, float]:
        scope = (run_id, generation, session_id, entity_id)
        return {key[-1]: value for key, value in self._values.items() if key[:-1] == scope}

    def record_completed_positions(
        self, run_id: str, generation: int, session_id: str, entity_id: str, positions: Mapping[str, float],
    ) -> None:
        """Bridge a fully applied physical-joints transaction owned by this plugin.

        The caller must verify terminal convergence before transferring the
        known HOLD references from its public client to its QP session.
        """
        for name, value in positions.items():
            self._values[run_id, generation, session_id, entity_id, name] = value
