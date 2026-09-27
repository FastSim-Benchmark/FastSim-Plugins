"""Recorded execution intervals, never inferred from a held target or velocity."""

from bisect import bisect_right
from collections.abc import Mapping

from .errors import ReplayInputError
from .offline import ReplayReader


def load_control_intervals(reader: ReplayReader) -> dict[int, tuple[tuple[int, int], ...]]:
    """Read only authored/result streams on the selected terminal branch.

    Result ticks bound actual chunk execution, including controller convergence.
    Queueing, planning and post-result target holding are not active control.
    """
    source_data = getattr(reader, "manifest", {}).get("source_data", {})
    if source_data.get("timeline") == "compact":
        raise ReplayInputError("compact source retains original control payload clocks; replay it with render.control_only=false")
    streams = {stream.stream_id for stream in reader.streams}
    if not {"control.authored", "control.results"} <= streams:
        raise ReplayInputError("render.control_only requires control.authored and control.results")
    authored = set()
    for record in reader.iter_records("control.authored"):
        payload = record.decoded
        if not isinstance(payload, Mapping):
            raise ReplayInputError("control.authored has no control identity")
        authored.add(_key(record.ref.generation, payload))
    intervals: dict[int, list[tuple[int, int]]] = {}
    seen = set()
    for record in reader.iter_records("control.results"):
        payload = record.decoded
        if not isinstance(payload, Mapping):
            raise ReplayInputError("control.results has no result mapping")
        key = _key(record.ref.generation, payload)
        if key in seen:
            raise ReplayInputError("control.results repeats a chunk identity")
        seen.add(key)
        start, end, applied = (payload.get(field) for field in ("started_tick", "finished_tick", "applied_frames"))
        if start is None:
            continue  # A rejected/queued-cancelled chunk never executed.
        if type(start) is not int or type(end) is not int or not 0 <= start <= end:
            raise ReplayInputError("control.results has invalid execution ticks")
        if type(applied) is not int or applied < 0:
            raise ReplayInputError("control.results has invalid applied_frames")
        if key not in authored:
            raise ReplayInputError("control result has no matching authored chunk on this branch")
        if applied:
            intervals.setdefault(record.ref.generation, []).append((start, end))
    if authored - seen:
        raise ReplayInputError("render.control_only requires a terminal result for each authored chunk")
    merged = {}
    for generation, spans in intervals.items():
        result: list[tuple[int, int]] = []
        for start, end in sorted(spans):
            if result and start <= result[-1][1] + 1:
                result[-1] = (result[-1][0], max(end, result[-1][1]))
            else:
                result.append((start, end))
        merged[generation] = tuple(result)
    if not merged:
        raise ReplayInputError("render.control_only found no executed control intervals")
    return merged


def contains_tick(intervals: dict[int, tuple[tuple[int, int], ...]], generation: int, tick: int) -> bool:
    spans = intervals.get(generation, ())
    position = bisect_right(spans, (tick, float("inf"))) - 1
    return position >= 0 and tick <= spans[position][1]


def _key(generation: int, payload: Mapping) -> tuple[int, str, str]:
    session, chunk = payload.get("session_id"), payload.get("chunk_id")
    if type(session) is not str or not session or type(chunk) is not str or not chunk:
        raise ReplayInputError("control record has invalid session/chunk identity")
    return generation, session, chunk
