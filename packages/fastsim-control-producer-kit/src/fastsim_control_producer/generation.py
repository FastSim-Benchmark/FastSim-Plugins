"""Generation barriers for discarding stale source work after reset."""

from __future__ import annotations

from dataclasses import dataclass

from fastsim.control import ControlContext


@dataclass(frozen=True, slots=True)
class GenerationToken:
    run_id: str
    generation: int
    observation_id: str
    epoch: int


@dataclass(frozen=True, slots=True)
class GenerationUpdate:
    token: GenerationToken
    changed: bool


class GenerationFence:
    """Track one run generation without retaining snapshots or backend state."""

    __slots__ = ("_epoch", "_generation", "_run_id")

    def __init__(self) -> None:
        self._run_id: str | None = None
        self._generation: int | None = None
        self._epoch = 0

    @property
    def generation(self) -> int | None:
        return self._generation

    def update(self, context: ControlContext) -> GenerationUpdate:
        if not isinstance(context, ControlContext):
            raise TypeError("generation fence requires ControlContext")
        if self._run_id is not None and context.run_id != self._run_id:
            raise RuntimeError("generation fence cannot cross run identity")
        changed = self._generation is not None and context.generation != self._generation
        if self._generation is not None and context.generation < self._generation:
            raise RuntimeError("generation fence rejects generation rollback")
        if self._generation != context.generation:
            self._epoch += 1
        self._run_id = context.run_id
        self._generation = context.generation
        return GenerationUpdate(
            token=GenerationToken(
                run_id=context.run_id,
                generation=context.generation,
                observation_id=context.observation_ref.observation_id,
                epoch=self._epoch,
            ),
            changed=changed,
        )

    def accepts(self, token: GenerationToken) -> bool:
        if not isinstance(token, GenerationToken):
            return False
        return token.run_id == self._run_id and token.generation == self._generation and token.epoch == self._epoch

    def require_current(self, token: GenerationToken) -> None:
        if not self.accepts(token):
            raise RuntimeError("source result belongs to a stale generation")

    def clear(self) -> None:
        self._run_id = None
        self._generation = None
        self._epoch += 1


__all__ = ("GenerationFence", "GenerationToken", "GenerationUpdate")
