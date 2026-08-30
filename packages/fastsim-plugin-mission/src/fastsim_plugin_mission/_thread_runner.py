"""Mission-private blocking-call runner independent of asyncio's executor."""

from __future__ import annotations

import asyncio
from collections.abc import Callable
from concurrent.futures import ThreadPoolExecutor
from typing import TypeVar

_T = TypeVar("_T")

_THREAD_COMPLETION_REACTOR_PULSE_S = 0.01


async def run_one_shot_thread(
    thread_name_prefix: str,
    function: Callable[..., _T],
    *args: object,
) -> _T:
    """Run one blocking call without relying on a cross-thread loop wakeup.

    Callers retain and shield the coroutine task while applying their own
    cancellation and cleanup contracts.  The concurrent future is polled from
    the event-loop thread because some supported simulator runtimes can lose
    the default executor's cross-thread selector wakeup.  Owning the executor
    also keeps ``asyncio.run()`` from repeating that lost wakeup while shutting
    down the loop's default executor.
    """

    executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix=thread_name_prefix)
    try:
        future = executor.submit(function, *args)
        while not future.done():
            await asyncio.sleep(_THREAD_COMPLETION_REACTOR_PULSE_S)
        return future.result()
    finally:
        # Shielding callers only release this task after the future is terminal,
        # so normal completion and cancellation-drain cleanup cannot leak a worker.
        executor.shutdown(wait=True)


__all__ = ["run_one_shot_thread"]
