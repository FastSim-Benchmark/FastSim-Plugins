from __future__ import annotations

import asyncio

import pytest

from fastsim_plugin_mission.blueprint.resources import ResourceReservations


def test_atomic_reservations_allow_independent_work_and_preserve_fifo() -> None:
    async def scenario() -> None:
        resources = ResourceReservations()
        acquired = {name: asyncio.Event() for name in ("owner", "first", "second", "independent")}
        release = {name: asyncio.Event() for name in acquired}
        waiting = {name: asyncio.Event() for name in ("first", "second")}

        async def work(name, keys):
            async with resources.reserve(name, keys, on_wait=lambda _: waiting[name].set()):
                acquired[name].set()
                await release[name].wait()

        owner = asyncio.create_task(work("owner", ["robot/joint-a"]))
        await asyncio.wait_for(acquired["owner"].wait(), 1)
        first = asyncio.create_task(work("first", ["robot/joint-a", "robot/joint-b"]))
        await asyncio.wait_for(waiting["first"].wait(), 1)
        second = asyncio.create_task(work("second", ["robot/joint-b"]))
        await asyncio.wait_for(waiting["second"].wait(), 1)
        independent = asyncio.create_task(work("independent", ["other/joint-a"]))
        await asyncio.wait_for(acquired["independent"].wait(), 1)
        assert resources.snapshot()["held"] == {"robot/joint-a": "owner", "other/joint-a": "independent"}
        assert not acquired["first"].is_set()
        assert not acquired["second"].is_set()
        release["owner"].set()
        await asyncio.wait_for(acquired["first"].wait(), 1)
        assert not acquired["second"].is_set()
        release["first"].set()
        await asyncio.wait_for(acquired["second"].wait(), 1)
        release["second"].set()
        release["independent"].set()
        await asyncio.gather(owner, first, second, independent)
        assert resources.snapshot() == {"held": {}, "waiting": []}

    asyncio.run(scenario())


def test_cancelled_waiter_releases_fifo_claim_without_partial_ownership() -> None:
    async def scenario() -> None:
        resources = ResourceReservations()
        first_waiting, second_waiting, second_acquired = asyncio.Event(), asyncio.Event(), asyncio.Event()
        async with resources.reserve("owner", ["x"]):

            async def first_work():
                async with resources.reserve("first", ["x", "y"], on_wait=lambda _: first_waiting.set()):
                    raise AssertionError("cancelled waiter acquired resources")

            async def second_work():
                async with resources.reserve("second", ["y"], on_wait=lambda _: second_waiting.set()):
                    second_acquired.set()

            first = asyncio.create_task(first_work())
            await asyncio.wait_for(first_waiting.wait(), 1)
            second = asyncio.create_task(second_work())
            await asyncio.wait_for(second_waiting.wait(), 1)
            first.cancel()
            with pytest.raises(asyncio.CancelledError):
                await first
            await asyncio.wait_for(second_acquired.wait(), 1)
            await second
            assert resources.snapshot() == {"held": {"x": "owner"}, "waiting": []}

    asyncio.run(scenario())


@pytest.mark.parametrize("keys", [[], ["x"], ["x", "x"]])
def test_duplicate_owner_is_rejected_even_for_empty_resource_sets(keys) -> None:
    async def scenario() -> None:
        resources = ResourceReservations()
        async with resources.reserve("owner", keys):
            with pytest.raises(ValueError, match="twice"):
                async with resources.reserve("owner", []):
                    pass
        assert resources.snapshot() == {"held": {}, "waiting": []}

    asyncio.run(scenario())


@pytest.mark.parametrize("owner,keys", [(True, ["x"]), ("owner", [1, "x"]), ("owner", [["x"]]), ("owner", [""])])
def test_invalid_resource_identities_are_rejected(owner, keys) -> None:
    async def scenario() -> None:
        resources = ResourceReservations()
        with pytest.raises(ValueError):
            async with resources.reserve(owner, keys):
                pass
        assert resources.snapshot() == {"held": {}, "waiting": []}

    asyncio.run(scenario())


def test_wait_callback_error_removes_the_waiter() -> None:
    async def scenario() -> None:
        resources = ResourceReservations()

        def fail(_):
            raise RuntimeError("observer failed")

        async with resources.reserve("owner", ["x"]):
            with pytest.raises(RuntimeError, match="observer failed"):
                async with resources.reserve("waiting", ["x"], on_wait=fail):
                    pass
            assert resources.snapshot()["waiting"] == []

    asyncio.run(scenario())
