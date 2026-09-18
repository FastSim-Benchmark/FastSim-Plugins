"""Bounded, event-driven physical scene settling at Action boundaries."""

from __future__ import annotations

import asyncio
import math
from collections.abc import Callable, Iterator, Mapping
from dataclasses import dataclass

from fastsim.api.scene import SceneQueryError, SceneQueryService, SceneStateSnapshot
from fastsim.api.services import ScopedObservationService
from fastsim.plugins import PluginContractError
from fastsim.runtime.observations import ObservationGenerationBarrier


@dataclass(frozen=True)
class SettlingPolicy:
    window_s: float = 0.2
    linear_m: float = 0.0001
    angular_rad: float = 0.0002
    timeout_s: float = 60.0


def settling_policy(value: object) -> SettlingPolicy | None:
    if value is None:
        return None
    if not isinstance(value, Mapping) or set(value) - set(SettlingPolicy.__dataclass_fields__):
        raise PluginContractError("settling requires window_s, linear_m, angular_rad and timeout_s only")
    defaults = SettlingPolicy()
    values = {}
    for key in SettlingPolicy.__dataclass_fields__:
        number = value.get(key, getattr(defaults, key))
        if isinstance(number, bool) or not isinstance(number, (int, float)) or not math.isfinite(number) or number <= 0:
            raise PluginContractError(f"settling.{key} must be finite and positive")
        values[key] = float(number)
    return SettlingPolicy(**values)


def _pose_changes(
    first: SceneStateSnapshot, second: SceneStateSnapshot,
) -> Iterator[tuple[str, float, float]]:
    """Compare every visible entity/link in the same immutable pose layout."""
    if (first.run_id, first.generation, first.catalog_revision, first.catalog_content_sha256) != (
        second.run_id, second.generation, second.catalog_revision, second.catalog_content_sha256
    ):
        raise PluginContractError("scene identity changed during settling")
    before = {f"entity:{v.entity_id}": v.pose for v in first.entity_states}
    before.update({f"link:{v.link_id}": v.pose for v in first.link_states})
    after = {f"entity:{v.entity_id}": v.pose for v in second.entity_states}
    after.update({f"link:{v.link_id}": v.pose for v in second.link_states})
    if before.keys() != after.keys() or not before:
        raise PluginContractError("scene pose layout changed or is empty during settling")
    for key, a in before.items():
        b = after[key]
        if a.frame_id != b.frame_id:
            raise PluginContractError("scene pose frame changed during settling")
        linear = max(abs(x - y) for x, y in zip(a.xyz_m, b.xyz_m, strict=True))
        # Public poses permit finite precision unit quaternions. Normalize the
        # dot product so an unchanged float32 quaternion has zero angular drift.
        norm_a = math.sqrt(sum(x * x for x in a.quat_xyzw))
        norm_b = math.sqrt(sum(x * x for x in b.quat_xyzw))
        if norm_a == 0 or norm_b == 0:
            raise PluginContractError("scene pose quaternion is zero during settling")
        dot = abs(sum(x * y for x, y in zip(a.quat_xyzw, b.quat_xyzw, strict=True))) / (norm_a * norm_b)
        yield key, linear, 2 * math.acos(min(1.0, dot))


def pose_change(first: SceneStateSnapshot, second: SceneStateSnapshot) -> tuple[float, float]:
    """Compare world poses, including passive links and independently moving objects."""
    linear = angular = 0.0
    for _key, displacement, rotation in _pose_changes(first, second):
        linear = max(linear, displacement)
        angular = max(angular, rotation)
    return linear, angular


async def wait_for_settling(
    service: SceneQueryService, policy: SettlingPolicy, observations: ScopedObservationService,
    *, on_progress: Callable[[dict[str, object]], None] | None = None,
) -> dict[str, object]:
    subscription = observations.subscribe(capacity=16)
    started = asyncio.get_running_loop().time()
    try:
        async with asyncio.timeout(policy.timeout_s):
            anchor = previous = service.state()
            samples = reads = 1
            resets = 0
            while True:
                while True:
                    notification = await subscription.get_async(timeout=policy.timeout_s)
                    if isinstance(notification, ObservationGenerationBarrier):
                        raise PluginContractError("observation generation changed during settling")
                    if (notification.run_id, notification.generation) != (previous.run_id, previous.generation):
                        raise PluginContractError("observation identity changed during settling")
                    if notification.sim_time_s - previous.sim_time_s >= policy.window_s / 2 - 1e-12:
                        break
                current = service.state()
                reads += 1
                linear = angular = 0.0
                movers: list[tuple[float, str, float, float]] = []
                for key, displacement, rotation in _pose_changes(anchor, current):
                    linear = max(linear, displacement)
                    angular = max(angular, rotation)
                    excess = max(displacement / policy.linear_m, rotation / policy.angular_rad)
                    if excess > 1.0:
                        movers.append((excess, key, displacement, rotation))
                if current.sim_tick < previous.sim_tick or current.sim_time_s < previous.sim_time_s:
                    raise PluginContractError("simulation time moved backwards during settling")
                if current.sim_tick > previous.sim_tick:
                    if movers:
                        resets += 1
                        if on_progress is not None:
                            on_progress({
                                "sim_tick": current.sim_tick, "anchor_tick": anchor.sim_tick,
                                "window_elapsed_s": current.sim_time_s - anchor.sim_time_s,
                                "resets": resets, "pose_reads": reads, "moving_pose_count": len(movers),
                                "linear_m": linear, "angular_rad": angular,
                                "movers": [
                                    {"pose_id": key, "linear_m": displacement, "angular_rad": rotation}
                                    for _, key, displacement, rotation in sorted(movers, reverse=True)[:5]
                                ],
                            })
                        anchor = current
                        samples = 1
                    else:
                        samples += 1
                        if samples >= 3 and current.sim_time_s - anchor.sim_time_s >= policy.window_s - 1e-12:
                            return {"wall_s": asyncio.get_running_loop().time() - started,
                                    "sim_tick": current.sim_tick, "samples": samples,
                                    "linear_m": linear, "angular_rad": angular,
                                    "pose_reads": reads, "resets": resets,
                                    "window_elapsed_s": current.sim_time_s - anchor.sim_time_s}
                    previous = current
    except SceneQueryError as error:
        raise PluginContractError(f"settling scene query failed: {error.code}: {error}") from error
    except TimeoutError as error:
        raise PluginContractError("scene did not settle before the Action settling deadline") from error
    finally:
        subscription.close()
