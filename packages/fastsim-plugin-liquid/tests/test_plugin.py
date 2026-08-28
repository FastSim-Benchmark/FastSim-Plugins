from __future__ import annotations

import math
from types import SimpleNamespace

import pytest
from fastsim.runtime import FluidEmitterState, FluidEmitterStatus, FluidReservoirStatus

from fastsim_plugin_liquid.factory import plugin_factory


class _FluidService:
    def __init__(self) -> None:
        self.reservoirs = []
        self.requests = []
        self.stopped = []

    def create_reservoir(self, spec):
        self.reservoirs.append(spec)
        return FluidReservoirStatus(
            spec.reservoir_id,
            spec.fluid_id,
            1,
            spec.capacity_ml,
            spec.initial_volume_ml,
            spec.initial_volume_ml,
        )

    def start(self, request):
        self.requests.append(request)
        return FluidEmitterStatus(
            request.emitter_id,
            request.fluid_id,
            FluidEmitterState.ARMED,
            1,
            0,
            0,
            10,
            0.0,
            False,
            request.reservoir_id,
            500.0,
        )

    def stop(self, emitter_id):
        self.stopped.append(emitter_id)
        return FluidEmitterStatus(emitter_id, "fluids.water", FluidEmitterState.STOPPED, 1, 0, 0, 10, 0.0, False)


class _Services:
    def __init__(self, service) -> None:
        self.service = service

    def require(self, name):
        assert name == "fluid.emitters"
        return self.service


@pytest.mark.asyncio
async def test_declarative_kettle_creates_reservoir_and_bound_gravity_emitter() -> None:
    config = {
        "reservoirs": {"kettle_water": {"fluid": "water", "capacity_ml": 700, "initial_volume_ml": 500}},
        "emitters": {
            "kettle_spout": {
                "fluid": "water",
                "bind": {"entity": "robots.pour_arm", "link": "kettle_link"},
                "position_m": [0.18, 0.0, 0.12],
                "direction": [1.0, 0.0, 0.0],
                "reservoir": "kettle_water",
                "flow": {
                    "rate_ml_s": 45,
                    "speed_m_s": 0.35,
                    "spread_radius_m": 0.008,
                    "spray_half_angle_deg": 24,
                },
                "trigger": {"mode": "gravity_pour", "start_angle_deg": 30, "stop_angle_deg": 40},
            }
        },
    }
    binding = SimpleNamespace(
        plugin_id="plugin://fastsim/liquid",
        plugin_version="0.1.0",
        role="extension",
        config=config,
    )
    service = _FluidService()
    plugin = plugin_factory().create(binding)
    await plugin.prepare(SimpleNamespace(binding=binding, services=_Services(service)))
    await plugin.start()

    assert service.reservoirs[0].fluid_id == "fluids.water"
    request = service.requests[0]
    assert request.attachment.parent == "robots.pour_arm"
    assert request.attachment.link_name == "kettle_link"
    assert request.reservoir_id == "kettle_water"
    assert request.flow_rate_ml_s == 45.0
    assert request.spray_half_angle_rad == pytest.approx(math.radians(24.0))
    assert request.trigger.mode.value == "gravity_pour"

    await plugin.close()
    assert service.stopped == ["kettle_spout"]
