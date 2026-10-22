from types import SimpleNamespace

import pytest
from _replay_fixtures import FakeControl, FakeSession, replay_binding, runtime_context, write_recording
from test_render_state import FakeRenderStateApply, _frame

from fastsim_plugin_replay.config import ReplayConfig
from fastsim_plugin_replay.errors import ReplayCompatibilityError
from fastsim_plugin_replay.plugin import ReplayPlugin
from fastsim_plugin_replay.visibility import visibility_requests

REQUEST = dict(
    entity_id="environment", relative_prim_path="ceilings", expected_visibility="invisible", visibility="inherited"
)
RECEIPT = dict(
    REQUEST,
    native_prim_path="/World/environment/home_011/ceilings",
    before_visibility="invisible",
    before_effective_visibility="invisible",
    effective_visibility="inherited",
)


@pytest.mark.parametrize(
    "item",
    [
        dict(REQUEST, relative_prim_path=p)
        for p in ("", "/", "/ceilings", "../ceilings", "a/../b", "a.b", "a{v=b}", "*", "a//b", "a[0]")
    ]
    + [
        dict(REQUEST, entity_id="robots.g2"),
        dict(REQUEST, visibility="invisible"),
        dict(REQUEST, expected_visibility="inherited"),
        dict(REQUEST, extra=True),
    ],
)
def test_invalid_request_rejected(item):
    with pytest.raises(ValueError):
        visibility_requests([item], mode="render", compatibility="strict")


def test_bounds_duplicates_modes_and_immutable_request():
    for value, mode, compat in [
        ([REQUEST] * 33, "render", "strict"),
        ([REQUEST] * 2, "render", "strict"),
        ([REQUEST], "resimulate", "strict"),
        ([REQUEST], "render", "structural"),
    ]:
        with pytest.raises(ValueError):
            visibility_requests(value, mode=mode, compatibility=compat)
    parsed = visibility_requests([REQUEST], mode="render", compatibility="strict")
    with pytest.raises(TypeError):
        parsed[0]["visibility"] = "invisible"
    assert visibility_requests([], mode="resimulate", compatibility="strict") == ()


class VisibleApply(FakeRenderStateApply):
    supports_render_visibility = True
    receipt = (RECEIPT,)

    async def load_async(self, frame, timeout=None, **quality):
        result = await super().load_async(frame, timeout, **quality)
        return SimpleNamespace(
            status=result.status,
            target_generation=result.target_generation,
            target_sim_tick=result.target_sim_tick,
            render_visibility_overrides=self.receipt,
        )


def setup(tmp_path, apply):
    path = write_recording(tmp_path / "source.fsr", render_state_frames=(_frame(1), _frame(2)))
    binding = replay_binding(path, replay_mode="render")
    binding.config["render"]["visibility_overrides"] = [REQUEST]
    binding.config["render"]["source_data"] = "retained_frames"
    context, lifecycle, events = runtime_context(path, binding, FakeControl(FakeSession([])), render_state_apply=apply)
    original_manifest = context.services.values["run.manifest"].get()
    context.services.values["run.manifest"].get = lambda: SimpleNamespace(
        simulation_contract_digest=original_manifest.simulation_contract_digest,
        plugins=({"identity": "plugin://fastsim/record", "version": "0.3.22"},)
    )
    return ReplayPlugin(binding), context, lifecycle, events, binding


@pytest.mark.asyncio
async def test_first_frame_only_and_verified_provenance(tmp_path):
    apply = VisibleApply()
    plugin, ctx, life, events, binding = setup(tmp_path, apply)
    assert ReplayConfig.from_mapping(binding.config).render.visibility_overrides == (REQUEST,)
    await plugin.prepare(ctx)
    assert events.values[-1][1]["render_visibility_requested"] == [REQUEST]
    await plugin.start()
    await plugin._task
    assert apply.quality_requests[0]["visibility_overrides"] == (REQUEST,)
    assert "visibility_overrides" not in apply.quality_requests[1]
    assert (
        "render_visibility_applied",
        {"source_fsr_sha256": binding.config["source"]["sha256"], "overrides": [RECEIPT]},
    ) in events.values
    frames = [payload for name, payload in events.values if name == "frame_applied"]
    assert frames[0]["render_visibility_requested"] == [REQUEST]
    assert frames[0]["render_visibility_applied"] == [RECEIPT]
    assert "render_visibility_applied" not in frames[1]
    assert life.requests[-1].outcome == "succeeded"
    assert life.requests[-1].summary["render_visibility_requested"] == (REQUEST,)
    assert life.requests[-1].summary["render_visibility_applied"] == (RECEIPT,)


@pytest.mark.asyncio
async def test_unsupported_fails_before_any_load(tmp_path):
    apply = FakeRenderStateApply()
    plugin, ctx, _, _, _ = setup(tmp_path, apply)
    with pytest.raises(ReplayCompatibilityError, match="does not support render visibility"):
        await plugin.prepare(ctx)
    assert not apply.loads


@pytest.mark.asyncio
@pytest.mark.parametrize(
    "receipt",
    [
        None,
        (),
        (dict(RECEIPT, effective_visibility="invisible"),),
        (dict(RECEIPT, relative_prim_path="wrong"),),
        (dict(RECEIPT, native_prim_path="relative"),),
    ],
)
async def test_unverified_receipt_cannot_claim_success(tmp_path, receipt):
    apply = VisibleApply()
    apply.receipt = receipt
    plugin, ctx, life, events, _ = setup(tmp_path, apply)
    await plugin.prepare(ctx)
    await plugin.start()
    await plugin._task
    assert life.requests[-1].outcome == "failed"
    assert len(apply.loads) == 1
    assert not any(name == "render_visibility_applied" for name, _ in events.values)
