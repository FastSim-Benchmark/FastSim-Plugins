from __future__ import annotations

import re
import struct
from dataclasses import FrozenInstanceError, replace
from pathlib import Path
from types import SimpleNamespace

import pytest
from _replay_fixtures import FakeControl, FakeSession, replay_binding, runtime_context, write_recording
from fastsim.runtime import RenderStateApplyResult, RenderStateApplyStatus

from fastsim_plugin_replay.config import RenderExecutionConfig, ReplayConfig
from fastsim_plugin_replay.errors import ReplayCompatibilityError, ReplayInputError
from fastsim_plugin_replay.offline import ReplayReader
from fastsim_plugin_replay.plugin import ReplayPlugin
from fastsim_plugin_replay.render_state import load_render_state_schedule, to_core_render_state_envelope


def _limits(*, max_frames: int = 100, max_bytes: int = 1 << 20) -> RenderExecutionConfig:
    return RenderExecutionConfig(max_frames=max_frames, max_bytes=max_bytes, completion_timeout_s=30.0)


def _frame(index: int) -> object:
    return SimpleNamespace(
        articulations=(
            SimpleNamespace(
                entity_id="robots.robot",
                joint_names=("joint",),
                joint_positions=(float(index),),
                joint_velocities=(float(index) / 10.0,),
                joint_position_units=("rad",),
                joint_velocity_units=("rad/s",),
                root_position_m=None,
                root_orientation_xyzw=None,
                root_linear_velocity_m_s=None,
                root_angular_velocity_rad_s=None,
            ),
        ),
        rigids=(),
        particle_fluids=(),
    )


def _kinematic_frame(index: int) -> object:
    return SimpleNamespace(
        articulations=(
            SimpleNamespace(
                entity_id="robots.robot",
                joint_names=("joint",),
                joint_positions=(float(index),),
                joint_velocities=(0.25 * index,),
                joint_position_units=("rad",),
                joint_velocity_units=("rad/s",),
                root_position_m=(1.0, 2.0, 3.0),
                root_orientation_xyzw=(0.0, 0.0, 0.0, 1.0),
                root_linear_velocity_m_s=(0.1, 0.2, 0.3),
                root_angular_velocity_rad_s=(0.4, 0.5, 0.6),
            ),
        ),
        rigids=(
            SimpleNamespace(
                entity_id="objects.cup",
                position_m=(4.0, 5.0, 6.0),
                orientation_xyzw=(0.0, 0.0, 0.0, 1.0),
                linear_velocity_m_s=(0.7, 0.8, 0.9),
                angular_velocity_rad_s=(1.0, 1.1, 1.2),
            ),
        ),
        particle_fluids=(
            SimpleNamespace(
                entity_id="fluids.water",
                particle_count=1,
                positions_f32le=struct.pack("<3f", 0.1, 0.2, 0.3),
            ),
        ),
    )


class FakeRenderStateApply:
    service_id = "fastsim.render-state.apply@1"
    supports_render_quality = True

    def __init__(self) -> None:
        self.loads: list[tuple[object, float | None]] = []
        self.quality_requests: list[dict] = []

    async def load_async(self, frame: object, timeout: float | None = None, **quality) -> RenderStateApplyResult:
        self.loads.append((frame, timeout))
        self.quality_requests.append(quality)
        return RenderStateApplyResult(
            status=RenderStateApplyStatus.APPLIED,
            source_run_id=frame.run_id,
            source_generation=frame.generation,
            source_sim_tick=frame.sim_tick,
            target_run_id="target-run",
            target_generation=1,
            target_sim_tick=frame.sim_tick,
            applied_entity_count=(
                len(frame.articulations) + len(frame.rigids) + len(frame.particle_fluids)
            ),
        )


def _config(path: Path, *, mode: str = "render") -> dict[str, object]:
    import hashlib

    return {
        "mode": mode,
        "source": {
            "uri": "artifact://recording",
            "sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
        },
        "timing": {"mode": "as_fast_as_valid", "speed": 1.0},
        "execution": {"mode": "sequential", "chunk_timeout_s": 120.0, "max_in_flight": 32},
        "render": {"max_frames": 1_000_000, "max_bytes": 1 << 34, "completion_timeout_s": 600.0},
        "input": {"max_bytes": 1 << 40},
    }


def test_render_config_is_default_shaped_and_bounded(tmp_path: Path) -> None:
    path = write_recording(tmp_path / "source.fsr", render_state_frames=(_frame(1),))
    config = ReplayConfig.from_mapping(_config(path))

    assert config.mode == "render"
    assert config.render.max_frames == 1_000_000
    assert config.render.max_bytes == 1 << 34
    assert config.render.completion_timeout_s == 600.0

    value = _config(path)
    render = value["render"]
    assert isinstance(render, dict)
    render["max_frames"] = 10_000_001
    with pytest.raises(ValueError, match="render.max_frames"):
        ReplayConfig.from_mapping(value)


@pytest.mark.parametrize(
    "timing",
    [
        {"mode": "recorded_sim_time", "speed": 1.0},
        {"mode": "as_fast_as_valid", "speed": 2.0},
    ],
)
def test_render_mode_rejects_wall_clock_pacing(tmp_path: Path, timing: dict[str, object]) -> None:
    path = write_recording(tmp_path / "source.fsr", render_state_frames=(_frame(1),))
    value = _config(path)
    value["timing"] = timing

    with pytest.raises(ValueError, match="as_fast_as_valid"):
        ReplayConfig.from_mapping(value)


def test_loader_returns_immutable_opaque_schedule(tmp_path: Path) -> None:
    path = write_recording(
        tmp_path / "states.fsr",
        render_state_frames=(_frame(1), _frame(2)),
    )
    with ReplayReader.open(path) as reader:
        schedule = load_render_state_schedule(reader, _limits())

    assert [frame.sequence for frame in schedule] == [1, 2]
    assert [frame.sim_tick for frame in schedule] == [1, 2]
    assert [frame.state.articulations[0].joint_positions for frame in schedule] == [(1.0,), (2.0,)]
    assert [frame.state.articulations[0].joint_velocities for frame in schedule] == [(0.1,), (0.2,)]
    assert all(frame.run_id == "source-run" for frame in schedule)
    assert all(frame.schema_version == "fastsim-recorded-render-state/1" for frame in schedule)
    with pytest.raises(FrozenInstanceError):
        schedule[0].state = schedule[0].state  # type: ignore[misc]


def test_core_projection_retains_pose_twist_and_particle_f32(tmp_path: Path) -> None:
    path = write_recording(tmp_path / "kinematics.fsr", render_state_frames=(_kinematic_frame(1),))
    with ReplayReader.open(path) as reader:
        source = load_render_state_schedule(reader, _limits())[0]

    projected = to_core_render_state_envelope(source)

    articulation = projected.articulations[0]
    rigid = projected.rigids[0]
    fluid = projected.particle_fluids[0]
    assert articulation.joint_velocities == (0.25,)
    assert articulation.root_position_m == (1.0, 2.0, 3.0)
    assert articulation.root_linear_velocity_m_s == (0.1, 0.2, 0.3)
    assert articulation.root_angular_velocity_rad_s == (0.4, 0.5, 0.6)
    assert rigid.linear_velocity_m_s == (0.7, 0.8, 0.9)
    assert rigid.angular_velocity_rad_s == (1.0, 1.1, 1.2)
    assert fluid.positions_f32le == struct.pack("<3f", 0.1, 0.2, 0.3)


def _geometry_frame(index: int) -> object:
    return SimpleNamespace(
        frame=SimpleNamespace(articulations=(), rigids=(), particle_fluids=()),
        geometry_transforms=SimpleNamespace(
            run_id="source-run",
            generation=1,
            sim_tick=index,
            sim_time_s=index / 30.0,
            sequence=index,
            world_frame_id="world",
            transform_revision=1,
            transforms=(),
        ),
    )


def test_loader_skips_geometry_only_frames_and_keeps_original_record_provenance(tmp_path: Path) -> None:
    path = write_recording(
        tmp_path / "mixed-cadence.fsr",
        render_state_frames=(_frame(1), _geometry_frame(2), _frame(3), _geometry_frame(4)),
    )
    with ReplayReader.open(path) as reader:
        source_records = tuple(reader.iter_records("render.state"))
        schedule = load_render_state_schedule(reader, _limits())

    assert [frame.sequence for frame in schedule] == [1, 2]
    assert [frame.record_sequence for frame in schedule] == [source_records[i].ref.record_sequence for i in (0, 2)]
    assert [frame.sim_tick for frame in schedule] == [1, 3]
    assert [frame.sim_time_s for frame in schedule] == pytest.approx([1 / 30, 3 / 30])
    assert all(to_core_render_state_envelope(frame).articulations for frame in schedule)


def test_geometry_only_recording_reports_no_executable_render_frames(tmp_path: Path) -> None:
    path = write_recording(tmp_path / "geometry.fsr", render_state_frames=(_geometry_frame(1),))
    with ReplayReader.open(path) as reader, pytest.raises(ReplayInputError, match="no executable render frames"):
        load_render_state_schedule(reader, _limits())


def test_geometry_only_frames_still_consume_loader_validation_budget(tmp_path: Path) -> None:
    path = write_recording(
        tmp_path / "bounded-mixed.fsr",
        render_state_frames=(_frame(1), _geometry_frame(2)),
    )
    with ReplayReader.open(path) as reader, pytest.raises(ReplayInputError, match="render.max_frames=1"):
        load_render_state_schedule(reader, _limits(max_frames=1))


@pytest.mark.asyncio
async def test_render_plugin_applies_states_as_fast_without_control(tmp_path: Path) -> None:
    path = write_recording(
        tmp_path / "render.fsr",
        render_state_frames=(_kinematic_frame(1), _kinematic_frame(2)),
    )
    binding = replay_binding(path, replay_mode="render")
    control = FakeControl(FakeSession([]))
    apply = FakeRenderStateApply()
    context, lifecycle, events = runtime_context(
        path,
        binding,
        control,
        render_state_apply=apply,
    )
    plugin = ReplayPlugin(binding)

    await plugin.prepare(context)
    assert "control" not in context.services.requested
    assert "control.targets" not in context.services.requested
    assert events.values[-1] == (
        "prepared",
        {
            "schema": "fastsim-replay-provenance/1",
            "mode": "render",
            "source_fsr_sha256": binding.config["source"]["sha256"],
            "render_state_frames": 2,
            "render_quality_requested": {"enable_global_illumination": True, "enable_ambient_occlusion": True},
            "control_only": False,
            "source_render_state_frames": 2,
            "control_filtered_frames": 0,
            "geometry_only_frames": 0,
            "kept_render_state_frames": 2,
        },
    )

    await plugin.start()
    assert plugin._task is not None
    await plugin._task

    assert control.open_calls == 0
    assert [item.sim_tick for item, _ in apply.loads] == [1, 2]
    assert [item.sim_time_s for item, _ in apply.loads] == pytest.approx([1.0 / 30.0, 2.0 / 30.0])
    assert all(timeout is not None and timeout > 0.0 for _, timeout in apply.loads)
    assert len(lifecycle.requests) == 1
    request = lifecycle.requests[0]
    assert request.outcome == "succeeded"
    assert request.summary["mode"] == "render"
    assert request.summary["source_fsr_sha256"] == binding.config["source"]["sha256"]
    assert request.summary["render_state_frames_applied"] == 2
    await plugin.close()


def test_render_mode_has_actionable_legacy_fallback(tmp_path: Path) -> None:
    path = write_recording(tmp_path / "legacy.fsr")
    with ReplayReader.open(path) as reader, pytest.raises(
        ReplayCompatibilityError,
        match=r"render\.state.*mode: resimulate",
    ):
        load_render_state_schedule(reader, _limits())


@pytest.mark.parametrize(
    ("limits", "message"),
    [
        (_limits(max_frames=1), "render.max_frames=1"),
        (_limits(max_bytes=8), "render.max_bytes=8"),
    ],
)
def test_loader_enforces_schedule_allocation_bounds(
    tmp_path: Path,
    limits: RenderExecutionConfig,
    message: str,
) -> None:
    path = write_recording(
        tmp_path / f"bounded-{limits.max_frames}-{limits.max_bytes}.fsr",
        render_state_frames=(_frame(1), _frame(2)),
    )
    with ReplayReader.open(path) as reader, pytest.raises(ReplayInputError, match=re.escape(message)):
        load_render_state_schedule(reader, limits)


def test_loader_rejects_stream_contract_drift(tmp_path: Path) -> None:
    path = write_recording(tmp_path / "contract.fsr", render_state_frames=(_frame(1),))
    with ReplayReader.open(path) as reader:
        stream = next(item for item in reader.streams if item.stream_id == "render.state")
        reader._typed_reader._streams["render.state"] = replace(stream, required=False)  # type: ignore[attr-defined]
        with pytest.raises(ReplayInputError, match="stream definition"):
            load_render_state_schedule(reader, _limits())

def test_particle_colors_survive_replay_rehydration_per_frame(tmp_path):
    originals=[]
    frames=[]
    for index in (1,2):
        colors=struct.pack('<8f',1.,0.,0.,index/4,0.,1.,0.,1-index/4)
        originals.append(colors)
        frames.append(SimpleNamespace(articulations=(),rigids=(),particle_fluids=(SimpleNamespace(
            entity_id='fluids.water',particle_count=2,positions_f32le=struct.pack('<6f',*range(6)),colors_rgba_f32le=colors),)))
    path=write_recording(tmp_path/'colors.fsr',render_state_frames=tuple(frames))
    with ReplayReader.open(path) as reader:
        schedule=load_render_state_schedule(reader,_limits())
        actual=[to_core_render_state_envelope(frame).particle_fluids[0].colors_rgba_f32le for frame in schedule]
    assert actual==originals
