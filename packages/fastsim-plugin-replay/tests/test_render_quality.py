from pathlib import Path

import pytest
import yaml
import fastsim_plugin_replay
from fastsim_plugin_replay.config import ReplayConfig


def config():
    result = yaml.safe_load((Path(fastsim_plugin_replay.__file__).parent / 'catalog/replay.yaml').read_text())['defaults']
    result['source'] = {'uri': 'artifact://recording', 'sha256': 'a' * 64}
    return result


def test_quality_omission_defaults_true():
    value = config()
    value['render'].pop('enable_global_illumination', None)
    value['render'].pop('enable_ambient_occlusion', None)
    parsed = ReplayConfig.from_mapping(value)
    assert parsed.render.enable_global_illumination is True
    assert parsed.render.enable_ambient_occlusion is True


@pytest.mark.parametrize('gi,ao', [(True, True), (False, False), (True, False), (False, True)])
def test_quality_values_are_independent(gi, ao):
    value = config()
    value['render'].update(enable_global_illumination=gi, enable_ambient_occlusion=ao)
    parsed = ReplayConfig.from_mapping(value)
    assert parsed.render.enable_global_illumination is gi
    assert parsed.render.enable_ambient_occlusion is ao


@pytest.mark.parametrize('field', ['enable_global_illumination', 'enable_ambient_occlusion'])
@pytest.mark.parametrize('value', [0, 1, 'true', None, []])
def test_quality_rejects_non_bool(field, value):
    mapping = config()
    mapping['render'][field] = value
    with pytest.raises(ValueError, match='must be a boolean'):
        ReplayConfig.from_mapping(mapping)


@pytest.mark.asyncio
async def test_reused_service_receives_quality_once_per_run(tmp_path):
    from _replay_fixtures import FakeControl, FakeSession, replay_binding, runtime_context, write_recording
    from test_render_state import FakeRenderStateApply, _kinematic_frame
    from fastsim_plugin_replay.plugin import ReplayPlugin
    path = write_recording(tmp_path / 'render.fsr', render_state_frames=(_kinematic_frame(1), _kinematic_frame(2)))
    service = FakeRenderStateApply()
    for pair in ((False, False), (True, False), (False, True), (True, True)):
        binding = replay_binding(path, replay_mode='render')
        binding.config['render'].update(enable_global_illumination=pair[0], enable_ambient_occlusion=pair[1])
        context, lifecycle, _ = runtime_context(path, binding, FakeControl(FakeSession([])), render_state_apply=service)
        plugin = ReplayPlugin(binding)
        await plugin.prepare(context)
        await plugin.start()
        await plugin._task
        assert lifecycle.requests[-1].outcome == 'succeeded'
        assert service.quality_requests[-2:] == [dict(enable_global_illumination=pair[0], enable_ambient_occlusion=pair[1]), {}]
        await plugin.close()


@pytest.mark.asyncio
async def test_prepare_rejects_backend_without_quality_capability(tmp_path):
    from _replay_fixtures import FakeControl, FakeSession, replay_binding, runtime_context, write_recording
    from test_render_state import FakeRenderStateApply, _kinematic_frame
    from fastsim_plugin_replay.plugin import ReplayPlugin
    from fastsim_plugin_replay.errors import ReplayCompatibilityError
    path = write_recording(tmp_path / 'render.fsr', render_state_frames=(_kinematic_frame(1),))
    binding = replay_binding(path, replay_mode='render')
    service = FakeRenderStateApply()
    service.supports_render_quality = False
    context, _, _ = runtime_context(path, binding, FakeControl(FakeSession([])), render_state_apply=service)
    plugin = ReplayPlugin(binding)
    with pytest.raises(ReplayCompatibilityError, match='GI/AO'):
        await plugin.prepare(context)
    assert not service.loads
    await plugin.close()
