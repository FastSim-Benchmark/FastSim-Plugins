import pytest
from fastsim_plugin_record.appearance import capture_appearance_assets

@pytest.mark.asyncio
async def test_legacy_backend_missing_is_explicit():
    assets, status = await capture_appearance_assets(object())
    assert not assets and status['status'] == 'unsupported' and status['reason']
    with pytest.raises(RuntimeError, match='required appearance'):
        await capture_appearance_assets(object(), 'required')

@pytest.mark.asyncio
async def test_off_does_not_capture():
    class Service:
        async def capture_appearance_async(self):
            raise AssertionError('must not capture')
    assert await capture_appearance_assets(Service(), 'off') == ((), {'status':'off'})

@pytest.mark.asyncio
async def test_explicit_unsupported_auto_and_required():
    class Service:
        async def capture_appearance_async(self):
            return {'unsupported_reason':'custom shader unsupported'}
    assert (await capture_appearance_assets(Service()))[1]['reason'] == 'custom shader unsupported'
    with pytest.raises(RuntimeError, match='custom shader'):
        await capture_appearance_assets(Service(), 'required')
