"""Use the real Core PluginHost ordering; observer still prepares its t0 cut."""
from types import SimpleNamespace

import pytest

from fastsim.plan import freeze
from fastsim.plugins import PluginBinding, PluginFactoryDescriptor, PluginServices
from fastsim.plugins.host import PluginFactoryProvenance, PluginHost, PluginHostRegistration
from fastsim_plugin_mission.evaluation import atomic_observer
from fastsim_plugin_mission.evaluation.observer_instance import OBSERVER_INSTANCE, action_evaluation_settings


@pytest.mark.parametrize("instance", ["mission_evaluation", OBSERVER_INSTANCE])
@pytest.mark.asyncio
async def test_core_record_subscription_precedes_geometry_and_initial_sample(tmp_path,monkeypatch,instance):
    calls=[]
    class GeometrySource:
        async def prepare(self):
            assert "record-subscribed" in calls
            calls.append("geometry-prepared")
        def close(self):
            pass
    class Events:
        def __init__(self,*_):pass
        def publish(self,*_):calls.append("evaluation-event")
    scene=SimpleNamespace(catalog=lambda:SimpleNamespace(links=(),articulations=()))
    monkeypatch.setattr(atomic_observer,"AtomicEvaluator",lambda *_:object())
    monkeypatch.setattr(atomic_observer,"SceneQueryEvaluationSource",lambda *_args,**_kwargs:object())
    import fastsim_plugin_mission.evaluation.place_surface_source as surface
    import fastsim_plugin_mission.evaluation.result_events as events
    monkeypatch.setattr(surface,"PlaceSurfaceSnapshotSource",lambda *_args,**_kwargs:GeometrySource())
    monkeypatch.setattr(events,"EvaluationEvents",Events)
    observer=atomic_observer.AtomicEvaluationObserver(dict(output_directory=str(tmp_path),
        specification=dict(atoms=[dict(id="place",kind="place")]),cameras={}))
    async def sample(*,force=False):
        assert force and "record-subscribed" in calls
        calls.append("initial-tick-zero")
    observer._sample=sample
    class Plugin:
        def __init__(self,name):self.name=name
        async def prepare(self,context):
            if self.name=="record":calls.append("record-subscribed")
            else:
                await observer.prepare(SimpleNamespace(run_id="run",plan_digest="a"*64,
                    services=SimpleNamespace(require=lambda name:scene)))
        async def start(self):calls.append("start:"+self.name)
        async def stop(self,reason):pass
        async def close(self):pass
    class Factory:
        def __init__(self,name,identity):
            self.name=name;self.descriptor=PluginFactoryDescriptor(identity,"1.0.0")
        def create(self,binding):return Plugin(self.name)
    registrations=[]
    # Reverse the authoring order to prove Core's actual lifecycle sort.
    for name,identity in [(instance,"plugin://tests/observer"),("record","plugin://tests/record")]:
        binding=PluginBinding(name,freeze(dict(identity=identity,version="1.0.0",manifest_sha256="b"*64,variant="*")),
            "data_consumer",freeze({}),freeze({}),freeze({}),freeze({}),freeze({}))
        registrations.append(PluginHostRegistration(binding,PluginServices(),Factory(name,identity),
            PluginFactoryProvenance("test-runtime","1.0.0",name,"tests:factory")))
    host=PluginHost(registrations,run_id="run",plan_digest="a"*64)
    try:
        await host.create()
        if instance=="mission_evaluation":
            with pytest.raises(Exception,match="prepare failed"):
                await host.prepare()
            assert "initial-tick-zero" not in calls
        else:
            await host.prepare()
            assert calls.index("record-subscribed") < calls.index("geometry-prepared") < calls.index("initial-tick-zero")
            assert not any(c.startswith("start:")for c in calls)
    finally:
        await host.close()


@pytest.mark.parametrize("instance", ["mission_evaluation", OBSERVER_INSTANCE])
def test_offline_action_settings_read_old_and_new_instance_names(instance):
    value=dict(position_tolerance_m=.01)
    assert action_evaluation_settings(dict(plugins={instance:dict(config=dict(action_evaluation=value))}))==value
