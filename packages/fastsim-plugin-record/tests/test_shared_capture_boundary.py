"""Actual Core producer -> Record translator -> portable FSR payload boundary."""

import pytest
from fastsim.runtime import GeometryRenderState, RenderStateHub, RigidRenderState
from fastsim_recording_format import decode_render_state_payload

from fastsim_plugin_record.pumps import RenderStateTranslator
from fastsim_plugin_record.streams import render_state_stream


@pytest.mark.parametrize("render_hz,geometry_hz", [(30.0, 5.0), (5.0, 30.0), (30.0, 7.0), (29.97, 5.0), (None, 7.0)])
def test_actual_hub_geometry_cadence_survives_generation_and_disjoint_subscribers(render_hz, geometry_hz):
    sequence = iter(range(1, 10000))
    hub = RenderStateHub("boundary", physics_hz=60.0, record_sequence_allocator=lambda: next(sequence))
    subscription = hub.subscribe(
        rate_hz=max(render_hz or 0, geometry_hz), geometry_ids=("geometry.box",), geometry_rate_hz=geometry_hz
    )
    other = hub.subscribe(rate_hz=60.0, geometry_ids=("geometry.other",), geometry_rate_hz=13.0)
    translator = RenderStateTranslator(
        geometry_ids=("geometry.box",),
        world_frame_id="world",
        render_state_enabled=render_hz is not None,
        render_state_rate_hz=render_hz or 30.0,
        geometry_enabled=True,
        geometry_rate_hz=geometry_hz,
    )
    geometry_ticks = {}
    for generation in (1, 2):
        geometry_ticks[generation] = []
        for tick in range(1, 181):
            selection = hub.begin_capture(generation, tick - 1, tick)
            ids = selection.geometry_ids
            states = (
                None
                if ids is None
                else tuple(GeometryRenderState(i, (tick / 1000, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)) for i in ids)
            )
            hub.publish(
                previous_sim_tick=tick - 1,
                generation=generation,
                sim_tick=tick,
                sim_time_s=tick / 60.0,
                articulations=(),
                rigids=(
                    RigidRenderState(
                        "objects.box", (tick / 1000, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)
                    ),
                ),
                particle_fluids=(),
                geometry_states=states,
                capture=selection,
            )
            other.get(timeout=0)
            try:
                frame = subscription.get(timeout=0)
            except TimeoutError:
                continue
            emission = translator(frame)
            if emission.capture.stream_id != "render.state":
                continue
            payload = decode_render_state_payload(render_state_stream().encoder(emission.capture.payload.value))
            snapshot = payload.geometry_transforms
            if snapshot is not None:
                assert (snapshot.generation, snapshot.sim_tick, snapshot.sim_time_s) == (generation, tick, tick / 60.0)
                assert tuple(t.geometry_id for t in snapshot.transforms) == ("geometry.box",)
                assert snapshot.transforms[0].position_m == (tick / 1000, 0.0, 0.0)
                geometry_ticks[generation].append(tick)
    assert geometry_ticks[1] == geometry_ticks[2]
    assert len(geometry_ticks[1]) >= int(3 * geometry_hz)
    subscription.close()
    other.close()
    hub.close()

def test_deformable_topology_written_once_without_dropping_dynamic_frames():
    import struct
    from fastsim.runtime import RecordedRenderStateEnvelope, DeformableRenderState, DeformableRenderTopology
    topology=DeformableRenderTopology('deformables.cloth','surface',((0.,0.,0.),(1.,0.,0.),(0.,1.,0.)),((0,1,2),))
    translator=RenderStateTranslator(render_state_enabled=True,render_state_rate_hz=30.,geometry_enabled=False,geometry_rate_hz=30.)
    frames=[]
    for i in (1,2):
        value=RecordedRenderStateEnvelope(sequence=i,record_sequence=i,run_id='soft',generation=1,
            sim_tick=i,sim_time_s=i/30.,articulations=(),rigids=(),particle_fluids=(),estimated_size_bytes=1024,
            deformables=(DeformableRenderState('deformables.cloth',3,struct.pack('<9f',*range(9))),),
            deformable_topologies=(topology,))
        emission=translator(value)
        frames.append(decode_render_state_payload(render_state_stream().encoder(emission.capture.payload.value)))
    assert len(frames[0].deformable_topologies)==1
    assert frames[1].deformable_topologies==()
    assert frames[0].deformables==frames[1].deformables
