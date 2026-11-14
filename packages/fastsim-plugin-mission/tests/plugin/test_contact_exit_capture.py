"""A generic contact exit consumes public geometry without any hinge state."""
import asyncio
from dataclasses import replace
from types import SimpleNamespace

import pytest
from fastsim.plugins import PluginContractError

from fastsim_plugin_mission._contact_exit_capture import ContactExitCapture
from fastsim_plugin_mission.task.motions import ContactExit, ContactExitContact

from .test_wholebody_geometry import coherent_door_capture as _coherent_door_capture

coherent_door_capture = _coherent_door_capture


def generic(source, view, *, additional_contacts=()):
    capture = ContactExitCapture(source.config, ContactExit('appliance', source.motion.contact.geometry, ('right',),
                                 additional_contacts=additional_contacts),
                                 'robot', 'door', 'base', ())
    # The same object now has no articulated hinge in either public catalog or state.
    view.scene_catalog.articulations = view.scene_catalog.articulations[:1]
    view.scene_state.articulation_states = view.scene_state.articulation_states[:1]
    view.scene_state.attachments = ()
    view.frame_transforms = ()
    asyncio.run(capture.prepare(SimpleNamespace(view=view)))
    return capture


def test_no_hinge_required_and_far_scene_preserved(coherent_door_capture):
    source, view, far_id = coherent_door_capture
    capture = generic(source, view)
    state = capture.state(view)
    assert state.positions == {'right_x': 0.}
    assert far_id in {o.name for o in state.obstacles}
    assert state.contact_obstacle_names == (source.motion.contact.geometry,)
    assert {o.name for o in state.obstacles if o.allowed_frames} == {source.motion.contact.geometry}
    assert next(o for o in state.obstacles if o.name == source.motion.contact.geometry).allowed_frames == {'right'}


@pytest.mark.parametrize('change', ['generation', 'geometry', 'robot_alignment'])
def test_revalidation_rejects_changed_authority_or_geometry(coherent_door_capture, change):
    source, view, _ = coherent_door_capture
    capture = generic(source, view)
    if change == 'generation':
        view.generation += 1
    elif change == 'geometry':
        view.geometry_catalog.entries = view.geometry_catalog.entries[:-1]
    else:
        view.scene_state.link_states[1].pose.xyz_m = (10.2, -2., 0.)
    with pytest.raises(PluginContractError):
        capture.state(view)


def test_wrong_object_and_noncollision_frame_refused(coherent_door_capture):
    source, view, _ = coherent_door_capture
    capture = generic(source, view)
    capture.contact_entity = 'another_object'
    with pytest.raises(PluginContractError, match='owned'):
        capture.state(view)
    with pytest.raises(PluginContractError, match='collision-bearing'):
        ContactExitCapture(source.config, replace(capture.contact, robot_frames=('nonexistent',)),
                           'robot', 'door', 'base', ())


def test_attachment_appearing_during_exit_is_refused(coherent_door_capture):
    source, view, _ = coherent_door_capture
    capture = generic(source, view)
    view.scene_state.attachments = (SimpleNamespace(parent_entity_id='robot', child_entity_id='milk'),)
    with pytest.raises(PluginContractError, match='attached'):
        capture.state(view)


def test_same_object_geometries_retain_their_distinct_frame_bindings(coherent_door_capture):
    source, view, far_id = coherent_door_capture
    panel = source.motion.handoff.push_geometry
    capture = generic(source,view,additional_contacts=(ContactExitContact(panel,('left',)),))
    state = capture.state(view)
    assert dict(state.contact_bindings)=={source.motion.contact.geometry:('right',),panel:('left',)}
    assert {o.name:o.allowed_frames for o in state.obstacles if o.name in state.contact_obstacle_names} == {
        source.motion.contact.geometry:frozenset({'right'}),panel:frozenset({'left'})}
    assert far_id in {o.name for o in state.obstacles} and far_id not in state.contact_obstacle_names


@pytest.mark.parametrize('change', ['owner','link','missing'])
def test_every_additional_geometry_requires_its_exact_object_and_owning_link(coherent_door_capture, change):
    source,view,_=coherent_door_capture
    panel=source.motion.handoff.push_geometry
    capture=generic(source,view,additional_contacts=(ContactExitContact(panel,('left',)),))
    entry,=[v for v in view.geometry_catalog.entries if v.geometry_id==panel]
    if change=='owner':
        entry.entity_id='other-object'
    elif change=='link':
        entry.link_id='other-link'
    else:
        view.geometry_catalog.entries=tuple(v for v in view.geometry_catalog.entries if v is not entry)
    with pytest.raises(PluginContractError):
        capture.state(view)


def test_additional_geometry_cannot_name_an_unmodeled_robot_frame(coherent_door_capture):
    source,view,_=coherent_door_capture
    with pytest.raises(PluginContractError,match='collision-bearing'):
        generic(source,view,additional_contacts=(ContactExitContact(source.motion.handoff.push_geometry,('missing',)),))


def test_additional_geometry_cannot_switch_to_another_owned_link(coherent_door_capture):
    source,view,_=coherent_door_capture
    panel=source.motion.handoff.push_geometry
    capture=generic(source,view,additional_contacts=(ContactExitContact(panel,('left',)),))
    view.scene_catalog.links += (SimpleNamespace(entity_id='door',link_id='other-owned-link'),)
    entry,=[v for v in view.geometry_catalog.entries if v.geometry_id==panel]
    entry.link_id='other-owned-link'
    with pytest.raises(PluginContractError,match='owning link changed'):
        capture.state(view)
