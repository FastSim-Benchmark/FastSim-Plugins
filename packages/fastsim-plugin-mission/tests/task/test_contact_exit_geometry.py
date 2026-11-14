"""Native signed contact distance and every ordinary enabled collision pair stay authoritative."""
from dataclasses import replace

import numpy as np
import pytest
from tests.task.test_bounded_frame_plan import factory as _factory
from tests.task.test_bounded_frame_plan import pose

from fastsim_plugin_mission.task.motions.contact_exit_geometry import ContactExitGeometry

coal = pytest.importorskip('coal')
Obstacle = pytest.importorskip('fastsim_wholebody_qp').Obstacle
factory = _factory


def model(factory, **kwargs):
    backend, _ = factory(**kwargs)
    obstacle = Obstacle('button', coal.Sphere(.01), pose(.019), allowed_frames=frozenset({'tool_a'}))
    return backend, obstacle


def inventory(backend, obstacle, others=()):
    return ContactExitGeometry(backend._robot, (obstacle, *others), ('button',), ('tool_a',), backend.config)


def test_exact_signed_contact_gap_and_retirement(factory):
    backend, button = model(factory)
    check = inventory(backend, button)
    q = backend._robot.q0.copy()
    values = check.distances(q)
    contact, = check.contacts
    assert values[contact] == pytest.approx(-.001, abs=1e-9)
    guard = check.start_guard(q)
    q[0] = -.01
    guard.validate(check.distances(q))
    assert guard.all_contacts_clear
    q[0] = 0.
    with pytest.raises(ValueError, match='outside an active contact'):
        guard.validate(check.distances(q))


def test_deepening_and_two_millimetre_cap_remain_exact(factory):
    backend, button = model(factory)
    check = inventory(backend, button)
    q = backend._robot.q0.copy()
    guard = check.start_guard(q)
    q[0] = .0001
    with pytest.raises(ValueError, match='deepened'):
        guard.validate(check.distances(q))
    q[0] = .001000001
    with pytest.raises(ValueError, match='2 mm'):
        check.start_guard(q)


def test_unrelated_world_and_self_contacts_not_exempted(factory):
    backend, button = model(factory)
    other = Obstacle('other', coal.Sphere(.01), pose(0., .4))
    with pytest.raises(ValueError, match='undeclared'):
        inventory(backend, button, (other,)).start_guard(backend._robot.q0)
    backend2, button2 = model(factory, separation=.015)
    with pytest.raises(ValueError, match='undeclared'):
        inventory(backend2, button2).start_guard(backend2._robot.q0)


def test_far_pair_remains_in_inventory_and_fresh_pose_rechecks_it(factory):
    backend, button = model(factory)
    other = Obstacle('moving', coal.Sphere(.01), pose(10., .4))
    check = inventory(backend, button, (other,))
    q = backend._robot.q0.copy()
    initial = check.distances(q)
    guard = check.start_guard(q)
    assert any(second=='world/moving' for _,second in initial)
    moved = replace(other, pose=pose(0., .4))
    later = check.distances(q, (button,moved))
    assert later.keys()==initial.keys()
    assert min(value for (_,second),value in later.items() if second=='world/moving') < 0.
    with pytest.raises(ValueError, match='outside an active contact'):
        guard.validate(later)


def test_missing_or_replaced_collider_and_invalid_target_refused(factory):
    backend, button = model(factory)
    check = inventory(backend, button)
    with pytest.raises(ValueError, match='inventory'):
        check.distances(backend._robot.q0, ())
    with pytest.raises(ValueError, match='inventory'):
        check.distances(backend._robot.q0, (replace(button, shape=coal.Sphere(.01)),))
    with pytest.raises(ValueError, match='selection'):
        ContactExitGeometry(backend._robot, (button,), ('not-button',), ('tool_a',), backend.config)
    q = backend._robot.q0.copy()
    q[:] = np.nan
    with pytest.raises(ValueError):
        check.distances(q)


def test_per_geometry_pairs_do_not_form_cross_product_and_all_must_clear(factory):
    backend, button = model(factory)
    body = Obstacle('body', coal.Sphere(.01), pose(.019, .4), allowed_frames=frozenset({'tool_b'}))
    check = ContactExitGeometry(backend._robot, (button, body), ('button','body'), ('tool_a',), backend.config,
                                contact_bindings=(('button', ('tool_a',)), ('body', ('tool_b',))))
    assert len(check.contacts) == 2
    assert all(('tool_a' in first) == (second=='world/button') for first,second in check.contacts)
    assert len(check.scene_pairs) == 4
    q = backend._robot.q0.copy()
    guard = check.start_guard(q)
    q[0] = -.01
    guard.validate(check.distances(q))
    assert not guard.all_contacts_clear
    q[1] = -.01
    guard.validate(check.distances(q))
    assert guard.all_contacts_clear


@pytest.mark.parametrize('gap', [-.0020001, -.001])
def test_additional_geometry_cap_and_monotonic_separation_are_enforced(factory, gap):
    backend, button = model(factory)
    body = Obstacle('body', coal.Sphere(.01), pose(.02+gap, .4), allowed_frames=frozenset({'tool_b'}))
    check = ContactExitGeometry(backend._robot, (button,body), ('button','body'), ('tool_a',), backend.config,
                                contact_bindings=(('button',('tool_a',)),('body',('tool_b',))))
    q = backend._robot.q0.copy()
    if gap < -.002:
        with pytest.raises(ValueError, match='2 mm'):
            check.start_guard(q)
    else:
        guard = check.start_guard(q)
        q[1] += .0001
        with pytest.raises(ValueError, match='deepened'):
            guard.validate(check.distances(q))


def test_undeclared_contact_on_selected_geometry_cannot_inherit_an_exemption(factory):
    backend, button = model(factory)
    body = Obstacle('body', coal.Sphere(.01), pose(.019, .4), allowed_frames=frozenset({'tool_b','tool_a'}))
    check = ContactExitGeometry(backend._robot, (button,body), ('button','body'), ('tool_a',), backend.config,
                                contact_bindings=(('button',('tool_a',)),('body',('tool_a',))))
    with pytest.raises(ValueError, match='undeclared'):
        check.start_guard(backend._robot.q0)


@pytest.mark.parametrize('bindings', [(), (('button',('tool_a',)),('button',('tool_b',))),
                                     (('button',()),), (('button',('missing',)),)])
def test_incomplete_duplicate_or_unmodeled_binding_refused(factory, bindings):
    backend, button = model(factory)
    with pytest.raises(ValueError, match='selection'):
        ContactExitGeometry(backend._robot, (button,), ('button',), ('tool_a',), backend.config,
                            contact_bindings=bindings)
