"""A declared contact never hides other collisions or a missing distance row."""

import pytest

from fastsim_plugin_mission.task.motions.contact_exit_guard import UnilateralContactGuard

CONTACT = ('finger', 'appliance/body')
OTHER = ('wrist', 'table')
SELF = ('finger', 'other_finger')


def sample(gap=-.001, **unused):
    assert not unused
    return {CONTACT: gap, OTHER: .02, SELF: .015}


def guard(gap=-.001):
    return UnilateralContactGuard(sample(gap), frozenset({CONTACT}))


def test_separation_requires_every_contact_to_clear_and_keeps_inventory():
    value = guard(-.002)
    value.validate(sample(-.001))
    value.validate(sample(0.))
    assert not value.all_contacts_clear
    value.validate(sample(.005))
    assert value.all_contacts_clear
    value.validate(sample(.01))


def test_retired_contact_cannot_be_reintroduced():
    value = guard()
    value.validate(sample(.006))
    with pytest.raises(ValueError, match='outside an active contact'):
        value.validate(sample(.004))


@pytest.mark.parametrize('gap', [-.002000001, -.008])
def test_two_millimetre_budget_is_not_extended_by_roundoff(gap):
    with pytest.raises(ValueError, match='2 mm'):
        guard(gap)


def test_contact_cannot_deepen_even_while_above_its_starting_penetration():
    value = guard(-.002)
    value.validate(sample(-.0005))
    with pytest.raises(ValueError, match='deepened'):
        value.validate(sample(-.001))
    value.validate(sample(.001))


def test_roundoff_cannot_accumulate_into_inward_motion():
    value = guard(-.001)
    value.validate(sample(-.0010006))
    with pytest.raises(ValueError, match='deepened'):
        value.validate(sample(-.0010012))
    value.validate(sample(0.))


def test_proposed_future_cannot_retire_measured_contact_history():
    measured = guard()
    proposed = measured.fork()
    proposed.validate(sample(.006))
    assert proposed.all_contacts_clear and not measured.all_contacts_clear
    measured.validate(sample(0.))
    with pytest.raises(ValueError, match='outside an active contact'):
        proposed.validate(sample(0.))


def test_reference_branch_uses_its_own_start_without_resetting_measured_history():
    measured = guard(-.001)
    measured.validate(sample(-.0005))
    reference = measured._reference_branch(sample(-.001))
    reference.validate(sample(-.0009))
    with pytest.raises(ValueError, match='deepened'):
        reference.validate(sample(-.00095))
    with pytest.raises(ValueError, match='deepened'):
        measured.validate(sample(-.0006))
    with pytest.raises(ValueError, match='deepened'):
        measured.fork().validate(sample(-.0006))


@pytest.mark.parametrize('change,match', [
    ('retired', 'outside an active contact'),
    ('penetration', '2 mm'),
    ('other', 'outside an active contact'),
    ('inventory', 'inventory'),
])
def test_reference_branch_preserves_collision_admissions(change, match):
    measured = guard()
    initial = sample()
    if change == 'retired':
        measured.validate(sample(.006))
    elif change == 'penetration':
        initial[CONTACT] = -.002000001
    elif change == 'other':
        initial[OTHER] = .004
    else:
        del initial[SELF]
    with pytest.raises(ValueError, match=match):
        measured._reference_branch(initial)


@pytest.mark.parametrize('pair', [OTHER, SELF])
def test_unrelated_scene_and_self_collisions_remain_checked(pair):
    value = guard()
    current = sample(.001)
    current[pair] = -.0001
    with pytest.raises(ValueError, match='outside an active contact'):
        value.validate(current)
    # A rejected sample cannot advance contact history or retire a contact.
    value.validate(sample(0.))
    assert not value.all_contacts_clear


def test_initial_unrelated_collision_refused():
    current = sample()
    current[OTHER] = 0.
    with pytest.raises(ValueError, match='undeclared'):
        UnilateralContactGuard(current, frozenset({CONTACT}))


def test_exact_contact_identity_must_resolve_and_capture_near_contact():
    with pytest.raises(ValueError, match='identities'):
        UnilateralContactGuard(sample(), frozenset({('other_robot', 'body')}))
    with pytest.raises(ValueError, match='near-contact'):
        guard(.01)


@pytest.mark.parametrize('change', ['omit_contact', 'omit_other', 'add_pair'])
def test_distance_inventory_cannot_change(change):
    current = sample(.001)
    if change == 'omit_contact':
        del current[CONTACT]
    elif change == 'omit_other':
        del current[OTHER]
    else:
        current[('another_finger', 'body')] = .1
    with pytest.raises(ValueError, match='inventory'):
        guard().validate(current)


@pytest.mark.parametrize('value', [float('nan'), float('inf'), True, '0.01'])
def test_nonfinite_or_nonnumeric_distance_refused(value):
    current = sample()
    current[OTHER] = value
    with pytest.raises(ValueError, match='finite'):
        guard().validate(current)


@pytest.mark.parametrize('clearance', [0., -.01, float('nan'), True])
def test_invalid_clearance_refused(clearance):
    with pytest.raises(ValueError, match='clearance'):
        UnilateralContactGuard(sample(), frozenset({CONTACT}), minimum_clearance_m=clearance)
