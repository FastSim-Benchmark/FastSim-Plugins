from types import SimpleNamespace

import pytest

from fastsim_plugin_mission.task.unisolver.backends.curobo.backend import CuroboBackend
from fastsim_plugin_mission.task.unisolver.backends.curobo.config import CuroboConfig
from fastsim_plugin_mission.task.unisolver.core.collision_world import CollisionFilter


def collision(name, membership):
    return SimpleNamespace(collision_id=name, collision_filter=membership)


def backend_fixture(mixed=False):
    plug = CollisionFilter("plug", ("table", "robot"))
    cable = CollisionFilter("cable", ("table", "robot"))
    table = CollisionFilter("table", ("plug", "cable", "robot"))
    parts = [collision("plug-shape", plug)]
    if mixed:
        parts.append(collision("unfiltered", None))

    def obj(name, shapes):
        return SimpleNamespace(object_id=name, links=[SimpleNamespace(collisions=shapes)])

    backend = CuroboBackend.__new__(CuroboBackend)
    backend.config = CuroboConfig(robot_config={}, preserve_authored_payload_collision_filters=True)
    backend.robot_config = {}
    backend._payload_fits = {}
    backend._arm_planning_context = SimpleNamespace(
        attachments=SimpleNamespace(attachments=[SimpleNamespace(object_id="plug", robot_link="tool")]),
        collision_world=SimpleNamespace(
            objects=[
                obj("plug", parts),
                obj("cable", [collision("cable-shape", cable)]),
                obj("table", [collision("table-shape", table)]),
            ]
        ),
    )
    updates = []
    solver = SimpleNamespace(
        attachment_manager=SimpleNamespace(
            update=lambda: None,
            detach=lambda: None,
            kinematics_params=SimpleNamespace(get_sphere_index_from_link_name=lambda name: [7, 8]),
        ),
        scene_collision_checker=SimpleNamespace(get_obstacle_names=lambda: ["cable-shape", "table-shape"]),
        set_collision_pair_filters=updates.append,
    )
    return backend, solver, updates


def test_payload_only_and_clear_on_release():
    backend, solver, updates = backend_fixture()
    backend._sync_motion_collision_filters(solver)
    assert updates == [{"cable-shape": (7, 8)}]
    backend._arm_planning_context.attachments.attachments = []
    backend._sync_motion_collision_filters(solver)
    assert updates[-1] == {}


@pytest.mark.parametrize("enabled", [None, False])
def test_default_policy_keeps_authored_filters_out_of_existing_plans(enabled):
    backend, solver, updates = backend_fixture()
    options = {} if enabled is None else {"preserve_authored_payload_collision_filters": enabled}
    backend.config = CuroboConfig(robot_config={}, **options)
    # Existing planners need no new filter API when this option is omitted.
    del solver.set_collision_pair_filters
    backend._sync_motion_collision_filters(solver)
    assert updates == []


@pytest.mark.parametrize("value", [None, 0, 1, "true", (), {}])
def test_filter_option_rejects_non_boolean_values(value):
    with pytest.raises(TypeError, match="preserve_authored_payload_collision_filters"):
        CuroboConfig(robot_config={}, preserve_authored_payload_collision_filters=value)


def test_compound_member_filter_does_not_exempt_other_members_from_world_collision():
    from fastsim_plugin_mission.task.unisolver.backends.curobo.backend import _CompoundSphereFit

    backend, solver, updates = backend_fixture()
    backend._payload_fits = {"attached_object": _CompoundSphereFit((
        SimpleNamespace(object_id="plug", spheres_link=((0., 0., 0., .01),) * 2),
        SimpleNamespace(object_id="phone", spheres_link=((0., 0., 0., .01),) * 2),
    ), ((0., 0., 0., .01),) * 4)}
    solver.attachment_manager.kinematics_params.get_sphere_index_from_link_name = lambda _: [7, 8, 9, 10]
    backend._sync_motion_collision_filters(solver)
    assert updates == [{"cable-shape": (7, 8)}]


def test_missing_interface_fails_closed():
    backend, solver, _ = backend_fixture()
    del solver.set_collision_pair_filters
    with pytest.raises(Exception, match=r"public.*MotionPlanner"):
        backend._sync_motion_collision_filters(solver)


def test_mixed_fit_cannot_exempt_unfiltered_geometry():
    backend, solver, updates = backend_fixture(mixed=True)
    with pytest.raises(Exception, match="different authored collision filters"):
        backend._sync_motion_collision_filters(solver)
    assert updates == []


def test_object_fit_budget_preserves_capacity_and_rim_bound():
    from fastsim_plugin_mission.task.unisolver.backends.curobo.config import CuroboConfig

    kwargs = dict(robot_config={}, attached_object_sphere_budget=512,
                  attached_object_sphere_fit_type="bounded",
                  attached_object_max_protrusion_m=.001,
                  attached_object_sphere_fit_overrides={"phone": "rim"},
                  attached_object_sphere_budget_overrides={"phone": 40})
    config = CuroboConfig(**kwargs)
    backend = CuroboBackend.__new__(CuroboBackend)
    backend.config = config
    assert backend._attachment_fit_policy_key("phone")[1] == 40
    assert backend._attachment_fit_policy_key("plug")[1] == 512
    with pytest.raises(TypeError):
        config.attached_object_sphere_budget_overrides["phone"] = 30
    for value in (0, True, 51, 513, 40.0):
        with pytest.raises((TypeError, ValueError)):
            CuroboConfig(**{**kwargs, "attached_object_sphere_budget_overrides": {"phone": value}})
    with pytest.raises(ValueError, match="rim"):
        CuroboConfig(**{**kwargs, "attached_object_sphere_budget_overrides": {}})
