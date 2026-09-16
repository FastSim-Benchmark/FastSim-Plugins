"""Consume the public FastSim closure catalog, without legacy articulation fields."""

from types import SimpleNamespace

import pytest
from fastsim.api.scene import ArticulationDescriptor, JointDescriptor, PointClosureDescriptor
from fastsim.plugins.spi import PluginContractError

from fastsim_plugin_mission.plugin import MissionPlugin


def closure(name, entity, joints):
    return PointClosureDescriptor(
        name, entity, name, "base", "tip", (0.0, 0.0, 0.0), (0.0, 0.0, 0.0),
        "a" * 64, joints,
    )


@pytest.mark.parametrize(
    ("closures", "locks", "rejected"),
    [
        ((), (), False),
        ((closure("loop", "robot", ("j1",)),), ("axis1",), False),
        ((closure("loop", "robot", ("j1",)),), (), True),
        ((closure("one", "robot", ("j1",)), closure("two", "robot", ("j1", "j2"))),
         ("axis1", "axis2"), False),
        ((closure("one", "robot", ("j1",)), closure("two", "robot", ("j1", "j2"))),
         ("axis1",), True),
        ((closure("foreign", "other_robot", ("j1",)),), (), False),
    ],
)
def test_tree_holds_use_entity_scoped_public_closures(closures, locks, rejected):
    joints = tuple(
        JointDescriptor(key, name, parent, child, "revolute", "frame", (0.0, 0.0, 1.0),
                        "rad", None, None)
        for key, name, parent, child in (
            ("j1", "axis1", "base", "middle"), ("j2", "axis2", "middle", "tip"),
        )
    )
    articulation = ArticulationDescriptor("robot", joints)
    planning = SimpleNamespace(scene_catalog=SimpleNamespace(
        articulations=(articulation,), point_closures=closures,
    ))
    if rejected:
        with pytest.raises(PluginContractError, match="closed-loop joints"):
            MissionPlugin._validate_tree_holds(planning, "robot", locks)
    else:
        MissionPlugin._validate_tree_holds(planning, "robot", locks)
