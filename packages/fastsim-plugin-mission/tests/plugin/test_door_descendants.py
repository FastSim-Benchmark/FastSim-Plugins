from types import SimpleNamespace as NS
import numpy as np
import pinocchio as pin
import pytest
from fastsim.plugins import PluginContractError
from fastsim_plugin_mission._door_descendants import DoorDescendantGuard


def twist(v, w):
    return NS(frame_id='world', linear_m_s=np.asarray(v), angular_rad_s=np.asarray(w))


def test_world_motion_is_inherited_but_independent_motion_and_drift_fail():
    guard=DoorDescendantGuard(NS(alignment_tolerance_m=.002, alignment_tolerance_rad=.01))
    parent=pin.SE3.Identity();child=pin.SE3(np.eye(3),np.array([.5,0.,0.]))
    pt=twist([0,0,0],[0,0,.1]);ct=twist([0,.05,0],[0,0,.1])
    guard.observe('knob',parent,child,pt,ct)
    transform=pin.SE3(pin.exp3(np.array([0.,0.,.5])),np.array([.2,-.2,0.]))
    newparent=transform*parent;newchild=transform*child
    guard.observe('knob',newparent,newchild,pt,twist(transform.rotation@ct.linear_m_s,pt.angular_rad_s))
    with pytest.raises(PluginContractError,match='moves independently'):
        guard.observe('knob',parent,child,pt,twist([0,.06,0],[0,0,.1]))
    child.translation[0]+=.003
    with pytest.raises(PluginContractError,match='changed its relative pose'):
        guard.observe('knob',parent,child,pt,twist([0,.0503,0],[0,0,.1]))
