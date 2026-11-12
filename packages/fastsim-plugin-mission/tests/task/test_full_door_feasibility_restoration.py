import numpy as np
import pytest
from scipy import sparse
from fastsim_plugin_mission.task.motions.full_door_trajectory import bounded_collision_step


def solve(bound, radius=.12, second=None):
    C=sparse.csc_matrix([[1.]] if second is None else [[1.],[-1.]])
    return bounded_collision_step(sparse.eye(1,format='csc'),np.array([0.]),
                                  np.array([-radius]),np.array([radius]),C,
                                  np.array([bound] if second is None else [bound,second]))


def test_deep_overlap_is_repaired_over_multiple_bounded_steps():
    x,info=solve(.215)
    assert x[0] == pytest.approx(.12,abs=2e-6)
    assert info['linearized_remaining_violation_m'] == pytest.approx(.095,abs=2e-6)
    y,info=solve(.215-x[0])
    assert info is None
    assert x[0]+y[0] >= .215-2e-6


def test_feasible_clearance_stays_a_hard_constraint():
    x,info=solve(.07)
    assert info is None
    assert x[0] == pytest.approx(.07,abs=2e-6)


def test_restoration_does_not_relax_a_currently_clear_obstacle():
    x,info=solve(.215,second=-.04)
    assert x[0] <= .04+2e-6
    assert info['linearized_remaining_violation_m'] >= .175-2e-6


def test_immovable_collision_retains_violation_instead_of_claiming_feasibility():
    x,info=solve(.215,radius=0.)
    assert abs(x[0])<2e-6
    assert info['linearized_remaining_violation_m']>.214
