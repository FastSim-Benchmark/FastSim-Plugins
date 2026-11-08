"""Behavioral tests for the added soft posture objective and its configuration."""
import unittest
import numpy as np
from fastsim_plugin_mission.task.motions.full_trajectory_cost import trajectory_objective
from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.config import WholeBodyQPConfig


class PostureObjectiveTests(unittest.TestCase):
    def test_nonzero_initial_posture_has_no_restoring_bias_towards_zero(self):
        start=np.array([0.8,-0.4]);H,g=trajectory_objective(['base','waist'],start,11,{}, {'waist':70.})
        q=np.tile(start,11)
        np.testing.assert_allclose(H@q+g,1e-7*q,atol=2e-13)

    def test_posture_cost_is_independent_of_sampling_density_and_spares_base(self):
        for knots in [5,61,121]:
            start=np.array([0.8,-0.4]);H0,g0=trajectory_objective(['base','waist'],start,knots,{},{});H,g=trajectory_objective(['base','waist'],start,knots,{}, {'waist':70.});q=np.tile(start,knots)
            def added(x):return .5*x@((H-H0)@x)+(g-g0)@x
            shifted=q+np.tile([0.,0.2],knots)
            self.assertAlmostEqual(added(shifted)-added(q),.5*70*.2**2,places=10)
            np.testing.assert_allclose((H-H0).toarray()[::2],0.,atol=0.)

    def test_invalid_and_mutable_configuration_is_rejected_or_frozen(self):
        for value in [-1.,True,float('nan'),float('inf')]:
            with self.assertRaises(ValueError):WholeBodyQPConfig('robot.urdf','tcp',full_trajectory_posture_weights={'waist':value})
        original={'waist':70.};cfg=WholeBodyQPConfig('robot.urdf','tcp',full_trajectory_posture_weights=original);original['waist']=0.
        self.assertEqual(cfg.full_trajectory_posture_weights['waist'],70.)
        with self.assertRaises(TypeError):cfg.full_trajectory_posture_weights['waist']=0.


if __name__=='__main__':unittest.main()
