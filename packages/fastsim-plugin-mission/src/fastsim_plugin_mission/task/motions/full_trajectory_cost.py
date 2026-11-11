"""Quadratic whole-path motion and optional soft initial-posture objectives."""
import numpy as np
from scipy import sparse


def trajectory_objective(names, start, knots, joint_motion, posture_weights):
    d = len(names)
    weights = np.sqrt([joint_motion.get(n, {}).get("weight", 1.0) for n in names])
    D1 = sparse.diags([-np.ones(knots-1), np.ones(knots-1)], [0, 1], shape=(knots-1, knots))
    D2 = sparse.diags([np.ones(knots-2), -2*np.ones(knots-2), np.ones(knots-2)], [0, 1, 2], shape=(knots-2, knots))
    W = sparse.diags(weights)
    L1, L2 = sparse.kron(D1, W), sparse.kron(D2, W)
    H = 0.02*(L1.T@L1) + 8*(L2.T@L2) + 1e-7*sparse.eye(knots*d)
    # Trapezoidal quadrature integrates a constant configuration cost exactly.
    quadrature = np.ones(knots)/(knots-1)
    quadrature[[0, -1]] *= 0.5
    diagonal = np.kron(quadrature, [posture_weights.get(n, 0.0) for n in names])
    reference = np.tile(start, knots)
    return (H+sparse.diags(diagonal)).tocsc(), -diagonal*reference
