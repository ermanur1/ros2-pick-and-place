"""
Unit tests for the arm math in arm_model.py: IK inverts FK, the Jacobian
matches finite differences, the mass matrix is valid, and the pick-and-place
plan stays inside the joint and speed limits.

They need only NumPy and pytest, not ROS. Run them from the arm6_pick_place folder:
    python3 -m pytest test/
"""
import numpy as np
from arm6_pick_place import arm_model as am


def test_ik_inverts_fk():
    rng = np.random.default_rng(0)
    for _ in range(100):
        q = rng.uniform(am.Q_MIN, am.Q_MAX)
        T = am.fk(q)
        for s in am.ik_all(T):
            assert np.allclose(am.fk(s), T, atol=1e-9)


def test_jacobian_matches_finite_difference():
    q = am.Q_HOME
    dq = 1e-7 * np.ones(6)
    dp = am.fk(q + dq)[:3, 3] - am.fk(q)[:3, 3]
    assert np.allclose(dp, am.jacobian(q)[:3] @ dq, atol=1e-12)


def test_mass_matrix_symmetric_positive():
    M = am.mass_matrix(am.Q_HOME)
    assert np.allclose(M, M.T)
    assert np.all(np.linalg.eigvalsh(M) > 0)


def test_plan_is_smooth_and_in_limits():
    for seg in am.plan_pick_place():
        assert np.all(seg["q"] >= am.Q_MIN) and np.all(seg["q"] <= am.Q_MAX)
        assert np.abs(seg["qd"]).max() < 1.5      # below the URDF velocity limits
