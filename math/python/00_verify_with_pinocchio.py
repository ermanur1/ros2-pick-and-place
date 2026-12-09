"""
00_verify_with_pinocchio.py - Check our hand-written math against an independent library.

Pinocchio reads the URDF directly and computes FK, Jacobian, mass matrix and
inverse dynamics on its own. If our DH-based math matches it, the DH table and
the URDF describe the same robot.

  pip install pin        (optional - only needed for this check)
  python3 00_verify_with_pinocchio.py ../../arm6.urdf
"""
import sys
import numpy as np
import pinocchio as pin
import arm_model as am

urdf = sys.argv[1] if len(sys.argv) > 1 else "../../arm6.urdf"
model = pin.buildModelFromUrdf(urdf)
data = model.createData()
tcp = model.getFrameId("tcp")
print("Pinocchio joints:", [n for n in model.names][1:])

rng = np.random.default_rng(0)
worst = dict(fk=0, ik=0, jac=0, M=0, g=0, tau=0)
for _ in range(200):
    q6 = rng.uniform(am.Q_MIN, am.Q_MAX)
    q = np.concatenate([q6, [am.FINGER_Q, am.FINGER_Q]])   # 6 arm joints + 2 fingers

    # Forward kinematics
    pin.framesForwardKinematics(model, data, q)
    T_pin = data.oMf[tcp].homogeneous
    worst["fk"] = max(worst["fk"], np.abs(T_pin - am.fk(q6)).max())

    # Inverse kinematics: every solution must reproduce the pose
    for qs in am.ik_all(am.fk(q6)):
        worst["ik"] = max(worst["ik"], np.abs(am.fk(qs) - am.fk(q6)).max())

    # Jacobian (world-aligned axes at the TCP)
    J_pin = pin.computeFrameJacobian(model, data, q, tcp, pin.LOCAL_WORLD_ALIGNED)[:, :6]
    worst["jac"] = max(worst["jac"], np.abs(J_pin - am.jacobian(q6)).max())

    # Mass matrix (fingers locked -> top-left 6x6 block)
    M_pin = pin.crba(model, data, q)
    M_pin = np.triu(M_pin) + np.triu(M_pin, 1).T
    worst["M"] = max(worst["M"], np.abs(M_pin[:6, :6] - am.mass_matrix(q6)).max())

    # Gravity and full inverse dynamics
    g_pin = pin.computeGeneralizedGravity(model, data, q)[:6]
    worst["g"] = max(worst["g"], np.abs(g_pin - am.gravity_vector(q6)).max())
    qd = np.concatenate([rng.uniform(-1, 1, 6), [0, 0]])
    qdd = np.concatenate([rng.uniform(-2, 2, 6), [0, 0]])
    tau_pin = pin.rnea(model, data, q, qd, qdd)[:6]
    worst["tau"] = max(worst["tau"], np.abs(tau_pin - am.inverse_dynamics(q6, qd[:6], qdd[:6])).max())

print("Largest difference over 200 random poses:")
for k, v in worst.items():
    print(f"  {k:4s}: {v:.2e}   {'OK' if v < 1e-5 else 'MISMATCH'}")
