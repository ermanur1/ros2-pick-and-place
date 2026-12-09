"""
03_jacobian.py
How do joint SPEEDS turn into gripper SPEED?   [v; w] = J(q) qdot

1. Symbolic position Jacobian of the wrist centre (3x3, joints 1-3).
2. Singularities: where det(J) = 0, the arm loses a direction of motion.
3. Numeric 6x6 Jacobian at home, checked with a finite-difference test.
4. Manipulability map.
"""
import numpy as np
import sympy as sp
import matplotlib.pyplot as plt
import arm_model as am

np.set_printoptions(precision=4, suppress=True)

# ---------------- 1. Symbolic (arm part) ----------------
q1, q2, q3 = sp.symbols("q1 q2 q3")
a2, d1, d4 = sp.symbols("a2 d1 d4", positive=True)
# Wrist centre from 01_forward_kinematics.py (angles from vertical):
r = a2 * sp.sin(q2) + d4 * sp.sin(q2 + q3)
pw = sp.Matrix([r * sp.cos(q1), r * sp.sin(q1), d1 + a2 * sp.cos(q2) + d4 * sp.cos(q2 + q3)])
Jw = sp.simplify(pw.jacobian([q1, q2, q3]))
print("Wrist-centre Jacobian d(pw)/d(q1,q2,q3):")
sp.pprint(Jw)
detJ = sp.factor(sp.simplify(Jw.det()))
print("\ndet =", detJ)
print("""
Singular (det = 0) when:
  * sin(q3) = 0                          -> ELBOW singularity (arm fully stretched or folded)
  * a2 sin(q2) + d4 sin(q2+q3) = 0       -> SHOULDER singularity (wrist centre on the q1 axis)
and for the full 6x6 Jacobian also when
  * sin(q5) = 0                          -> WRIST singularity (axes 4 and 6 line up)
""")

# ---------------- 2. Numeric 6x6 at home ----------------
J = am.jacobian(am.Q_HOME)
print("J(home) =\n", J)
print("det J(home) =", np.linalg.det(J))

# Check: move a tiny bit, compare FK change with J * dq
dq = 1e-6 * np.random.default_rng(1).normal(size=6)
dp = am.fk(am.Q_HOME + dq)[:3, 3] - am.fk(am.Q_HOME)[:3, 3]
print("Finite-difference check of linear part, error =", np.abs(dp - J[:3] @ dq).max())

# Example: what joint speeds give 5 cm/s straight down?
v = np.array([0, 0, -0.05, 0, 0, 0])
print("Joint speeds for 5 cm/s down [rad/s]:", np.linalg.solve(J, v))

# ---------------- 3. Manipulability map ----------------
q3s = np.linspace(-2.4, 2.4, 121)
q5s = np.linspace(-2.1, 2.1, 121)
W = np.zeros((len(q5s), len(q3s)))
for i, a in enumerate(q5s):
    for j, b in enumerate(q3s):
        qq = am.Q_HOME.copy(); qq[2] = b; qq[4] = a
        W[i, j] = am.manipulability(qq)
plt.figure(figsize=(7, 5))
plt.contourf(np.degrees(q3s), np.degrees(q5s), W, 30, cmap="viridis")
plt.colorbar(label="manipulability  sqrt(det(J J^T))")
plt.xlabel("q3 elbow [deg]"); plt.ylabel("q5 wrist [deg]")
plt.title("Dark lines = singularities (q3 = 0, q5 = 0)")
plt.tight_layout(); plt.savefig("figures/03_manipulability.png", dpi=120)
print("Saved figures/03_manipulability.png")
