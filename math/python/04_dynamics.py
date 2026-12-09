"""
04_dynamics.py
Which torques do the motors need?     tau = M(q) qdd + C(q, qd) qd + g(q)

  M(q)  mass (inertia) matrix: 6x6, symmetric, positive definite
  C     Coriolis / centrifugal terms (from the Christoffel symbols of M)
  g(q)  gravity torques (derivative of the potential energy)
"""
import numpy as np
import matplotlib.pyplot as plt
import arm_model as am

np.set_printoptions(precision=4, suppress=True)
q = am.Q_HOME

M = am.mass_matrix(q)
print("M(home) [kg m^2] =\n", M)
print("Symmetric?        ", np.allclose(M, M.T))
print("Eigenvalues (>0):  ", np.linalg.eigvalsh(M))

g = am.gravity_vector(q)
print("\nGravity torques at home [N m]:", g)

qd = np.array([0.5, 0.3, -0.4, 0.2, 0.1, 0.0])
C = am.coriolis_matrix(q, qd)
Mdot = sum((am.mass_matrix(q + 1e-6 * e) - am.mass_matrix(q - 1e-6 * e)) / 2e-6 * qd[i]
           for i, e in enumerate(np.eye(6)))
N = Mdot - 2 * C
print("\nProperty check: Mdot - 2C is skew-symmetric ->", np.allclose(N, -N.T, atol=1e-6))

total_mass = sum(m for _, m, _, _ in am.LINKS)
print(f"Moving mass of the arm: {total_mass:.2f} kg")

# Gravity torque on the shoulder (joint 2) as the arm leans forward
q2s = np.linspace(-1.5, 1.5, 100)
tau2 = []
for a in q2s:
    qq = q.copy(); qq[1] = a
    tau2.append(am.gravity_vector(qq)[1])
plt.figure(figsize=(6, 4))
plt.plot(np.degrees(q2s), tau2)
plt.axhline(0, color="k", lw=0.5)
plt.xlabel("q2 shoulder [deg]"); plt.ylabel("gravity torque on joint 2 [N m]")
plt.title("Holding the arm up costs the most when it leans forward")
plt.grid(alpha=0.3); plt.tight_layout()
plt.savefig("figures/04_gravity_joint2.png", dpi=120)
print("Saved figures/04_gravity_joint2.png")
