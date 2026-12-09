"""
01_forward_kinematics.py
Joint angles -> where is the gripper?

1. Builds every DH transform SYMBOLICALLY (sympy) so you can see the equations.
2. Evaluates them at the home pose.
3. Draws the arm in a few poses.
"""
import numpy as np
import sympy as sp
import matplotlib.pyplot as plt
import arm_model as am

# ---------------- 1. Symbolic FK ----------------
q = sp.symbols("q1:7")
d1, a2, d4, d6 = sp.symbols("d1 a2 d4 d6", positive=True)
dh_sym = [  # a, alpha, d, theta
    (0,  -sp.pi / 2, d1, q[0]),
    (a2,  0,         0,  q[1] - sp.pi / 2),
    (0,   sp.pi / 2, 0,  q[2] + sp.pi / 2),
    (0,  -sp.pi / 2, d4, q[3]),
    (0,   sp.pi / 2, 0,  q[4]),
    (0,   0,         d6, q[5]),
]


def A(a, alpha, d, theta):
    return sp.Matrix([
        [sp.cos(theta), -sp.sin(theta) * sp.cos(alpha),  sp.sin(theta) * sp.sin(alpha), a * sp.cos(theta)],
        [sp.sin(theta),  sp.cos(theta) * sp.cos(alpha), -sp.cos(theta) * sp.sin(alpha), a * sp.sin(theta)],
        [0,              sp.sin(alpha),                   sp.cos(alpha),                  d],
        [0, 0, 0, 1]])


print("DH table (standard convention)")
print(" i |   a   | alpha |   d   | theta")
for i, (a, al, d, th) in enumerate(dh_sym, 1):
    print(f" {i} | {str(a):5s} | {str(al):5s} | {str(d):5s} | {th}")

T = sp.eye(4)
for i, row in enumerate(dh_sym, 1):
    Ai = sp.simplify(A(*row))
    print(f"\nA{i} =")
    sp.pprint(Ai)
    T = T * Ai

# Position of the wrist centre only needs joints 1-3 (that is why IK is easy!)
T03 = sp.eye(4)
for row in dh_sym[:3]:
    T03 = T03 * A(*row)
pw = sp.simplify((T03 * sp.Matrix([0, 0, d4, 1]))[:3, 0])
print("\nWrist centre position (depends on q1, q2, q3 only):")
sp.pprint(pw)

p_tcp = sp.simplify(T[:3, 3])
print("\nTCP position p = [x, y, z]:")
sp.pprint(p_tcp)

# ---------------- 2. Numbers at home ----------------
T_home = am.fk(am.Q_HOME)
np.set_printoptions(precision=4, suppress=True)
print("\nHome joint angles [deg]:", np.degrees(am.Q_HOME))
print("T_0^6 at home:\n", T_home)
subs = {d1: am.D1, a2: am.A2, d4: am.D4, d6: am.D6, **{q[i]: am.Q_HOME[i] for i in range(6)}}
print("Symbolic result at home:", np.array(p_tcp.subs(subs).evalf(), dtype=float).ravel())

# ---------------- 3. Draw the arm ----------------
def draw(ax, qv, title):
    frames = am.fk_all(qv)
    pts = np.array([[0, 0, 0]] + [F[:3, 3] for F in frames])
    ax.plot(pts[:, 0], pts[:, 1], pts[:, 2], "-o", color="tab:orange", lw=4, ms=6)
    Tn = frames[-1]
    for k, c in enumerate(("r", "g", "b")):          # TCP axes: x red, y green, z blue
        e = Tn[:3, 3] + 0.06 * Tn[:3, k]
        ax.plot([Tn[0, 3], e[0]], [Tn[1, 3], e[1]], [Tn[2, 3], e[2]], c, lw=2)
    ax.set_xlim(-0.4, 0.5); ax.set_ylim(-0.45, 0.45); ax.set_zlim(0, 0.75)
    ax.set_xlabel("x"); ax.set_ylabel("y"); ax.set_zlabel("z")
    ax.set_title(title)


poses = {
    "zero (candle)": np.zeros(6),
    "home": am.Q_HOME,
    "q1=60, q2=40, q3=30 deg": np.radians([60, 40, 30, 0, 50, 0]),
}
fig = plt.figure(figsize=(14, 5))
for i, (name, qv) in enumerate(poses.items(), 1):
    draw(fig.add_subplot(1, 3, i, projection="3d"), qv, name)
plt.tight_layout()
plt.savefig("figures/01_fk_poses.png", dpi=120)
print("\nSaved figures/01_fk_poses.png")
