"""
05_trajectory.py
The full pick-and-place motion:

  home -> above pick (joint move) -> down -> grip -> lift -> carry in a STRAIGHT LINE
       -> lower -> release -> retreat -> home

Straight-line segments: p(t) = p0 + s(t) (p1 - p0), with the quintic s(t), then IK
at every 10 ms sample. Afterwards we compute the motor torques with the dynamics
from 04 and save everything to trajectory.csv (MATLAB can load it too).
"""
import numpy as np
import matplotlib.pyplot as plt
import arm_model as am

segs = am.plan_pick_place(dt=0.01)

# Stitch the segments into one timeline
t0, T, Q, QD, QDD, P, G, names = 0.0, [], [], [], [], [], [], []
for s in segs:
    T.append(s["t"] + t0); Q.append(s["q"]); QD.append(s["qd"]); QDD.append(s["qdd"])
    P.append(s["p"]); G.append(np.full(len(s["t"]), s["gripper"]))
    names.append((t0, s["name"]))
    t0 += s["t"][-1]
T, Q, QD, QDD, P, G = map(np.concatenate, (T, Q, QD, QDD, P, G))

TAU = np.array([am.inverse_dynamics(q, qd, qdd) for q, qd, qdd in zip(Q[::5], QD[::5], QDD[::5])])

# Check that the "linear" segments really are straight lines
for s in segs:
    p = s["p"]; d = p[-1] - p[0]
    if np.linalg.norm(d) > 0 and s["name"] not in ("home -> above pick", "back home"):
        off = np.linalg.norm(np.cross(p - p[0], d / np.linalg.norm(d)), axis=1).max()
        print(f"{s['name']:20s} max distance from the straight line: {off * 1000:.4f} mm")

print(f"Total time {T[-1]:.1f} s, peak joint speed {np.abs(QD).max():.2f} rad/s, "
      f"peak torque {np.abs(TAU).max():.2f} N m")

np.savetxt("trajectory.csv", np.column_stack([T, Q, QD, G]), delimiter=",",
           header="t,q1,q2,q3,q4,q5,q6,qd1,qd2,qd3,qd4,qd5,qd6,gripper", comments="", fmt="%.6f")
print("Saved trajectory.csv")

# ---------------- plots ----------------
fig = plt.figure(figsize=(14, 10))
ax = fig.add_subplot(2, 2, 1, projection="3d")
ax.plot(P[:, 0], P[:, 1], P[:, 2], "b")
for xy, c in ((am.PICK_XY, "g"), (am.PLACE_XY, "r")):
    ax.scatter(*xy, am.GRASP_Z, color=c, s=80)
for qv in (am.Q_HOME, Q[len(Q) // 3]):
    pts = np.array([[0, 0, 0]] + [F[:3, 3] for F in am.fk_all(qv)])
    ax.plot(pts[:, 0], pts[:, 1], pts[:, 2], "-o", color="tab:orange", alpha=0.6)
ax.set_title("TCP path (green = pick, red = place)")
ax.set_xlabel("x"); ax.set_ylabel("y"); ax.set_zlabel("z")

for k, (data, label) in enumerate(((Q, "joint angle [rad]"), (QD, "joint speed [rad/s]")), 2):
    a = fig.add_subplot(2, 2, k)
    for j in range(6):
        a.plot(T, data[:, j], label=f"q{j + 1}")
    for ts, _ in names:
        a.axvline(ts, color="gray", lw=0.5, ls="--")
    a.set_xlabel("t [s]"); a.set_ylabel(label); a.legend(ncol=3, fontsize=8); a.grid(alpha=0.3)

a = fig.add_subplot(2, 2, 4)
for j in range(6):
    a.plot(T[::5], TAU[:, j], label=f"tau{j + 1}")
a.set_xlabel("t [s]"); a.set_ylabel("motor torque [N m]"); a.legend(ncol=3, fontsize=8); a.grid(alpha=0.3)
a.set_title("tau = M qdd + C qd + g")
plt.tight_layout()
plt.savefig("figures/05_trajectory.png", dpi=110)
print("Saved figures/05_trajectory.png")
