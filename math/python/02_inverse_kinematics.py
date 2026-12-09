"""
02_inverse_kinematics.py
Where should the gripper be? -> which joint angles?

Closed-form IK by kinematic decoupling (see docs/derivations.md, section 3):
  step 1  wrist centre  pw = p - d6 * z_tool
  step 2  q1, q2, q3 from pw (top view + law of cosines)
  step 3  q4, q5, q6 from R_3^6 = R_03^T R (ZYZ Euler angles)
One target pose gives up to 8 answers. We check every one with FK.
"""
import numpy as np
import matplotlib.pyplot as plt
import arm_model as am

np.set_printoptions(precision=4, suppress=True)
T_goal = am.pose(0.30, -0.15, am.GRASP_Z)        # the grasp pose above the pick stand
print("Target pose:\n", T_goal)

pw = T_goal[:3, 3] - am.D6 * T_goal[:3, 2]
print("Step 1 - wrist centre:", pw)

sols = am.ik_all(T_goal)
print(f"\nFound {len(sols)} solutions [deg]   (FK error, inside joint limits?)")
for i, s in enumerate(sols):
    err = np.abs(am.fk(s) - T_goal).max()
    print(f" {i}: {np.degrees(s).round(1)}   err={err:.1e}   limits ok={am.within_limits(s)}")

best = am.ik(T_goal)
print("\nChosen (closest to home):", np.degrees(best).round(2))

# Draw all solutions
fig = plt.figure(figsize=(16, 8))
for i, s in enumerate(sols):
    ax = fig.add_subplot(2, 4, i + 1, projection="3d")
    pts = np.array([[0, 0, 0]] + [F[:3, 3] for F in am.fk_all(s)])
    ax.plot(pts[:, 0], pts[:, 1], pts[:, 2], "-o", color="tab:green" if am.within_limits(s) else "tab:red", lw=3)
    ax.scatter(*T_goal[:3, 3], color="k", s=40)
    ax.set_xlim(-0.4, 0.4); ax.set_ylim(-0.4, 0.4); ax.set_zlim(0, 0.6)
    ax.set_title(f"sol {i}" + ("" if am.within_limits(s) else " (outside limits)"), fontsize=9)
plt.tight_layout()
plt.savefig("figures/02_ik_solutions.png", dpi=110)
print("Saved figures/02_ik_solutions.png")
