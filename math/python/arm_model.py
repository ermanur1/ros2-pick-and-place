"""
arm_model.py  -  All the math for the ARM6 robot in one place.

Every function here is written to be READ, not just run. The order follows the
course: DH -> forward kinematics -> inverse kinematics -> Jacobian ->
mass matrix / dynamics -> trajectories.

Units: metres, radians, kilograms, seconds.
The same numbers are in the URDF (ros2_ws/src/arm6_description/urdf/arm6.urdf.xacro)
and in MATLAB (math/matlab/arm6_params.m).

This file is copied into the ROS 2 package arm6_pick_place, so the robot in
Gazebo is driven by exactly this code.
"""
import numpy as np

# ----------------------------------------------------------------------------
# 1. Geometry
# ----------------------------------------------------------------------------
D1 = 0.20   # ground -> shoulder axis
A2 = 0.25   # shoulder -> elbow
D4 = 0.22   # elbow -> wrist centre
D6 = 0.13   # wrist centre -> tool centre point (TCP)

# Joint limits [rad] (same as URDF)
Q_MIN = np.array([-np.pi, -1.9, -2.4, -np.pi, -2.1, -np.pi])
Q_MAX = np.array([ np.pi,  1.9,  2.4,  np.pi,  2.1,  np.pi])

# Home pose: elbow bent, gripper pointing straight down (q2 + q3 + q5 = pi)
Q_HOME = np.array([0.0, 0.2, 1.3, 0.0, np.pi - 1.5, 0.0])

# Standard (Denavit-Hartenberg) table. One row per joint:
#            a      alpha        d     theta_offset
DH = np.array([
    [0.0,  -np.pi/2,   D1,   0.0      ],   # 1  base yaw
    [A2,    0.0,       0.0, -np.pi/2  ],   # 2  shoulder pitch
    [0.0,   np.pi/2,   0.0,  np.pi/2  ],   # 3  elbow pitch
    [0.0,  -np.pi/2,   D4,   0.0      ],   # 4  forearm roll
    [0.0,   np.pi/2,   0.0,  0.0      ],   # 5  wrist pitch
    [0.0,   0.0,       D6,   0.0      ],   # 6  tool roll
])
# theta_i = q_i + theta_offset_i. The offsets make q = 0 the straight-up pose,
# exactly like the URDF.


# ----------------------------------------------------------------------------
# 2. Forward kinematics
# ----------------------------------------------------------------------------
def dh_transform(a, alpha, d, theta):
    """One DH step: Rot_z(theta) * Trans_z(d) * Trans_x(a) * Rot_x(alpha)."""
    ct, st = np.cos(theta), np.sin(theta)
    ca, sa = np.cos(alpha), np.sin(alpha)
    return np.array([
        [ct, -st * ca,  st * sa, a * ct],
        [st,  ct * ca, -ct * sa, a * st],
        [0.0,      sa,       ca,      d],
        [0.0,     0.0,      0.0,    1.0],
    ])


def fk_all(q):
    """Return [T_0^0, T_0^1, ..., T_0^6]: the pose of every DH frame in the base frame."""
    T = np.eye(4)
    frames = [T.copy()]
    for i in range(6):
        a, alpha, d, off = DH[i]
        T = T @ dh_transform(a, alpha, d, q[i] + off)
        frames.append(T.copy())
    return frames


def fk(q):
    """Pose of the TCP (4x4 homogeneous matrix) for joint angles q."""
    return fk_all(q)[-1]


# ----------------------------------------------------------------------------
# 3. Inverse kinematics (closed form, "kinematic decoupling")
# ----------------------------------------------------------------------------
def rot_z(t):
    c, s = np.cos(t), np.sin(t)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def rot_y(t):
    c, s = np.cos(t), np.sin(t)
    return np.array([[c, 0, s], [0, 1.0, 0], [-s, 0, c]])


def wrap(a):
    """Wrap an angle to [-pi, pi]."""
    return (a + np.pi) % (2 * np.pi) - np.pi


def ik_all(T):
    """
    All closed-form solutions for a desired TCP pose T (4x4).

    Idea: because joints 4, 5, 6 meet in one point (the wrist centre), we can
      (a) find the wrist centre, which only depends on q1, q2, q3  -> position problem
      (b) find q4, q5, q6 from the remaining rotation              -> orientation problem

    Returns a list of up to 8 solutions (2 shoulder x 2 elbow x 2 wrist).
    """
    R, p = T[:3, :3], T[:3, 3]
    pw = p - D6 * R[:, 2]                     # (a) wrist centre
    sols = []

    for shoulder in (+1, -1):                 # +1: facing the target, -1: reaching over the back
        q1 = np.arctan2(shoulder * pw[1], shoulder * pw[0])
        r = shoulder * np.hypot(pw[0], pw[1])  # horizontal distance (signed)
        s = pw[2] - D1                         # height above the shoulder

        # Planar 2-link arm (law of cosines). Angles are measured from vertical.
        c3 = (r * r + s * s - A2 * A2 - D4 * D4) / (2 * A2 * D4)
        if abs(c3) > 1.0:
            continue                           # target out of reach
        for elbow in (+1, -1):
            q3 = np.arctan2(elbow * np.sqrt(1 - c3 * c3), c3)
            q2 = np.arctan2(r, s) - np.arctan2(D4 * np.sin(q3), A2 + D4 * np.cos(q3))

            # (b) orientation: R = Rz(q1) Ry(q2+q3) * Rz(q4) Ry(q5) Rz(q6)
            R3 = rot_z(q1) @ rot_y(q2 + q3)
            Rw = R3.T @ R                      # what the wrist must do (ZYZ Euler angles)
            c5 = np.clip(Rw[2, 2], -1.0, 1.0)
            for wrist in (+1, -1):
                q5 = wrist * np.arccos(c5)
                if abs(np.sin(q5)) < 1e-9:     # wrist singularity: q4 and q6 do the same thing
                    q4 = 0.0
                    q6 = np.arctan2(Rw[1, 0], Rw[0, 0]) if c5 > 0 else np.arctan2(-Rw[1, 0], -Rw[0, 0])
                else:
                    q4 = np.arctan2(wrist * Rw[1, 2], wrist * Rw[0, 2])
                    q6 = np.arctan2(wrist * Rw[2, 1], -wrist * Rw[2, 0])
                sols.append(wrap(np.array([q1, q2, q3, q4, q5, q6])))
    return sols


def within_limits(q, margin=0.0):
    return bool(np.all(q >= Q_MIN + margin) and np.all(q <= Q_MAX - margin))


def ik(T, q_near=None):
    """The valid IK solution closest to q_near (default: home). None if unreachable."""
    if q_near is None:
        q_near = Q_HOME
    best, best_cost = None, np.inf
    for q in ik_all(T):
        # angles are periodic: pick the copy (q +/- 2pi) closest to q_near for joints 1,4,6
        for j in (0, 3, 5):
            q[j] = q_near[j] + wrap(q[j] - q_near[j])
        if not within_limits(q):
            continue
        cost = np.sum((q - q_near) ** 2)
        if cost < best_cost:
            best, best_cost = q, cost
    return best


# ----------------------------------------------------------------------------
# 4. Jacobian  (geometric, base frame)
# ----------------------------------------------------------------------------
def jacobian(q):
    """
    6x6 geometric Jacobian of the TCP:  [v; w] = J(q) * qdot
    Column i (revolute joint): Jv_i = z_{i-1} x (p_tcp - o_{i-1}),  Jw_i = z_{i-1}
    """
    frames = fk_all(q)
    p_e = frames[-1][:3, 3]
    J = np.zeros((6, 6))
    for i in range(6):
        z = frames[i][:3, 2]
        o = frames[i][:3, 3]
        J[:3, i] = np.cross(z, p_e - o)
        J[3:, i] = z
    return J


def manipulability(q):
    """Yoshikawa measure sqrt(det(J J^T)). Goes to 0 at a singularity."""
    J = jacobian(q)
    return float(np.sqrt(max(np.linalg.det(J @ J.T), 0.0)))


# ----------------------------------------------------------------------------
# 5. Dynamics: mass matrix M(q), Coriolis C(q, qd), gravity g(q)
# ----------------------------------------------------------------------------
# Every moving link, as described in the URDF:
#   (attached to joint k, mass, COM in that joint's URDF frame, inertia diag at COM)
# The URDF joint frames all line up with the world when q = 0, so we describe them with a
# simple chain: origin offsets along z and the joint axes.
def _cyl(m, r, h):
    return np.array([m * (3 * r * r + h * h) / 12, m * (3 * r * r + h * h) / 12, m * r * r / 2])


def _box(m, x, y, z):
    return np.array([m * (y * y + z * z) / 12, m * (x * x + z * z) / 12, m * (x * x + y * y) / 12])


# URDF chain: joint origin offset (in parent joint frame) and axis
URDF_JOINTS = [
    (np.array([0, 0, 0.06]), np.array([0, 0, 1.0])),   # joint1
    (np.array([0, 0, D1 - 0.06]), np.array([0, 1.0, 0])),  # joint2
    (np.array([0, 0, A2]), np.array([0, 1.0, 0])),     # joint3
    (np.array([0, 0, 0.12]), np.array([0, 0, 1.0])),   # joint4
    (np.array([0, 0, D4 - 0.12]), np.array([0, 1.0, 0])),  # joint5
    (np.array([0, 0, 0.05]), np.array([0, 0, 1.0])),   # joint6
]
FINGER_Q = 0.02  # finger position used for the dynamics (holding a 4 cm cube)

# (joint index it moves with, mass, COM in that joint frame, principal inertias)
LINKS = [
    (0, 1.20, np.array([0, 0, 0.07]),  _cyl(1.20, 0.07, 0.14)),
    (1, 1.00, np.array([0, 0, A2 / 2]), _box(1.00, 0.05, 0.06, A2)),
    (2, 0.50, np.array([0, 0, 0.06]),  _cyl(0.50, 0.035, 0.12)),
    (3, 0.35, np.array([0, 0, 0.05]),  _cyl(0.35, 0.03, 0.10)),
    (4, 0.25, np.array([0, 0, 0.025]), _cyl(0.25, 0.028, 0.05)),
    (5, 0.08, np.array([0, 0, 0.01]),  _cyl(0.08, 0.03, 0.02)),
    (5, 0.12, np.array([0, 0, 0.02 + 0.015]), _box(0.12, 0.04, 0.11, 0.03)),               # palm
    (5, 0.03, np.array([0, +FINGER_Q + 0.006, 0.02 + 0.03 + 0.03]), _box(0.03, 0.02, 0.012, 0.06)),  # left finger
    (5, 0.03, np.array([0, -FINGER_Q - 0.006, 0.02 + 0.03 + 0.03]), _box(0.03, 0.02, 0.012, 0.06)),  # right finger
]
GRAVITY = np.array([0, 0, -9.81])


def _axis_angle(axis, t):
    axis = axis / np.linalg.norm(axis)
    K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + np.sin(t) * K + (1 - np.cos(t)) * K @ K


def urdf_joint_frames(q):
    """World pose (R, p) of each URDF joint frame (after its rotation) and its world axis."""
    R, p = np.eye(3), np.zeros(3)
    out = []
    for i, (off, ax) in enumerate(URDF_JOINTS):
        p = p + R @ off
        axis_w = R @ ax
        R = R @ _axis_angle(ax, q[i])
        out.append((R.copy(), p.copy(), axis_w))
    return out


def mass_matrix(q):
    """
    M(q) = sum over links of  m Jv_c^T Jv_c  +  Jw^T (R I R^T) Jw
    where Jv_c, Jw are the Jacobians of that link's centre of mass.
    """
    jf = urdf_joint_frames(q)
    M = np.zeros((6, 6))
    for k, m, c_local, I_diag in LINKS:
        Rk, pk, _ = jf[k]
        pc = pk + Rk @ c_local                       # COM in world
        Jv, Jw = np.zeros((3, 6)), np.zeros((3, 6))
        for j in range(k + 1):                       # only joints before this link move it
            _, pj, zj = jf[j]
            Jv[:, j] = np.cross(zj, pc - pj)
            Jw[:, j] = zj
        I_w = Rk @ np.diag(I_diag) @ Rk.T
        M += m * Jv.T @ Jv + Jw.T @ I_w @ Jw
    return M


def potential_energy(q):
    jf = urdf_joint_frames(q)
    return sum(-m * GRAVITY @ (jf[k][1] + jf[k][0] @ c) for k, m, c, _ in LINKS)


def gravity_vector(q, h=1e-6):
    """g(q) = dP/dq (numerical derivative of the potential energy)."""
    g = np.zeros(6)
    for i in range(6):
        e = np.zeros(6); e[i] = h
        g[i] = (potential_energy(q + e) - potential_energy(q - e)) / (2 * h)
    return g


def coriolis_matrix(q, qd, h=1e-6):
    """C(q, qd) from Christoffel symbols: c_kj = sum_i 0.5 (dM_kj/dq_i + dM_ki/dq_j - dM_ij/dq_k) qd_i"""
    dM = np.zeros((6, 6, 6))                         # dM[i] = dM/dq_i
    for i in range(6):
        e = np.zeros(6); e[i] = h
        dM[i] = (mass_matrix(q + e) - mass_matrix(q - e)) / (2 * h)
    C = np.zeros((6, 6))
    for k in range(6):
        for j in range(6):
            C[k, j] = sum(0.5 * (dM[i][k, j] + dM[j][k, i] - dM[k][i, j]) * qd[i] for i in range(6))
    return C


def inverse_dynamics(q, qd, qdd):
    """Joint torques needed:  tau = M(q) qdd + C(q, qd) qd + g(q)"""
    return mass_matrix(q) @ qdd + coriolis_matrix(q, qd) @ qd + gravity_vector(q)


# ----------------------------------------------------------------------------
# 6. Trajectories
# ----------------------------------------------------------------------------
def quintic(T_total, t):
    """
    Smooth 0 -> 1 time scaling s(t) with zero velocity AND zero acceleration at both ends:
        s = 10 tau^3 - 15 tau^4 + 6 tau^5,   tau = t / T
    Returns s, ds/dt, d2s/dt2.
    """
    tau = np.clip(t / T_total, 0.0, 1.0)
    s = 10 * tau**3 - 15 * tau**4 + 6 * tau**5
    ds = (30 * tau**2 - 60 * tau**3 + 30 * tau**4) / T_total
    dds = (60 * tau - 180 * tau**2 + 120 * tau**3) / T_total**2
    return s, ds, dds


def pose(x, y, z, yaw=np.pi):
    """
    TCP pose with the gripper pointing straight DOWN, turned by 'yaw' about vertical.
    yaw = pi is the "natural" orientation of the home pose (tool x axis points back
    toward the robot), so the fingers close along the world y axis.
    """
    T = np.eye(4)
    T[:3, :3] = rot_z(yaw) @ np.diag([1.0, -1.0, -1.0])   # flip: tool z points down
    T[:3, 3] = [x, y, z]
    return T


def linear_segment(T_start, T_end, duration, q_start, dt=0.01):
    """
    Straight-line move of the TCP (orientation kept constant = T_start's).
    Each sample: p(t) = p0 + s(t) (p1 - p0), then IK.
    Returns times, joint positions, joint velocities, joint accelerations, TCP positions.
    """
    p0, p1 = T_start[:3, 3], T_end[:3, 3]
    ts = np.arange(0.0, duration + 1e-9, dt)
    qs, ps = [], []
    q_prev = q_start
    for t in ts:
        s, _, _ = quintic(duration, t)
        T = T_start.copy()
        T[:3, 3] = p0 + s * (p1 - p0)
        q = ik(T, q_prev)
        if q is None:
            raise ValueError(f"Point {T[:3, 3]} is not reachable")
        qs.append(q); ps.append(T[:3, 3]); q_prev = q
    qs = np.array(qs)
    qd = np.gradient(qs, dt, axis=0)
    qdd = np.gradient(qd, dt, axis=0)
    return ts, qs, qd, qdd, np.array(ps)


def joint_segment(q_start, q_end, duration, dt=0.01):
    """Quintic move in joint space (each joint goes smoothly from start to end)."""
    ts = np.arange(0.0, duration + 1e-9, dt)
    s, ds, dds = quintic(duration, ts)
    dq = q_end - q_start
    qs = q_start + np.outer(s, dq)
    return ts, qs, np.outer(ds, dq), np.outer(dds, dq), np.array([fk(q)[:3, 3] for q in qs])


# ----------------------------------------------------------------------------
# 7. The pick-and-place task (shared by the plots and the ROS node)
# ----------------------------------------------------------------------------
CUBE = 0.04                      # cube edge [m]
STAND_H = 0.10                   # the cube sits on a 10 cm stand
PICK_XY = np.array([0.30, -0.15])
PLACE_XY = np.array([0.30, 0.15])
GRASP_Z = STAND_H + 0.035        # TCP height when grasping: finger tips stay 5 mm above the stand
APPROACH = 0.10                  # how far above the cube we approach from
GRIPPER_OPEN, GRIPPER_CLOSED = 0.035, 0.012   # finger joint values


def pick_place_waypoints():
    """
    The task as a list of steps:  (name, kind, target, duration, gripper_after)
      kind = 'joint' (free move) or 'linear' (straight line)
    """
    above_pick = pose(*PICK_XY, GRASP_Z + APPROACH)
    at_pick = pose(*PICK_XY, GRASP_Z)
    above_place = pose(*PLACE_XY, GRASP_Z + APPROACH)
    at_place = pose(*PLACE_XY, GRASP_Z)
    return [
        ("home -> above pick",  "joint",  above_pick,  3.0, GRIPPER_OPEN),
        ("down to cube",        "linear", at_pick,     2.0, GRIPPER_CLOSED),
        ("lift",                "linear", above_pick,  2.0, GRIPPER_CLOSED),
        ("carry (linear)",      "linear", above_place, 3.0, GRIPPER_CLOSED),
        ("lower",               "linear", at_place,    2.0, GRIPPER_OPEN),
        ("retreat",             "linear", above_place, 2.0, GRIPPER_OPEN),
        ("back home",           "joint",  None,        3.0, GRIPPER_OPEN),
    ]


def plan_pick_place(dt=0.01):
    """Turn the waypoints into one long, sampled joint trajectory."""
    q = Q_HOME.copy()
    T_now = fk(q)
    segments = []
    for name, kind, T_goal, dur, grip in pick_place_waypoints():
        if kind == "joint":
            q_goal = Q_HOME if T_goal is None else ik(T_goal, q)
            ts, qs, qd, qdd, ps = joint_segment(q, q_goal, dur, dt)
        else:
            ts, qs, qd, qdd, ps = linear_segment(T_now, T_goal, dur, q, dt)
        segments.append(dict(name=name, t=ts, q=qs, qd=qd, qdd=qdd, p=ps, gripper=grip))
        q = qs[-1]
        T_now = fk(q)
    return segments
