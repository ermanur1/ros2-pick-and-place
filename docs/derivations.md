# ARM6: the math, step by step

This is the written companion to `math/python/01…05` and `math/matlab/main_arm6.m`.
Every equation here is implemented in `math/python/arm_model.py`. Pinocchio (a separate dynamics library) reads the URDF and agrees with all of them to within 1e-9 (`00_verify_with_pinocchio.py`).

---

## 0. The robot

| Symbol | Value | Meaning |
|---|---|---|
| $d_1$ | 0.20 m | ground → shoulder axis |
| $a_2$ | 0.25 m | shoulder → elbow (upper arm) |
| $d_4$ | 0.22 m | elbow → wrist centre (forearm) |
| $d_6$ | 0.13 m | wrist centre → tool centre point (TCP) |

Joints: 1 base yaw (z), 2 shoulder pitch, 3 elbow pitch, 4 forearm roll, 5 wrist pitch, 6 tool roll.
Joints 4, 5 and 6 all pass through **one point, the wrist centre**. This "spherical wrist" makes the closed-form IK possible.

**Zero pose:** the arm points straight up (the "candle" pose).
**Home pose:** $q = (0,\ 0.2,\ 1.3,\ 0,\ \pi-1.5,\ 0)$, gripper pointing down.

---

## 1. Denavit–Hartenberg table (standard convention)

$$
A_i = R_z(\theta_i)\,T_z(d_i)\,T_x(a_i)\,R_x(\alpha_i)
=\begin{bmatrix}
c\theta & -s\theta c\alpha & s\theta s\alpha & a c\theta\\
s\theta & c\theta c\alpha & -c\theta s\alpha & a s\theta\\
0 & s\alpha & c\alpha & d\\
0&0&0&1\end{bmatrix}
$$

| i | $a_i$ | $\alpha_i$ | $d_i$ | $\theta_i$ |
|---|---|---|---|---|
| 1 | 0 | −90° | $d_1$ | $q_1$ |
| 2 | $a_2$ | 0 | 0 | $q_2 - 90°$ |
| 3 | 0 | +90° | 0 | $q_3 + 90°$ |
| 4 | 0 | −90° | $d_4$ | $q_4$ |
| 5 | 0 | +90° | 0 | $q_5$ |
| 6 | 0 | 0 | $d_6$ | $q_6$ |

**Why the offsets ±90°?** In DH, $x_i$ must point along the common normal of the joint axes. In the candle pose the upper arm points **up**, but frame 1's x axis points forward. So we rotate by −90° about $z_1$ to align $x_2$ with the upper arm. That is the offset in row 2; row 3 undoes it. The offsets make $q = 0$ in the math the same as $q = 0$ in the URDF.

**How the axes were chosen:**
* $\alpha_1=-90°$ turns $z_0$ (up) into $z_1 = +y$, the shoulder axis.
* $\alpha_3=+90°$ turns $z_2$ (+y) into $z_3$ (up, along the forearm), the roll axis of joint 4.
* $\alpha_4=-90°$, $\alpha_5=+90°$ alternate the wrist axes z → y → z.

---

## 2. Forward kinematics

$$T_0^6(q) = A_1A_2A_3A_4A_5A_6 = \begin{bmatrix} R(q) & p(q)\\ 0 & 1\end{bmatrix}$$

The **wrist centre** depends only on joints 1–3. With angles measured from vertical:

$$
p_w = \begin{bmatrix}(a_2\sin q_2 + d_4\sin(q_2+q_3))\cos q_1\\ (a_2\sin q_2 + d_4\sin(q_2+q_3))\sin q_1\\ d_1 + a_2\cos q_2 + d_4\cos(q_2+q_3)\end{bmatrix},
\qquad p = p_w + d_6\, R\,\hat z
$$

The orientation splits the same way:

$$R = \underbrace{R_z(q_1)\,R_y(q_2+q_3)}_{R_0^3\ \text{(arm)}}\ \underbrace{R_z(q_4)\,R_y(q_5)\,R_z(q_6)}_{R_3^6\ \text{(wrist, ZYZ)}}$$

---

## 3. Inverse kinematics (kinematic decoupling)

Given the desired pose $(R, p)$:

**Step 1, wrist centre.** Back off from the TCP along the tool's z axis:
$$p_w = p - d_6\,R\,\hat z$$

**Step 2, base angle (top view).**
$$q_1 = \operatorname{atan2}(p_{w,y},\ p_{w,x}) \quad(\text{or } q_1+\pi \text{ to reach over the back})$$

**Step 3, shoulder and elbow (side view = planar 2-link arm).** Let $r = \pm\sqrt{p_{w,x}^2+p_{w,y}^2}$ and $s = p_{w,z}-d_1$. Then, by the law of cosines:
$$\cos q_3 = \frac{r^2+s^2-a_2^2-d_4^2}{2a_2d_4},\qquad q_3 = \operatorname{atan2}(\pm\sqrt{1-\cos^2q_3},\ \cos q_3)$$
$$q_2 = \operatorname{atan2}(r,s) - \operatorname{atan2}(d_4\sin q_3,\ a_2+d_4\cos q_3)$$
(elbow up / elbow down = the ± sign)

If $|\cos q_3|>1$ the point is out of reach.

**Step 4, wrist (ZYZ Euler angles).**
$$R_w = R_3^6 = \big(R_z(q_1)R_y(q_2+q_3)\big)^{\!T} R$$
$$q_5 = \pm\arccos(R_{w,33}),\quad q_4 = \operatorname{atan2}(\pm R_{w,23},\ \pm R_{w,13}),\quad q_6 = \operatorname{atan2}(\pm R_{w,32},\ \mp R_{w,31})$$

**Number of solutions:** 2 (shoulder) × 2 (elbow) × 2 (wrist flip) = **8**. The code keeps the ones inside the joint limits and picks the one closest to the current angles. That keeps a trajectory smooth.

---

## 4. Jacobian

$$\begin{bmatrix}v\\ \omega\end{bmatrix} = J(q)\,\dot q,\qquad
J_i = \begin{bmatrix} z_{i-1}\times(p - o_{i-1})\\ z_{i-1}\end{bmatrix}$$

$z_{i-1}$ and $o_{i-1}$ are the axis and origin of DH frame $i-1$ (from FK).

**Singularities.** The wrist-centre Jacobian (joints 1–3) has

$$\det J_w = a_2\,d_4\,\sin q_3\,\big(a_2\sin q_2 + d_4\sin(q_2+q_3)\big)$$

| condition | name | what happens |
|---|---|---|
| $\sin q_3 = 0$ | elbow | arm fully stretched / folded, can't move radially |
| $a_2\sin q_2 + d_4\sin(q_2+q_3)=0$ | shoulder | wrist centre on the base axis, $q_1$ undefined |
| $\sin q_5 = 0$ | wrist | axes 4 and 6 line up, one rotation is lost |

The planned path stays far from all three (manipulability ≥ 0.014 everywhere).

---

## 5. Dynamics

Each link $k$ has mass $m_k$, centre of mass $c_k$ and inertia $I_k$ (all from the URDF).

**Kinetic energy → mass matrix**
$$K = \tfrac12\dot q^T M(q)\dot q,\qquad
M(q) = \sum_k \Big( m_k J_{v,k}^T J_{v,k} + J_{\omega,k}^T R_k I_k R_k^T J_{\omega,k}\Big)$$
$J_{v,k}$ and $J_{\omega,k}$ are the Jacobians of link $k$'s centre of mass. Only joints *before* the link appear in them.

**Potential energy → gravity**
$$P = \sum_k m_k\, g^T c_k(q),\qquad g(q) = \frac{\partial P}{\partial q}$$

**Euler–Lagrange**
$$\tau = M(q)\ddot q + C(q,\dot q)\dot q + g(q),\qquad
C_{kj} = \sum_i \tfrac12\Big(\frac{\partial M_{kj}}{\partial q_i}+\frac{\partial M_{ki}}{\partial q_j}-\frac{\partial M_{ij}}{\partial q_k}\Big)\dot q_i$$

**Checks done in `04_dynamics.py`:**
* $M$ is symmetric and positive definite.
* $\dot M - 2C$ is skew-symmetric (a textbook property).
* The torques match Pinocchio's recursive Newton–Euler algorithm.

---

## 6. Trajectory

**Quintic time scaling.** We want a path parameter $s(t)$ going from 0 to 1 in time $T$, with zero velocity *and* zero acceleration at both ends (no jerk at start and stop). That gives 6 conditions, so a 5th-order polynomial. Solving them:

$$s(\tau) = 10\tau^3 - 15\tau^4 + 6\tau^5,\qquad \tau = t/T$$

**Straight line in Cartesian space** (orientation fixed, gripper down):
$$p(t) = p_0 + s(t)\,(p_1-p_0) \;\xrightarrow{\text{IK every 10 ms}}\; q(t)$$

**Free moves** (home ↔ above pick) are quintic in *joint space*: $q(t) = q_0 + s(t)(q_1-q_0)$.

**The task:**

| # | segment | type | time |
|---|---|---|---|
| 1 | home → 10 cm above the cube | joint | 3 s |
| 2 | down to the cube, **close** | line | 2 s |
| 3 | lift | line | 2 s |
| 4 | carry to above the place stand | **line** | 3 s |
| 5 | lower, **open** | line | 2 s |
| 6 | retreat | line | 2 s |
| 7 | back home | joint | 3 s |

The TCP stays on the straight lines to within 0.0001 mm. Peak joint speed is 0.62 rad/s. Peak motor torque is about 4.5 N·m (shoulder, holding the arm against gravity).
