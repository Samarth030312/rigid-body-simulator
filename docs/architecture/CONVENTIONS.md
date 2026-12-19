# Conventions

Status: **frozen**. Every model, drawing routine and test in this repository is written
against the contracts below. Changing one means a new entry in
[`../knowledge-base/ENGINEERING_DECISIONS.md`](../knowledge-base/ENGINEERING_DECISIONS.md),
updated tests and a line in the changelog.

Each row is marked **standard** (the usual result of rigid-body mechanics, as in the works
listed in [`REFERENCES.md`](../knowledge-base/REFERENCES.md)) or **choice** (one of several
defensible options; the reason is given).

---

## 1. Frames

| Item | Convention | |
|---|---|---|
| Coordinate systems | Cartesian, right-handed, unit vectors $\hat X, \hat Y, \hat Z$ about an origin $O$ | standard |
| Frame names | $\{A\}$ world and $\{B\}$ body for a free body; $\{0\}$ ground and $\{i\}$ link *i* for a mechanism | standard |
| World vertical | $+\hat Z_A$ is up in three dimensions | choice: matches the way the scenes are drawn |
| Gravity, 3-D | $\mathbf{g} = [0;\ 0;\ -9.81]$ m/s² in $\{A\}$ | standard value, direction by the row above |
| Planar mechanisms | motion in the X–Y plane of $\{0\}$, joint axes along $+\hat Z_0$, gravity along $-\hat Y_0$ | choice: the usual planar drawing convention |
| Body frame origin | at the centre of mass C, axes along the cube edges | choice: Euler's equation is simplest about C |

## 2. Rotation matrix

| Item | Convention | |
|---|---|---|
| Symbol | ${}^{A}_{B}R$, the orientation of $\{B\}$ seen from $\{A\}$ | standard |
| Columns | ${}^{A}_{B}R = [\, {}^{A}\hat X_B \mid {}^{A}\hat Y_B \mid {}^{A}\hat Z_B \,]$ | standard |
| Mapping | ${}^{A}\mathbf{r} = {}^{A}_{B}R\,{}^{B}\mathbf{r}$ — body components to world components | standard |
| Properties | $\det R = +1$, $R^{\top}R = I$, ${}^{B}_{A}R = {}^{A}_{B}R^{\top}$ | standard |
| MATLAB name | `R_AB` means ${}^{A}_{B}R$ | choice |

### 2.1 Elementary rotations

$$R(X,\phi) = \begin{bmatrix} 1 & 0 & 0 \\ 0 & \cos\phi & -\sin\phi \\ 0 & \sin\phi & \cos\phi \end{bmatrix}$$

$$R(Y,\phi) = \begin{bmatrix} \cos\phi & 0 & \sin\phi \\ 0 & 1 & 0 \\ -\sin\phi & 0 & \cos\phi \end{bmatrix}$$

$$R(Z,\phi) = \begin{bmatrix} \cos\phi & -\sin\phi & 0 \\ \sin\phi & \cos\phi & 0 \\ 0 & 0 & 1 \end{bmatrix}$$

A positive angle turns counter-clockwise about the axis seen from its positive end
(right-hand rule). Angles are radians everywhere inside the code.

### 2.2 Axis and angle

Rodrigues' formula, $R(\hat k, \phi)$. The inverse splits $R$ into its antisymmetric and
symmetric parts, $v = \tfrac{1}{2}(r_{32}-r_{23},\ r_{13}-r_{31},\ r_{21}-r_{12})^{\top} = \sin\phi \cdot \hat k$ and
$c = (\operatorname{tr} R - 1)/2 = \cos\phi$, and reads

| | |
|---|---|
| $\phi = \operatorname{atan2}(\lVert v\rVert,\ c)$ | over the whole range $[0, \pi]$ |
| $\hat k = v/\lVert v\rVert$ | while $\lVert v\rVert > \sqrt{\varepsilon}$ |

The angle comes from `atan2`, **not** from $\operatorname{acos}(c)$: $\cos(\pi-d) = -1 + d^{2}/2$, so a
round-off $e$ in the trace displaces an `acos` angle by $\sqrt{2e}$ — about $3\cdot10^{-8}$ in double
precision, and the mirror of that at $\phi \approx 0$. `atan2` takes the angle from the sine, where
the round-off passes through unamplified, and holds it to a few $\varepsilon$ throughout.

The axis, unlike the angle, genuinely degenerates. $v/\lVert v\rVert$ carries a relative error of
about $\varepsilon/\lVert v\rVert$, while $(R + I)/2 = \hat k\hat k^{\top}$ at $\phi = \pi$ gives an axis in error by about $\lVert v\rVert$;
the two are equally good at $\lVert v\rVert = \sqrt{\varepsilon}$, which is where the implementation switches
(**choice**, but a derived one). The conventions at the degeneracies:
$\phi \approx 0$ returns $\hat k = \hat Z$, the axis being undetermined — the angle is still reported
faithfully rather than snapped to zero — and at $\phi \approx \pi$ the axis is taken from the largest
diagonal entry of $(R + I)/2$, whose sign is free there since $R(\hat k, \pi) = R(-\hat k, \pi)$.

### 2.3 Order of successive rotations

| Rotation about | Composition | |
|---|---|---|
| axes carried with the body | **post-multiply**: ${}^{A}_{B}R = R_1 R_2 R_3$ | standard |
| axes fixed in space | **pre-multiply**: ${}^{A}_{B}R = R_3 R_2 R_1$ | standard |

So a body-fixed X–Y–Z triple is $R(X,\theta_1)\,R(Y,\theta_2)\,R(Z,\theta_3)$, a space-fixed X–Y–Z triple is
$R(Z,\theta_3)\,R(Y,\theta_2)\,R(X,\theta_1)$, and a body-fixed X–Y–Z triple equals the space-fixed Z–Y–X
triple of the same angles. `rbsim.math.rotBodyFixed` and `rbsim.math.rotSpaceFixed` take any
sequence of three axes with no two neighbours equal, so all twelve triples of each kind work.

### 2.4 Matrix back to angles

X–Y–Z and Z–Y–Z inverses use `atan2` and return the principal branch ($\cos\theta_2 \ge 0$ and
$\sin\theta_2 \ge 0$ respectively) — **choice**, as each matrix has two angle triples. The singular
branches ($r_{13} = \pm1$, $r_{33} = \pm1$) are detected and resolved by setting the free angle to zero.

### 2.5 Reference matrices used by the tests

| Case | Angles (deg) | ${}^{A}_{B}R$ |
|---|---|---|
| space-fixed X–Y–Z | 60, 45, −75 | `[0.1830 0.6415 −0.7450; −0.6830 −0.4621 −0.5657; −0.7071 0.6124 0.3536]` |
| body-fixed X–Y–Z | 60, 45, −75 | `[0.1830 0.6830 0.7071; −0.3245 0.7209 −0.6124; −0.9280 −0.1174 0.3536]` |
| body-fixed Z–Y–Z | 30, 60, 90 | `[−0.5 −0.4330 0.75; 0.8660 −0.25 0.4330; 0 0.8660 0.5]` |
| about Z | 45 | `[1/√2 −1/√2 0; 1/√2 1/√2 0; 0 0 1]` |

Each is also checked against the symbolic closed form of its own triple, so the table is a
regression guard rather than the proof.

## 3. Position and pose

${}^{A}\mathbf{p} = {}^{A}O_B + {}^{A}_{B}R\,{}^{B}\mathbf{p}$. A pose is stored as the pair (position ${}^{A}O_B$ in metres,
rotation ${}^{A}_{B}R$); 4×4 homogeneous transforms are deliberately **not** used in the core
(**choice**: the pair keeps the rotation and the translation separately testable).

## 4. Velocity and angular velocity

| Item | Convention | |
|---|---|---|
| Linear velocity | ${}^{0}V = \tfrac{d}{dt}{}^{0}O$ | standard |
| Space-fixed angular velocity | $[\Omega]_R = \dot R\,R^{\top}$ gives $\omega^{s}$, components along the fixed axes | standard |
| Body-fixed angular velocity | $[\Omega]_L = R^{\top}\dot R$ gives $\omega^{b}$, components along the body axes | standard |
| Skew layout | $[\Omega] = \begin{bmatrix} 0 & -\omega_z & \omega_y \\ \omega_z & 0 & -\omega_x \\ -\omega_y & \omega_x & 0 \end{bmatrix}$, so $[\Omega]\mathbf{p} = \omega \times \mathbf{p}$ | standard |
| Relation | $\omega^{s} = R\,\omega^{b}$, $[\Omega]_R = R\,[\Omega]_L\,R^{\top}$ | standard |
| Used for integration | $\dot R = R\,[\omega^{b}\times]$ | standard |
| Point acceleration | $\mathbf{a}_p = \mathbf{a}_O + \alpha \times \mathbf{r} + \omega \times (\omega \times \mathbf{r}) + 2\,\omega \times \mathbf{v}_{\mathrm{rel}} + \mathbf{a}_{\mathrm{rel}}$ | standard |

Euler-angle rate maps for the X–Y–Z and Z–Y–Z triples are implemented in
`rbsim.math.eulerRatesXYZ` and `rbsim.math.eulerRatesZYZ`, with the X–Y–Z inverse in
`rbsim.math.eulerRatesFromOmegaXYZ` (singular at $\cos\theta_2 = 0$, where it raises an error
rather than return a large number).

## 5. Units

SI throughout: m, kg, s, N, N·m, rad, rad/s, kg·m². Degrees exist only in the app's input
boxes and in printed reports, and are converted at that boundary.

## 6. Dynamics

### 6.1 Mass properties

| Item | Convention | |
|---|---|---|
| Inertia | ${}^{B}[I]_C = -\int [r][r]\,\rho\,\mathrm{d}V$ about C in $\{B\}$; products of inertia carry the minus sign, $I_{xy} = -\int xy\,\rho\,\mathrm{d}V$ | standard |
| Change of frame | ${}^{A}[I]_C = R\,{}^{B}[I]_C\,R^{\top}$ | standard |
| Parallel axis | $[I]_O = [I]_C - m[d]^{2}$ | standard |
| Box, edges a, b, c | $\operatorname{diag}(m(b^{2}+c^{2}),\ m(a^{2}+c^{2}),\ m(a^{2}+b^{2}))/12$ | standard |
| Cube | $(m a^{2}/6)\,I$ | standard (the box with $a = b = c$) |

### 6.2 Free rigid body (the die)

$$m\,\mathbf{a}_C = \mathbf{F} \qquad \text{Newton, in the inertial frame } \{A\}$$

$$ {}^{B}[I]_C\,\dot\omega^{b} = {}^{B}M_C - \omega^{b} \times {}^{B}[I]_C\,\omega^{b} \qquad \text{Euler, about C, in the body frame } \{B\}$$

$$\dot R = R\,[\omega^{b}\times] \qquad \text{orientation kinematics}$$

State, 18×1 (**choice**, see decision ADR-0008):

```
x = [ r_C (1:3, m) ; V_C (4:6, m/s) ; R(:) (7:15) ; ω^b (16:18, rad/s, in {B}) ]
```

The rotation matrix is the orientation state because it has no singularities; Euler angles
are produced as outputs only. After each integrator step the rotation block is projected
back onto SO(3) and the size of the correction is logged.

### 6.3 Planar 3R arm

Frames $\{i\}$ at joint $O_i$ with $\hat X_i$ along link *i*; joint angles relative and
counter-clockwise; joint axes along $+\hat Z$; gravity along $-\hat Y_0$. Each link carries a length
$l_i$, mass $m_i$, centre-of-mass offset $r_i$ along $\hat X_i$ and inertia $I_i$ about that
centre. The equation of motion is $\tau = M(q)\,\ddot q + C(q, \dot q) + G(q)$; inverse dynamics is the
recursive Newton–Euler pass, forward dynamics inverts $M(q)$ assembled column by column from
the same pass. State: $x = [q;\ \dot q]$, 6×1.

### 6.4 Four-bar linkage

Ground link $l_0$ from $O_L$ (the origin of $\{0\}$) to $O_R = (l_0, 0)$; crank $l_1$, coupler
$l_2$, rocker $l_3$; crank angle $\theta_1$ counter-clockwise from $\hat X_L$, output angle $\phi_1$
counter-clockwise from $\hat X_R$. The constraint is the loop closure in Freudenstein's form, and
the assembly branch ($+1$ open, $-1$ crossed) is an explicit parameter that is never changed
silently mid-simulation. State: $x = [\theta_1;\ \dot\theta_1]$, 2×1, because the mechanism has one degree of
freedom.

### 6.5 Integration

Fixed-step classical Runge–Kutta of fourth order, with the SO(3) projection above
(**choice**, ADR-0009: a fixed step gives a uniform grid for animation and a reproducible
result). `ode45` with tight tolerances is kept as an independent reference for comparison
studies. Every run logs its step, solver, orthonormality error, energy, momentum and — for
the four-bar — the loop-closure residual.

## 7. Die face numbering

| Body face normal | $+\hat X$ | $-\hat X$ | $+\hat Y$ | $-\hat Y$ | $+\hat Z$ | $-\hat Z$ |
|---|---|---|---|---|---|---|
| Value | 4 | 3 | 2 | 5 | 1 | 6 |

Opposite faces sum to seven, as on a real die. The face shown uppermost is the one whose
outward normal, expressed in $\{A\}$, has the largest $+\hat Z_A$ component (**choice**: the
simplest rule that is exact when the die rests flat).
