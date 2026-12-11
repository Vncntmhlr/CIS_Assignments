# Assignment 4 report notes

The [final production controller and verification](#step-7--final-production-controller-and-verification)
contains the current configuration and submission results. Steps 1–6 record
the design and measurements at their respective development milestones.

## Step 1 — Analytical body Jacobians

### Goal and conventions

Notebook Step 1 calls `jacobian_RT(q, F_WT)`, which uses `jacobian_RW(q)`
to compute the tool-tip motion from the wrist motion. Both functions are in
`src/student/jacobian.py` and predict motion due to a small joint increment.
The first three joint coordinates are prismatic (mm) and the last three are
revolute (rad). Each function returns a $6\times6$
matrix with one column per joint and rows ordered as
$\eta=[\alpha;\epsilon]$, angular increment (rad) followed by linear
displacement (mm). $R$, $W$, and $T$ denote the robot base, wrist, and
tool-tip frames. $F_{AB}$ maps coordinates from $B$ to $A$.

The handout uses the right perturbation
$F(q+\Delta q)\simeq F(q)[I+\operatorname{sk}(\alpha),\epsilon]$,
with $\operatorname{sk}(a)b=a\times b$. This product gives the
displaced origin $p+R\epsilon$, so the linear increment in body coordinates
is $R^\top\Delta p$ when $\Delta p$ is the origin displacement in robot
coordinates. The same change of coordinates applies to the angular increment.
[Assignment 4 handout, pp. 1 and 5](2026_assignment_4.pdf) ·
[TA README, conventions](README.md#conventions-and-clarifications-to-the-handout)

### Mathematical derivation

**Wrist.** The spherical wrist orientation is
$R_{RW}=R_x(q_4)R_y(q_5)R_z(q_6)$. The earlier rotations carry each
later joint axis into robot coordinates, giving
$\omega_4=e_x$, $\omega_5=R_x(q_4)e_y$, and
$\omega_6=R_x(q_4)R_y(q_5)e_z$. Here $e_x,e_y,e_z$ are the robot
coordinate unit vectors. All three axes pass through the same center $o$.
If $r_{WE}$ is the fixed 100 mm wrist offset along the local $x$ axis,
the lever arm in robot coordinates is $p_{RW}-o=R_{RW}r_{WE}$.
The code reads the offset from the official robot's `F_WE`. The handout's
500 mm base offset translates both the wrist center and origin by the same
amount and cancels from the lever arm.
The TA's ZYX convention applies to the separate initial tool pose.
[Assignment 4 handout, p. 5](2026_assignment_4.pdf#page=5) ·
[TA Jacobian hints](src/student/jacobian.py)

In robot coordinates, a prismatic joint $k$ contributes
$[0;e_k]$. A revolute joint $k$ contributes
$[\omega_k;\omega_k\times(p_{RW}-o)]$, where the cross product gives
the wrist origin's displacement per radian. Assemble these columns into
the geometric Jacobian $J^g$. Rotating both blocks into $W$ gives the
derived wrist body Jacobian

$$
J_{RW}=\operatorname{diag}(R_{RW}^{\top},R_{RW}^{\top})J^g.
$$

This uses the origin displacement already present in $J^g$. Lecture 9
slides 56–57 express the corresponding change of coordinates starting
from a left perturbation, where the origin displacement first has to
be formed. [Lecture 9, Medical Robots Part 1, slides 21 and 56–57](../Course_Material/lecture9_medical_robots_part_1.pdf)

**Tool tip.** For a rigid offset $F_{WT}=[Q,r]$, with $Q$ the tool
orientation and $r$ the tool origin in wrist coordinates,
$F_{RT}=F_{RW}F_{WT}$ implies
$\Delta F_T=F_{WT}^{-1}\Delta F_W F_{WT}$. Expanding this identity to
first order gives $\alpha_T=Q^\top\alpha_W$ and
$\epsilon_T=Q^\top(\epsilon_W+\alpha_W\times r)$. The cross product
accounts for the way rotation at the wrist sweeps the tool tip through space.
Since $\alpha_W\times r=-\operatorname{sk}(r)\alpha_W$, the derived map is

$$
J_{RT}=
\begin{bmatrix}
Q^\top & 0\\
-Q^\top\operatorname{sk}(r) & Q^\top
\end{bmatrix} J_{RW}.
$$

The implementation applies these blocks directly and accepts a rotated tool
frame. The nominal tool has $Q=I$ and $r=(0,0,-150)$ mm.
[Exercise 5, Q3, p. 4](<../Course_Material/cis_i_exercise_5_-_2026(1).pdf#page=4>) ·
[Assignment 4 handout, p. 5](2026_assignment_4.pdf#page=5)

### Workflow

```text
Robot state q
  -> jacobian_RW: build robot-coordinate joint axes and wrist lever arm
  -> form the prismatic and revolute columns, rotate both blocks into W
  -> J_RW
J_RW + F_WT
  -> jacobian_RT: shift linear motion to the tip, then rotate both blocks into T
  -> J_RT

TA verification path, for each tested pose and each of its six joints
  q ± h e_k -> simulator forward kinematics -> numerical Jacobian column
  analytical and numerical matrices -> original TA tolerances -> pass or fail
```

### Verification and limitations

Run from `assignment4/` in the Assignment 4 environment.

| Status | Command or check | Measured result |
|---|---|---|
| **VERIFIED** | `python -m pytest tests/test_student.py -m 'not slow' -k jacobian -q` | 3 passed, 16 deselected, 0.43 s wall-clock |
| **VERIFIED** | `python -m pytest tests/test_simulation.py -q` | 28 passed, 0.45 s wall-clock |
| **VERIFIED** | Original notebook setup, robot initialization, and Step 1 code cells in IPython | Initial-pose tool check printed `max \|J - J_numerical\| = 0.00015392095704669373` |
| **NOT RUN** | Student tests for later steps and end-to-end controller runs | Outside Step 1 |

The unmodified TA tests use $h=10^{-6}$ in each joint's units and seeded
poses from the interior of the joint range. The rotated-tool case uses
$Q=\operatorname{Exp}([0.3,-0.2,0.5])$ with a rotation vector in radians
and $r=(10,-20,-150)$ mm. The following are maximum absolute entry
differences from the TA's numerical helper, with each entry in the row's
motion units per unit of the corresponding joint.
[TA tests](tests/test_student.py#L30) · [Notebook](notebooks/assignment4_template.ipynb)

| TA case | Poses | Angular rows | Linear rows |
|---|---:|---:|---:|
| Wrist, seed 0 | 5 | $1.13\times10^{-10}$ | $1.00\times10^{-4}$ |
| Nominal tool, seed 1 | 5 | $1.01\times10^{-10}$ | $1.51\times10^{-4}$ |
| Rotated tool, seed 2 | 1 | $5.27\times10^{-11}$ | $1.64\times10^{-4}$ |

The TA helper and notebook express the numerical displacement in the
frame at $q-h e_k$, while the analytical Jacobian uses the frame at $q$.
The frame difference introduces an $O(h)$ term in the linear comparison.
As a separate diagnostic, differencing the two simulator pose errors
expressed in the same frame at $q$, with the same $h$ and poses, gave
a worst-case linear entry difference of $6.56\times10^{-8}$.

At a supplemental simulator pose with $q_5=\pi/2$, the wrist and rotated
tool Jacobians were finite and had numerical rank 5. The wrist's first and
last rotation axes coincide there, making the Jacobian singular. The verification
covers the nominal Cartesian-base, spherical-wrist model and a rigid tool offset.
Controller behavior near singularities remains unmeasured.

## Step 2 — Wrench at the tool tip

### Goal and conventions

Notebook Step 2 uses `resolve_wrench_to_tool(zeta_W, F_WT)` and
`wrench_in_robot_frame(zeta_T, R_RT)` from `src/student/wrench.py`. Each
returns a six-element NumPy array ordered as $[\tau;\phi]$, with torque in
N mm followed by force in N. The wrist sensor reports $\zeta_W$ about the
wrist origin in wrist coordinates. The tool is rigidly attached with
$F_{WT}=[Q,r]$, where $Q=R_{WT}$ maps tool vectors into wrist coordinates and
$r=p_{WT}$ is the tip position in wrist coordinates (mm).

### Moment-balance derivation

For a force applied at a point $x$ in wrist coordinates, its moment about the
wrist is $x\times\phi_W$. Its moment about the tip, still expressed in wrist
coordinates, is $(x-r)\times\phi_W$. Summing these contributions gives
$Q\tau_T=\tau_W-r\times\phi_W$. Moving the moment origin leaves the force
unchanged. Rotating both vectors into tool coordinates gives

$$
\tau_T=Q^\top(\tau_W-r\times\phi_W),\qquad
\phi_T=Q^\top\phi_W.
$$

The implemented cross product and rotations correspond to the derived
torque-first matrix

$$
\zeta_T=
\begin{bmatrix}
Q^\top & -Q^\top\operatorname{sk}(r)\\
0 & Q^\top
\end{bmatrix}\zeta_W.
$$

The TA README flags the typo in the handout's printed matrix. Its coupling
appears in the lower-left block. Moment balance puts the force-to-torque
coupling in the upper-right block, with the lever arm in mm so that
$r\times\phi_W$ has units of N mm. This is an assignment-specific derivation
using the inverse rotation and cross-product notation from Lecture 2.
[Assignment 4 handout, p. 3](2026_assignment_4.pdf#page=3) ·
[TA README](README.md#conventions-and-clarifications-to-the-handout) ·
[Lecture 2, slides 18, 21–23, and 25](../Course_Material/lecture2_frames.pdf)

The second function applies $[\tau_{RT};\phi_{RT}]=[R_{RT}\tau_T;R_{RT}\phi_T]$,
preserving the tip as the moment origin.
Since $R_{RT}=R_{RW}Q$, the $R_{RW}$ used in the handout agrees for
its nominal tool with $Q=I$. Using $R_{RT}$ also handles a rotated tool.

### Workflow

```text
Wrist sensor [tau_W, phi_W] + rigid tool offset F_WT
  -> resolve_wrench_to_tool: shift the moment origin to the tip in W
  -> rotate torque and force into T -> zeta_T
zeta_T + tool orientation R_RT
  -> wrench_in_robot_frame: rotate both vectors into R -> zeta_RT about the tip

TA verification path
  prescribed wrist wrench and offset -> transform -> reconstruct wrist
  force and moment -> compare with the original inputs
  prescribed tool wrench and orientation -> compare both rotated vectors
Notebook verification path
  initial simulator wrench -> both transforms -> compare robot-coordinate
  force with the force model at the same time
```

### Verification and limitations

Run from `assignment4/` in the Assignment 4 environment.

| Status | Command or check | Measured result |
|---|---|---|
| **VERIFIED** | `python -m pytest tests/test_student.py -m 'not slow' -k 'jacobian or wrench or pure_force_at_wrist' -q` | 3 wrench and 3 Jacobian tests passed, 13 deselected, 0.38 s wall-clock |
| **VERIFIED** | `python -m pytest tests/test_simulation.py -q` | 28 passed, 0.35 s wall-clock |
| **VERIFIED** | Original notebook Step 2 code at simulator initialization in IPython | Tool-frame torque $(-375.0000,530.3301,0)$ N mm. Robot-coordinate force $(0,0,-5)$ N to the shown precision |
| **NOT RUN** | Later student steps and end-to-end cooperative control | Outside Step 2 |

The notebook's force matched the default hand model at $t=0$ to a maximum
absolute component difference of $4.50\times10^{-16}$ N in a full-precision
check. The TA pure-force example with wrist force $(1,-2,3)$ N and nominal
offset $(0,0,-150)$ mm gave tool-tip torque $(300,150,0)$ N mm. In the TA
rotated-tool example with a nonzero wrist torque, reconstructing the wrist
wrench gave maximum absolute component residuals of $4.44\times10^{-16}$ N
for force and $7.11\times10^{-15}$ N mm for torque. The prescribed examples
check the transformation with test inputs. The notebook check uses the
actual simulator sensor. [TA wrench tests](tests/test_student.py#L72) ·
[Notebook](notebooks/assignment4_template.ipynb)

A supplemental consistency check used the rotated-tool test fixture,
the simulator's initial joints, and the joint increment
$(0.15,-0.20,0.05,0.001,-0.002,0.003)$ in mm and rad. The first-order
work computed from $\zeta_W^\top J_{RW}\Delta q$ and
$\zeta_T^\top J_{RT}\Delta q$ agreed to $1.39\times10^{-16}$ N mm.
The default simulated sensor supplies zero wrist torque, so the nonzero
wrist-torque case is covered by the TA fixture.

## Step 3 — Joint motion bounds and virtual fixtures

### Goal and conventions

`src/student/virtual_fixtures.py` builds the box bounds on the six joint
increments, the anatomy rows $G\Delta q\le h$, and the centerline bias force.
The decision variable is $\Delta q$ (mm for the first three joints and rad
for the last three). The simulator commands $\Delta q/\Delta t$ and uses
$\Delta t=0.020$ s. The tip point $p_R$ and the $3\times6$ tip displacement
Jacobian $J_p$ are in robot coordinates, so the approximation is
$\Delta p_R=J_p\Delta q$. From the tool-frame body Jacobian in Step 1,
$J_p=R_{RT}J_{RT}[3:6,:]$ in Python indexing. The centerline bias is a
three-component force in robot coordinates. These functions supply the joint
bounds used in notebook Step 3 and the anatomy and centering formulation used
in notebook Step 5. [Notebook](notebooks/assignment4_template.ipynb)

### Joint bounds and advance braking

`joint_motion_bounds` intersects the following intervals componentwise.
Here $v_{\max}$ and $a_{\max}$ are the joint speed and acceleration limits,
and $\dot q$ is the measured velocity.

$$
\begin{aligned}
q_{\min}-q &\le \Delta q \le q_{\max}-q,\\
-v_{\max}\Delta t &\le \Delta q \le v_{\max}\Delta t,\\
\dot q\Delta t-a_{\max}\Delta t^2 &\le \Delta q \le
    \dot q\Delta t+a_{\max}\Delta t^2.
\end{aligned}
$$

The last row follows from $|\Delta q/\Delta t-\dot q|\le a_{\max}\Delta t$.
The simulator applies velocity, acceleration, and then travel limits. A
command that reaches the hard travel limit at speed can force a stop that
exceeds the acceleration limit. For example, joint 2 is already at its
$+300$ mm limit at the tube entrance.
[Exercise 5, Q2, p. 4](<../Course_Material/cis_i_exercise_5_-_2026(1).pdf#page=4>) ·
[Assignment 4 handout, pp. 2 and 5](2026_assignment_4.pdf) ·
[TA README](README.md#conventions-and-clarifications-to-the-handout)

The advance-braking cap is a derived adaptation to the simulator's discrete
position update. For a positive increment magnitude $x$ toward a limit, the
largest drop in increment per subsequent sample is $b=a_{\max}\Delta t^2$.
The required travel includes $x$ now and the smaller positive increments
while braking. With $n=\lceil x/b\rceil$ positive samples, it is

$$
S(x)=nx-\frac{b\,n(n-1)}{2}.
$$

At a remaining travel distance $s$, invert $S(x)\le s$ by finding its
triangular segment and evaluating the cap on that segment.

$$
n=\left\lfloor\frac{1+\sqrt{1+8s/b}}{2}\right\rfloor,\qquad
x_{\max}(s)=\frac{s}{n}+\frac{b(n-1)}{2}.
$$

At $s=0$ the cap is zero. For a joint with zero available deceleration and
finite travel, the only stoppable increment is zero. The code adds the
lower cap $-x_{\max}(q-q_{\min})$ and upper cap $x_{\max}(q_{\max}-q)$ to the
intersection. This includes travel in the present sample and therefore
accounts for the simulator's timing.
[TA simulator update](src/simulation/robot.py#L85)

Each interval endpoint is moved by the configurable `JOINT_BOUND_MARGIN`
fraction ($10^{-8}$) toward the feasible increment closest to zero. This
leaves room for roundoff while preserving zero when feasible and preserving
a singleton bound. If the acceleration interval and the travel, speed, and
braking interval miss by no more than $16$ machine epsilons times the joint's
position scale, the code uses the nearest point in the latter interval. The
scale is the larger of one and the magnitudes of the two position limits.
A materially empty intersection raises `RuntimeError` with the affected
joint numbers. The bound function diagnoses such a state without issuing a
command.

### Signed-distance constraint

For every structure within its supplied influence range, let
$d=D_S(p_R)$ and $g=\nabla_R D_S(p_R)$ be the signed distance in mm and
its robot-coordinate gradient. The supplied `distance_at` and `gradient_at`
already account for the structure pose. The first-order prediction is

$$
D_S(p_R+\Delta p_R)\simeq d+g^\top J_p\Delta q.
$$

For each active structure, `structure_constraints` appends
$G_S=-g^\top J_p$ and $h_S=\gamma\max(d-m,0)$. The configurable
`CLEARANCE_CONSUMPTION` is $\gamma=0.05$ per sample, allowing up to 5%
of the excess clearance to be used in the linearized step. The initial
`MINIMUM_CLEARANCE_MM` is $m=0$ for all structures, so the fixture uses
the geometry's signed boundary. At or below $m$ the row requires
nondecreasing predicted distance, so recovery can occur over multiple
samples. The supplied gradient is used directly, including zero at
some symmetry points. With no active structures the returned shapes are
$(0,6)$ and $(0,)$. This adapts the course's first-order nonpenetration
constraint and Exercise 5's rule against motion deeper into a structure.
[Lecture 9, Medical Robots Part 2, slide 48](../Course_Material/lecture9_02_medical_robots_part_2.pdf) ·
[Exercise 5, Q9, p. 5](<../Course_Material/cis_i_exercise_5_-_2026(1).pdf#page=5>)

### Centerline bias

`centering_bias` converts the tip point to tube coordinates $(x,y,z)$.
Its radial offset from the centerline is $e_\perp=(x,y,0)^\top$.
The uncapped spring force is $-k_c e_\perp$, where
`CENTERING_STIFFNESS_N_PER_MM` is $k_c=0.1$ N/mm. If the norm exceeds
`CENTERING_FORCE_CAP_N` (1 N), the code scales the vector to that norm
before rotating it into robot coordinates with $R_{R,\mathrm{tube}}$.
The bias vanishes on the centerline and acts perpendicular to the tube axis.
Its norm is 0.5 N at a 5 mm radial offset and reaches 1 N at the nominal
10 mm tube radius. The cap is one fifth of the simulator's 5 N maximum
hand force. This is a force-based adaptation of the lecture's spring-like
path guidance. [Lecture 9, Medical Robots Part 2, slide 49](../Course_Material/lecture9_02_medical_robots_part_2.pdf) ·
[Simulator constants](src/simulation/constants.py)

### Workflow

```text
q, qdot, limits, dt -> joint_motion_bounds
  -> position, speed, acceleration and discrete stopping intervals
  -> intersect per joint -> empty beyond roundoff? raise with joint indices
  -> apply numerical margin -> lb, ub

p_R, J_p, scene -> structure_constraints
  -> for each structure: distance within range? use robot-frame gradient
  -> stack active rows -> G, h
p_R, scene -> centering_bias
  -> tip in tube coordinates -> radial spring -> cap norm -> rotate into R

TA verification paths
  bounds -> simulated velocity commands -> check limit flags
  SDF plus synthetic tip Jacobian -> check inward/outward moves and empty rows
  centerline and off-axis points -> check bias direction and magnitude
```

### Verification and limitations

Run from `assignment4/` in the Assignment 4 environment.

| Status | Command or check | Measured result |
|---|---|---|
| **VERIFIED** | `python -m pytest tests/test_student.py -m 'not slow' -k 'joint_motion_bounds or structure_constraints or centering_bias' -q` | 5 passed, 14 deselected, 0.41 s wall-clock |
| **VERIFIED** | Steps 1–3 tests selected with `-k 'jacobian or wrench or pure_force_at_wrist or joint_motion_bounds or structure_constraints or centering_bias'` | 11 passed, 8 deselected, 0.39 s wall-clock |
| **VERIFIED** | `python -m pytest tests/test_simulation.py -q` | 28 passed, 0.37 s wall-clock |
| **NOT RUN** | End-to-end approach and cooperative controller trajectories | Outside this milestone |

In two additional simulator runs, all joints started at the midpoints of their
travel ranges. One run commanded the upper increment bound each sample and
the other commanded the lower bound. Both reached the corresponding limits
and zero joint velocity in 501 samples (10.02 s simulated) with zero travel,
velocity, or acceleration flags. The peak ratios to the configured speed and
acceleration limits were approximately 1.00 in both runs. A synthetic state
at the joint 2 upper limit with one sample of outward velocity to brake away
had the singleton bound $[0,0]$ mm. Doubling that velocity produced the
expected infeasibility error for joint 2.

With the TA's synthetic $J_p=[I\ \ 0]$, the S6 sphere row allowed 0.050 mm
of inward normal travel at a 1.000 mm clearance and 0.000 mm at a
$-0.500$ mm signed distance. In a rotated-scene spring check, the force
magnitudes at radial offsets of 0, 5, and 20 mm were 0, 0.5, and 1.0 N to
the shown precision, with axial projections below $2\times10^{-31}$ N at
these test points. [TA Step 3 tests](tests/test_student.py#L128)

The anatomy rows only bound the first-order distance change. Motion
tangential to a curved surface and motion near a zero gradient still need
checks against the actual simulator distances. Actual anatomical speed
limits, shaft containment, and stopping at the type-D structure require
end-to-end verification.

## Step 4 — Autonomous approach

### Goal and conventions

The autonomous approach takes the tool from the handout's initial pose
$F^{\mathrm{init}}_{RT}$ to the tube entrance $F^{\mathrm{start}}_{RT}$.
`src/student/approach.py` plans the motion and returns the joint increment
$\Delta q$ for each 20 ms control period. The TA-provided `move_tool_to`
loop measures the current pose, requests the next pose sample, sends
$\Delta q/\Delta t$, and logs the motion through the stop. This milestone is
the approach section labeled Step 3 in the notebook.
[Assignment 4 handout, p. 3](2026_assignment_4.pdf#page=3) ·
[Notebook](notebooks/assignment4_template.ipynb)

### Pose interpolation and trapezoidal profile

Let $F_0=[R_0,p_0]$ and $F_g=[R_g,p_g]$ be the initial and goal tool poses
in robot coordinates. `interpolate_pose` uses the same progress fraction
$s\in[0,1]$ for both components.

$$
p(s)=p_0+s(p_g-p_0),\qquad
a=\operatorname{Log}(R_0^\top R_g),\qquad
R(s)=R_0\operatorname{Exp}(s\,a).
$$

`rot_log` returns the relative rotation vector $a$, and `rot_exp` converts
the scaled vector to a rotation matrix. The axis is fixed in robot
coordinates at $R_0a/\|a\|$ when $a$ is nonzero. At zero angle the orientation
is constant. The endpoints return the exact input poses. This adapts the
coordinated straight-line and fixed-axis motion in Lecture 9, using forward
progress and a profile that starts and finishes at rest.
[Lecture 9, Medical Robots Part 2, slide 56](../Course_Material/lecture9_02_medical_robots_part_2.pdf#page=25) ·
[Exercise 5, Q5, p. 4](<../Course_Material/cis_i_exercise_5_-_2026(1).pdf#page=4>)

`motion_fraction` uses normalized time $u=t/T$ and ramp fraction
$\beta=0.20$. The area under $ds/du$ is one, so its peak is
$V=1/(1-\beta)=1.25$ and the magnitude of the ramp acceleration in
normalized time is $A=V/\beta=6.25$. Integrating the two ramps and the
60% cruise gives

$$
s(u)=
\begin{cases}
\tfrac12 A u^2 & 0<u<\beta,\\
V(u-\beta/2) & \beta\le u\le 1-\beta,\\
1-\tfrac12 A(1-u)^2 & 1-\beta<u<1.
\end{cases}
$$

The function returns zero at or before the start and one at or after the
end. The peak $\dot s$ is $V/T$ and the ramp acceleration magnitude is
$A/T^2$. The cruise provides nearly uniform motion while the ramps allow
start and stop at rest. The ramp transitions are at $s=0.125$ and $0.875$.

### Duration from joint limits

`plan_approach` samples $s$ at 201 equally spaced points with
$\Delta s=0.005$. The first joint sample is the measured starting state.
Each subsequent sample uses the previous solution as the seed for
`robot.tool_inv_kins`, which selects the nearest in-range wrist branch.
If a sample has no in-range IK solution, planning raises an error with its
progress value before a command is sent. Finite differences along $s$
estimate $q'(s)$ and $q''(s)$, using `np.gradient` with centered differences
in the interior and second-order one-sided differences at the ends.

The chain rule gives $\dot q=q'\dot s$ and
$\ddot q=q'\ddot s+q''\dot s^2$. For each joint $k$, let $M_{1,k}$ and
$M_{2,k}$ be the maximum sampled absolute slope and curvature. Using the
90% planning fraction $\rho=0.90$ for the two limits gives

$$
T_v=\max_k\frac{V M_{1,k}}{\rho\,\dot q_{\max,k}},\qquad
T_a=\max_k\sqrt{
\frac{A M_{1,k}+V^2 M_{2,k}}{\rho\,\ddot q_{\max,k}}}.
$$

The sum in $T_a$ bounds the two acceleration terms conservatively, including
the path curvature during cruise. The 10% reserve allows for finite-difference
and tracking errors. The implementation rounds $\max(T_v,T_a)$ up to a
whole control period and uses a minimum of one period.
[TA planner hints](src/student/approach.py#L61)

### Weighted pose tracking and workflow

For current pose $[R,p]$ and next sample $[R_d,p_d]$, the supplied
`pose_error_body` computes $e=[\operatorname{Log}(R^\top R_d);R^\top(p_d-p)]$.
The row order and coordinates match the tool body Jacobian $J_{RT}$ from Step 1.
`approach_step` uses the supplied constrained least-squares solver with the
Step 3 joint position, velocity, acceleration, and braking bounds.

$$
\underset{\ell_b\le\Delta q\le u_b}{\operatorname{minimize}}\quad
\|W(J_{RT}\Delta q-e)\|_2^2,\qquad
W=\operatorname{diag}(150,150,150,1,1,1).
$$

The 150 mm/rad scale is motivated by the nominal 150 mm tool offset. It puts
1 mrad of angular residual on the same scale as 0.15 mm of translation
residual. The code scales the Jacobian rows and the error vector directly.
A failed solve or nonfinite output raises an error. On success, the code
projects any solver-tolerance boundary residual back into the joint bounds.
[Lecture 9, Medical Robots Part 2, slide 57](../Course_Material/lecture9_02_medical_robots_part_2.pdf#page=26) ·
[TA solver](src/tools/solver.py)

```text
Initial pose, goal pose, measured joints
  -> plan_approach -> sample interpolated poses -> seed sequential IK
  -> finite differences -> speed and acceleration time bounds -> duration T

TA move_tool_to loop
  read state -> tool pose + body Jacobian -> log sample
  -> profile complete and pose reached? halt and log until stopped
  -> timeout? raise error
  -> evaluate s one period ahead -> interpolate_pose -> next target pose
  -> approach_step: body pose error + joint bounds -> weighted least squares
  -> successful finite solution? enforce bound tolerance -> send dq/dt -> repeat
  -> failed solve: raise error

Validation path
  approach-only TrajectoryLog -> TA evaluate_approach
  -> straightness, rotation axis, synchronization, endpoint, limits, rest
```

### Verification and limitations

| Status | Test or run | Measured result |
|---|---|---|
| **VERIFIED** | `python -m pytest tests/test_student.py -m 'not slow' -k 'interpolate_pose or motion_profile or approach_step' -q` | 3 passed, 0.37 s wall-clock |
| **VERIFIED** | Original focused student tests for Steps 1–4 | 14 passed, 5 deselected, 0.41 s wall-clock |
| **VERIFIED** | `python -m pytest tests/test_simulation.py -q` | 28 passed, 0.39 s wall-clock |
| **ERROR AT SETUP** | `python -m pytest tests/test_student.py::test_full_approach -q --tb=short` | The shared fixture completed the approach and then raised `NotImplementedError` at the cooperative `desired_tip_motion` TODO, before evaluating the approach |
| **VERIFIED** | Standalone nominal `move_tool_to` with `TrajectoryLog` and `evaluate_approach` | All 7 evaluation checks passed. The original notebook approach and plotting cells also ran in IPython and produced the same evaluation |

For the standalone run, create the robot with `sim.create_robot()`, call
`approach.move_tool_to(robot, C.F_RT_START, log)` with a `TrajectoryLog`, and
evaluate `evaluate_approach(log, C.F_RT_INIT, C.F_RT_START, robot.limits, robot.dt)`.
The sampled timing estimates were $T_v=2.8991$ s and $T_a=7.9727$ s,
both governed by joint 4. Planned duration was 7.98 s. The logged interval
through rest was 8.00 s of simulated time, with 401 samples and 400 commands.
The standalone control run including planning took about 0.25 s wall-clock.
[TA approach evaluation](src/tools/evaluation.py#L37) ·
[Shared slow-test fixture](tests/test_student.py#L208)

| Approach metric | Measured | TA criterion or check |
|---|---:|---:|
| Maximum tip deviation from straight line | $5.81\times10^{-4}$ mm | $\le 0.50$ mm |
| Maximum fixed-axis deviation | $0.00170^\circ$ | $\le 1.0^\circ$ |
| Maximum difference between translation and rotation progress | $2.89\times10^{-6}$ | $\le 0.01$ |
| Final tip position error | $2.66\times10^{-8}$ mm | $\le 0.10$ mm |
| Final orientation error | $1.89\times10^{-10}$ rad | $\le 10^{-3}$ rad |
| Peak joint speed / configured limit | 0.3270 | Limit respected |
| Peak joint acceleration / configured limit | 0.8380 | Limit respected |
| Logged travel beyond the joint limits | 0 | All joint positions in range |
| Travel, velocity, or acceleration flags | 0 | No flags raised |
| Final joint velocity | All six zero | Stopped |

A stationary goal took one sample period with no joint motion. A goal
translated 1000 mm along negative robot $x$ stopped planning at $s=0.255$
because the sampled pose had no in-range IK solution. No command was issued
for that run. The timing estimates depend on a sufficiently smooth,
reachable IK branch between samples. Verification covers the nominal path.
Performance on near-singular paths and paths crossing a wrist branch boundary
remains unmeasured.

## Step 5 — Braking-distance admittance gains

### Goal and conventions

`src/student/gains.py` computes scalar desired tip speed caps $v_S(d_S)$
from each structure's signed clearance $d_S$ in mm. `kappa_structure`
divides the speed cap by the force limit $\phi_{\max}$, giving units of
mm/(s N). For the default 5 N force limit, the 25 mm/s free-space cap gives
a gain of 5 mm/(s N), and the 5 mm/s tube cap gives 1 mm/(s N). This milestone
is the gain design section labeled Step 4 in the notebook.
[Assignment 4 handout, pp. 3–4](2026_assignment_4.pdf) ·
[Notebook](notebooks/assignment4_template.ipynb)

### Braking envelope and parameter rationale

With constant braking magnitude $a_{\rm eff}$, slowing from speed $v$ to a
target $v_0$ requires distance $(v^2-v_0^2)/(2a_{\rm eff})$. At signed
clearance $d$, let $d_0$ be the boundary of the slow region. Reserve
$b=v_{\rm free}\Delta t=0.50$ mm, the distance traveled in one 20 ms sample
at the largest command speed. Inverting the braking equation over the
remaining clearance gives the scalar command cap

$$
v_S(d)=\min\!\left(v_{\rm free},
\sqrt{v_0^2+2a_{\rm eff}\max(d-d_0-b,0)}\right).
$$

The constant lower segment, braking curve, and capped upper segment
join continuously. Finite safe speeds in the starter are positive, so the
lower segment allows progress even in a slow region. The four design
parameters are configurable in `gains.py`.

| Parameter | Default | Rationale |
|---|---:|---|
| `FREE_SPACE_SPEED_MM_S` | 25 mm/s | Handout free-space target at maximum hand force |
| `TUBE_SPEED_MM_S` | 5 mm/s | Reduces the distance needed to slow between nearby structures |
| `SAFETY_SPEED_MULTIPLIER` | 0.8 | Sets the command cap 20% below each finite safe speed |
| `BRAKING_ACCEL_MM_S2` | 5 mm/s² | Effective Cartesian deceleration used to size the curves |

The acceleration value is a design assumption below the 25 mm/s²
prismatic joint limit. Actual tip deceleration also depends on the wrist
configuration and the feasible joint commands. The square-root envelope
is an engineering adaptation of the starter's braking-distance hint and
the distance-dependent admittance idea in Lecture 9.
[TA gain hints](src/student/gains.py) ·
[Lecture 9, Medical Robots Part 2, slides 50–51](../Course_Material/lecture9_02_medical_robots_part_2.pdf) ·
[Exercise 5, Q9, p. 5](<../Course_Material/cis_i_exercise_5_-_2026(1).pdf#page=5>)

### Tube entrance and combined gain

For the type-A tube, $d_0$ is the tube radius $r_{\rm tube}$ and
$v_0=5$ mm/s. Every point in the allowed tube interior has a wall
clearance of at most $r_{\rm tube}$. The tube cap therefore applies
throughout the interior, including its centerline. On the entrance
centerline at height $z\ge0$ above the mouth, the starter distance is
$d_A=\sqrt{r_{\rm tube}^2+z^2}$. For $r_{\rm tube}=10$ mm, the 25-to-5
mm/s drop needs 60 mm of braking distance plus the 0.50 mm reserve.
The tube wall-distance interval for the transition is
$10.50\le d_A\le70.50$ mm. On the entrance centerline this spans heights
$3.20\le z\le69.79$ mm. The gain curve is evaluated beyond the hard
SDF fixture's 10 mm influence range, which gives braking room before
reaching the mouth. [Tube distance implementation](src/simulation/anatomy.py#L89)

For the type-B, C, and D structures, $d_0=d_S^{\rm safe}$ and
$v_0=0.8v_S^{\rm safe}$. The nominal slow caps are 1.6 or 2.4 mm/s for
the donuts and 0.8 mm/s for the spheres and stopper. A structure
without a finite speed limit contributes the free-space cap, with the
type-A tube handled by its entrance curve.

`kappa_combined` takes the minimum of the speed caps and divides it by
the common $\phi_{\max}$. This is equivalent to taking the minimum gain
and ensures that each structure can reduce the command. An empty scene
uses the free-space gain. The gain bounds the desired speed when the
force supplied to the admittance law is within $\phi_{\max}$.

### Workflow

```text
Structure list, signed distances, force limit
  -> for each structure: choose slow distance and speed
       tube -> radius and tube speed
       finite anatomy limit -> safe distance and scaled safe speed
       other unbounded limit -> free-space speed
  -> reserve one sample of travel -> braking curve -> cap at free-space speed
  -> minimum speed across the scene (free-space cap if empty)
  -> divide by force limit -> combined gain

Validation paths
  TA fixed and random inputs -> speed bounds, positivity, minimum gain
  actual scene distances at sampled points -> tube transition and combined caps
  original notebook -> per-structure speed curves
```

### Verification and limitations

| Status | Test or run | Measured result |
|---|---|---|
| **VERIFIED** | `python -m pytest tests/test_student.py -m 'not slow' -k 'free_space_gain or speed_limits or combined_gain' -q` | 3 passed, 16 deselected, 0.36 s wall-clock |
| **VERIFIED** | `python -m pytest tests/test_student.py -m 'not slow' -q` | 17 passed, 2 deselected, 0.43 s wall-clock |
| **VERIFIED** | `python -m pytest tests/test_simulation.py -q` | 28 passed, 0.34 s wall-clock |
| **VERIFIED** | Original notebook gain plot in IPython | Eight curves, 400 points each |
| **NOT RUN** | Cooperative controller trajectories and actual tip-speed and stopping measurements | Outside this milestone |

In a numerical sweep of 4,001 distances from $-5$ to 100 mm per structure,
all eight curves were positive, nondecreasing, and capped at 25 mm/s.
Sampling $10^{-6}$ mm on either side of the slow-region threshold, the
two curve joins, and $d_{\rm range}$ gave a largest paired change of
$6.25\times10^{-6}$ mm/s. The combined gain matched the minimum of the
individual gains at every checked scene point, including 1,001 centerline
points between the mouth and the bottom. These static geometry
evaluations gave combined caps from 0.8 to 5 mm/s inside the tube.
[TA gain tests](tests/test_student.py#L100)

| Centerline height relative to the tube entrance (mm) | Combined cap (mm/s) |
|---:|---:|
| 100.00 | 25.000 |
| 69.79 | 25.000 |
| 60.00 | 22.984 |
| 30.00 | 15.370 |
| 10.00 | 7.837 |
| 3.20 | 5.000 |
| 0.00 | 5.000 |

In a separate one-dimensional numerical check, one full-speed sample
followed by 20 ms commands braking at 5 mm/s² took 60.3 mm to reach
5 mm/s, leaving 0.2 mm of the 60.5 mm budget. This check uses a distance
closing at the full commanded speed and assumes the selected deceleration
is achievable. Actual tip-speed tracking under joint and anatomy
constraints, the effect of the centering bias on the total force, and
rest within 0.2 mm of the stopper remain to be verified in cooperative
control.

## Step 6 — Cooperative controller and first integrated run

### Goal, frames, and admittance

The cooperative controller takes over at the tube entrance after the
autonomous approach has stopped. The TA loop in
`src/student/cooperative.py` logs the tip pose and signed distances,
resolves the wrist wrench about the tip, and commands $\Delta q/\Delta t$.
The functions below use robot coordinates for the tip position, force, and
displacement. The wrench is torque first. Its last three entries give the
hand force $\phi_R$ in N.
[Assignment 4 handout, pp. 3–4](2026_assignment_4.pdf) ·
[Notebook cooperative-control section](notebooks/assignment4_template.ipynb)

`desired_tip_motion` evaluates the smallest Step 5 gain
$\kappa=\min_S v_S(d_S)/\phi_{\max}$ and adds the Step 3 radial spring
$f_{\mathrm{bias}}$. The spring stiffness and cap are 0.1 N/mm and 1 N.
The sum $f=\phi_R+f_{\mathrm{bias}}$ is scaled only when $\|f\|>\phi_{\max}$,
preserving its direction. At zero force the desired displacement is zero.

$$
f_{\rm sat}=
\begin{cases}
f & \|f\|\le\phi_{\max},\\
(\phi_{\max}/\|f\|)f & \|f\|>\phi_{\max},
\end{cases}
\qquad
\Delta p_{\rm des}=\Delta t\,\kappa f_{\rm sat}.
$$

The force limit is 5 N and $\Delta t=0.020$ s. Saturating after addition
keeps the desired speed within the combined gain's cap when the bias
reinforces the hand. The scalar gain follows the handout's simplified
translational law. The virtual spring and distance-dependent scaling use
the guidance and admittance ideas discussed in Lecture 9.
[Lecture 9, Medical Robots Part 2, slides 49–51](../Course_Material/lecture9_02_medical_robots_part_2.pdf) ·
[Exercise 5, Q8–9, p. 5](<../Course_Material/cis_i_exercise_5_-_2026(1).pdf#page=5>)

### Constrained least squares and braking

`cooperative_step` rotates the angular and displacement blocks of the
tool body Jacobian into robot coordinates, producing $J_\omega$ and
$J_p$. Let $\hat u=R_{RT}e_z$ be the tool axis and
$\hat z=R_{R,\mathrm{tube}}e_z$ be the tube axis, which is vertical in the
nominal scene. Set $P=I-\hat u\hat u^\top$ to retain only rotations that
change the tool axis. The shortest alignment rotation vector $a$ points
along $\hat u\times\hat z$ with magnitude
$\operatorname{atan2}(\|\hat u\times\hat z\|,\hat u^\top\hat z)$. The
aligned case uses $a=0$. For opposite axes, the tool's local $x$ axis
provides a perpendicular axis for the 180-degree correction.

The supplied solver minimizes

$$
\|J_p\Delta q-\Delta p_{\rm des}\|^2+
L^2\|P J_\omega\Delta q-a\|^2+
w_{\rm spin}L^2|\hat u^\top J_\omega\Delta q|^2
\quad\text{subject to}\quad
G\Delta q\le h,\quad \ell_b\le\Delta q\le u_b.
$$

The characteristic length $L=150$ mm converts angular residuals to
the displacement scale of the tool. The dimensionless spin weight
$w_{\rm spin}=10^{-4}$ regularizes the otherwise free axial spin and
penalizes the incremental spin without targeting a roll angle. The
box constraints are the Step 3 position, speed, acceleration, and
advance-braking bounds. The SDF rows use robot-frame gradients and
restrict how much clearance the next command consumes.
[Lecture 9, Medical Robots Part 2, slides 48 and 57](../Course_Material/lecture9_02_medical_robots_part_2.pdf) ·
[TA least-squares solver](src/tools/solver.py)

The stopper has an additional row with the same clearance consumption
fraction $\gamma=0.05$ and a stopper-only clearance reserve $m_D=0.05$ mm.
Its allowed inward displacement is $\gamma\max(d_D-m_D,0)$.
For the nominal 0.2 mm stop threshold and 20 ms period, the linearized
normal speed on a step crossing into the band is bounded by
$\gamma(0.2-m_D)/[(1-\gamma)\Delta t]=0.395$ mm/s. The nominal
prismatic velocity change available in one period is 0.5 mm/s. This
reserve slows the entry into the stop band without reducing the
0.2 mm stopping requirement.

The code checks solver success and finiteness, clips numerical box
residuals, and checks all SDF rows to $10^{-9}$ mm. On failure, it first
tries the increment closest to zero in each joint interval. When that
violates an SDF row, it solves a second constrained problem that
minimizes squared joint increments scaled by joint speed limits.
Both braking paths use the same motion and anatomy constraints.
If neither returns a feasible command, the function raises an error.

### Workflow

```text
Approach loop -> goal at tube entrance -> stopped robot
  -> cooperative loop: read state -> tip pose and SDF distances -> log
  -> in stop band? halt and log until stopped -> return final distance
  -> timeout? raise error
  -> tool body Jacobian and tip wrench -> force in robot coordinates
  -> add centerline spring -> saturate -> minimum gain -> desired displacement
  -> weight displacement, axis alignment, and axial spin
  -> form joint bounds and SDF rows, including stopper reserve -> solve
  -> feasible tracking increment? send dq/dt -> repeat
  -> otherwise try componentwise braking, then constrained braking
  -> feasible braking increment? send dq/dt -> repeat
  -> neither feasible: raise error before issuing a command

Validation paths
  phase-tagged TrajectoryLog -> TA approach and cooperative evaluators
  injected tracking failure -> direct and constrained braking checks
```

### Verification, tuning, and limitations

| Status | Test or run | Result |
|---|---|---|
| **VERIFIED** | `python -m pytest tests/test_student.py -m 'not slow' -q` | 17 passed, 0.40 s wall-clock |
| **VERIFIED** | `python -m pytest tests/test_student.py -q` | All 19 passed, including the full approach and cooperative tests, 3.60 s wall-clock |
| **VERIFIED** | `python -m pytest tests/test_simulation.py -q` | All 28 passed, 0.34 s wall-clock |
| **VERIFIED** | Standalone nominal run with both TA loops and both evaluators | All 14 evaluator checks passed and zero clipping flags |
| **VERIFIED** | Original notebook approach, cooperative, plotting, and CSV cells in IPython | Both phases passed and the CSV contained 4,892 logged samples |
| **NOT RUN** | Alternate hand-force profiles and extended robustness runs | Next stage |

The default simulated hand and geometry were used with `sim.create_robot()`
and `sim.build_scene()`. A shared `TrajectoryLog(scene.names)` recorded
`move_tool_to(robot, C.F_RT_START, log)` followed by
`cooperative_control_mode(robot, scene, log)`. Approach took 8.00 s and
cooperative control 89.80 s of simulated time. The standalone
cooperative phase took about 2.69 s wall-clock.
The approach metrics match Step 4. There were 401 approach samples,
4,491 cooperative samples, and 4,890 commands across the two phases.
[TA evaluation functions](src/tools/evaluation.py)

| Cooperative metric | Measured |
|---|---:|
| Final clearance to type D | 0.199038 mm |
| Final joint velocity | All six zero |
| Peak tip speed | 4.991 mm/s |
| Mean and maximum centerline deviation | 5.460 mm and 7.028 mm |
| Maximum tool tilt | 0.01627° |
| Maximum sampled shaft radius inside tube length | 7.028 mm of 10 mm allowed |
| Peak joint speed and acceleration relative to limits | 0.04922 and 1.0000 |
| Travel, velocity, and acceleration flags | 0, 0, 0 |
| Tracking solves accepted / braking fallbacks | 4,489 / 0 |

All measured joint positions were within travel limits. Minimum clearances
are positive in the following table. The speed column is the largest
finite-difference tip speed over intervals with either endpoint inside
that structure's safe region.

| Structure | Minimum clearance (mm) | Peak speed in safe region (mm/s) | Safe speed (mm/s) |
|---|---:|---:|---:|
| S1 tube | 2.97166 | No finite cap | — |
| S2 donut | 4.69025 | Region unreached | 2 |
| S3 donut | 9.93292 | Region unreached | 2 |
| S4 donut | 3.35958 | 1.597 | 3 |
| S5 donut | 0.0192924 | 1.597 | 2 |
| S6 sphere | 0.000154058 | 0.800 | 1 |
| S7 sphere | 0.000128123 | 0.800 | 1 |
| S8 stopper | 0.199038 | 0.800 | 1 |

The first run used the 150 mm axis weight with free spin and the
original SDF rows. It needed 634 tracking fallbacks, penetrated S6
by 0.0100 mm, and reached 1.407 mm/s in the S7 safe region. Adding the
small spin penalty eliminated the tracking failures and passed the
TA checks on the next run. One acceleration flag remained when the
provided halt loop commanded zero from a downward joint speed of
0.512 mm/s. With the stopper-only reserve, entry speed on that joint
fell to 0.392 mm/s and the halt finished in one sample without flags.
The 150 mm orientation length, centering spring, and Step 5 gains
kept their configured values.

In separate checks, a 20 N input saturated to the 5 mm/s tube speed
cap. An injected primary solver failure triggered a feasible braking
command in the actual simulator, slowing joint 1 from 0.75 to
0.25 mm/s. A synthetic linear fixture blocked that componentwise
command. The constrained fallback found a feasible combination of
$0.25$ and $-0.25$ mm/s on joints 1 and 2. A synthetic incompatible
fixture produced the intended infeasibility error.

The very small positive S6 and S7 clearances characterize the
nominal run at this milestone. The [final production results](#step-7--final-production-controller-and-verification)
report the later clearance, shaft, and robustness experiments.

## Step 7 — Final production controller and verification

The controller moves from the initial pose to the tube entrance with
coordinated translation and rotation, then follows the measured force
through the tube. The cooperative objective balances tip displacement,
axis alignment and radial guidance within the joint, clearance and speed
limits. The tool stops at rest within 0.2 mm of D. The required program
output is the logged tip pose and structure distances.
[Assignment handout, pp. 2–4](2026_assignment_4.pdf#page=2)

### Final formulations and settings

**Approach.** The position follows $p_0+s(p_1-p_0)$ and the orientation
follows $R_0\exp(s\log(R_0^\top R_1))$. The shared fraction integrates the
20/60/20 trapezoidal velocity profile. The duration uses finite
differences of 201 inverse-kinematics samples with
$\dot q=q'\dot s$ and $\ddot q=q'\ddot s+q''\dot s^2$. Planning uses 90%
of the joint speed and acceleration limits and rounds up to a 20 ms period.
Each sample minimizes $\|W(J_{RT}\Delta q-\eta_{\rm des})\|^2$ with
$W=\operatorname{diag}(150,150,150,1,1,1)$ in angular-then-linear body
coordinates. Position, velocity, acceleration and advance braking constrain
the joint increments in both phases.
[Approach implementation](src/student/approach.py) · [Joint bounds](src/student/virtual_fixtures.py)

**Tip fixtures.** Rotate the translation rows of the body Jacobian
into robot coordinates to form $J_p$. With gradient $g_S$ pointing
toward increasing SDF clearance, each in-range structure contributes
$-g_S^\top J_p\Delta q\le\gamma\max(d_S-m_S,0)$. The controller may consume
up to $\gamma=0.05$ of the available clearance per sample to first order.
The non-D margin is 0.25 mm. The generic D margin and the cooperative
terminal braking reserve both remain 0.05 mm. The TA loop halts when the
measured D clearance is at most 0.2 mm and records the rest state.
This adapts Lecture 9 Part II slide 48 and Exercise 5 Q9.
[Tip fixtures](src/student/virtual_fixtures.py) · [Terminal reserve](src/student/cooperative.py)

**Guarded centering and admittance.** Let $r$ be the radial offset in mm,
$e_r$ its outward unit vector rotated into robot coordinates and $e_z$
the tube axis in robot coordinates. The original magnitude is
$m_0=\min(0.10r,1)$ N. For an inserted tip off the axis and measured
insertion force $\phi_R^\top e_z<-10^{-10}$ N, the bias is

$$m=\max\bigl(m_0,\min(0.28r,2.4,\phi_R^\top e_r)\bigr),\qquad b_R=-m e_r.$$

The extra bias only acts when the hand requests enough outward motion.
It can cancel that component and preserves the radial direction when
the original bias would leave it outward. It adds no axial or tangential
force. Outside the inserted depth, on the axis, or without downward
input, the original spring applies. The small force threshold avoids
activating the guard from roundoff on horizontal input. Add the bias to
the tip-resolved hand force, saturate the sum to 5 N, then multiply by
$\Delta t\,\kappa$. This adapts the spring-like guidance of Lecture 9
Part II slide 49. [Guarded spring](src/student/intent_bias.py) ·
[Force and displacement](src/student/cooperative.py)

**Shaft rows.** Clip the 150 mm shaft centerline to the tube's axial
interval. The radial norm along a straight segment is convex, so its
maximum occurs at a clipped endpoint. The tip fixture covers the tip.
At another endpoint let $\ell$ be the offset from the tip in mm, $a$
the unit shaft axis, $J_\omega$ the robot-frame angular Jacobian, and
$R_C$ the tube orientation in robot coordinates. The fixed-offset
point Jacobian in tube coordinates is $J_\ell=R_C^\top(J_p-[\ell a]_\times J_\omega)$.
An endpoint on an end plane can slide along the shaft. There $J_\ell$
becomes $(I-a_C e_{z,C}^\top/a_{C,z})J_\ell$, where $a_C=R_C^\top a$.
Project onto the outward radial unit vector and limit the predicted
radius increase to $0.05\max(r_{\rm tube}-0.05\,{\rm mm}-r_\ell,0)$.
These tube-only rows apply to both tracking and braking, consistent
with the simplified shaft scope. [Shaft fixture implementation](src/student/shaft_rows.py) ·
[Assignment handout, p. 4](2026_assignment_4.pdf#page=4)

**Braking envelope and orientation.** The speed cap in mm/s is
$v_S=\min(25,\sqrt{v_{{\rm low},S}^2+2a_{\rm eff}\max(d-d_{{\rm slow},S}-25\Delta t,0)})$,
with $a_{\rm eff}=3$ mm/s². The reserve subtracts one sample of free-space
travel. The tube uses its radius and 5 mm/s as the low-speed threshold
and cap. Structures B, C and D use $d_S^{\rm safe}$ and $0.8v_S^{\rm safe}$.
The combined gain is the minimum envelope divided by 5 N. The controller
tracks the desired translation and shortest tool-to-tube tilt correction
with a 150 mm angular scale. The axial spin squared term has a weight of
$10^{-4}$. After a rejected solve, try the jointwise feasible increment
nearest zero, then a constrained minimum-speed braking solve if needed.
If braking is infeasible, report failure.
[Starter braking hint and gain implementation](src/student/gains.py) ·
[Controller and fallback](src/student/cooperative.py)

### Execution and validation workflow

~~~mermaid
flowchart TD
    Start["Notebook creates robot, scene and TrajectoryLog"]
    Planning["move_tool_to → plan_approach samples IK and determines T"]
    Approach["Read and log pose → test approach goal"]
    Goal{"Pose reached at end of profile?"}
    ATime{"TA approach timeout?"}
    ASolve["Interpolate next pose → approach_step"]
    AFail["Raise on timeout or failed solve"]
    ACommand["Send Δq/Δt"]
    Read["Halt approach → cooperative_control_mode reads and logs pose and SDFs"]
    D{"D ≤ 0.2 mm?"}
    Time{"TA cooperative timeout?"}
    Wrench["Resolve measured wrist wrench at tip and rotate into robot frame"]
    Bias["desired_tip_motion → guarded spring, saturation, minimum gain"]
    Rows["cooperative_step → tip SDF rows, shaft rows and joint bounds"]
    Try["Solve translation and orientation tracking"]
    Brake["Use feasible braking fallback after rejected solve"]
    Send["Send Δq/Δt"]
    Fail["Raise and retain partial trajectory"]
    Halt["TA halt records the final stopped state"]
    Evaluate["TA evaluators check both phases → nominal notebook writes trajectory.csv"]
    Profiles["Robustness and 23-profile replay → same controller loops"]
    Unit["Independent official unit and simulator tests"]
    Start --> Planning --> Approach --> Goal
    Goal -- Yes --> Read
    Goal -- No --> ATime
    ATime -- Yes --> AFail
    ATime -- No --> ASolve --> ACommand --> Approach
    ASolve -. Solve failure .-> AFail
    Read --> D
    D -- Yes --> Halt --> Evaluate
    D -- No --> Time
    Time -- Yes --> Fail
    Time -- No --> Wrench --> Bias --> Rows --> Try
    Try -- Feasible --> Send --> Read
    Try -- Rejected --> Brake
    Brake -- Feasible --> Send
    Brake -- Infeasible --> Fail
    Start --> Profiles --> Evaluate
    Start -. Test suite .-> Unit
~~~

### Experimental choices and trade-offs

In the original clearance sweep, both 0.05 and 0.25 mm passed the
six-case screen. The smallest measured internal clearance rose from
0.0500 to 0.2500 mm, with a largest paired slowdown of 2.22%.
The 1 and 2 mm variants each timed out on the three sustained pushes
in that screen. The trapezoid keeps a constant-speed cruise as called
for in the approach description. The tested quintic also passed the
approach evaluation and reduced peak joint jerk by 96.8%, with a
0.16 s longer approach and no constant-speed interval.

At 0.25 mm non-D clearance, the original spring passed 12/15 development
cases and 7/8 held-out cases. Two sustained pushes stalled against
simultaneous wall and anatomy constraints. The third was still descending
slowly near S7 at timeout. Single changes to stiffness or cap recovered
none of the three. A static 0.28 N/mm and 2.4 N spring recovered all three
but could overcome the hand's radial request. Its median delay versus
the original spring on the 12 common development passes was 4.09 s,
versus 2.17 s for the guard at the same 5 mm/s² envelope. The SDF-gated
trials recovered at most two. The final controller completed the three
former timeouts in 190.36, 97.44 and 179.00 s. It completed the fresh
baseline timeout in 103.78 s.

The controlled 36-pose tilted-shaft probe found 29 crossings using tip
constraints alone and zero with the shaft rows. The final combination
also had zero crossings in those probes. An identical-state replay
isolated about 35 µs median added CPU time per sample for the shaft
rows, roughly 0.18% of the 20 ms period.

Compared with the guarded spring and shaft rows at 5 mm/s², the final
3 mm/s² envelope lowered median paired 99th-percentile tip acceleration
by 39.4% in development and 36.7% in fresh validation. Median RMS tip
acceleration fell 7.6% and 7.3%. Median completion time increased by
1.50 s and 1.60 s. Both settings passed the same profiles. Compared
with the 0.25 mm baseline, the final nominal run was 6.76 s slower and
the longest shared-case slowdown was 18.26 s on the notebook +x push.
[Lateral recovery figure](experiments/final_integration/report_evidence/lateral_recovery.png)

### Verified production results

The official suite passed **47/47**. The separate simulator group passed
**28/28** and the quick student group passed **17/17**, with the two slow
tests included in the full suite. All 12 notebook code cells executed
in a clean Jupyter kernel and saved 10 figures. The nominal run and all
four original robustness scenarios passed. The notebook CSV has **5,239**
data rows. Its time, pose, joint and distance values match the independent
nominal run to CSV precision. [Executed notebook](notebooks/assignment4_template.ipynb) ·
[Required trajectory](notebooks/results/trajectory.csv)

| Notebook run | Cooperative time (s) | Stopped D clearance (mm) |
|---|---:|---:|
| Nominal | 96.74 | 0.19461 |
| No wobble | 101.24 | 0.19461 |
| 0.6 rad tilt | 104.42 | 0.19605 |
| Fast wobble | 106.30 | 0.19542 |
| Constant +x push | 100.00 | 0.19372 |

The approach ended at rest in **8.00 s** with maximum linear path
deviation **0.000581 mm**, rotation-axis deviation **0.00170°**, and
maximum translation/rotation fraction mismatch **2.89 × 10⁻⁶**.
Approach joint speed and acceleration peaked at 32.70% and 83.80%
of their limits. In the nominal cooperative run, peak tip speed was
4.974 mm/s, mean radial deviation was 4.626 mm, maximum tilt was
0.01627°, and maximum inserted shaft radius was 6.330 mm.
[Nominal motion figure](experiments/final_integration/report_evidence/nominal_motion.png) ·
[Nominal structure table](experiments/final_integration/report_evidence/nominal_clearances.csv)

All **23/23** final profiles passed against the integrated source,
including **15/15** development and **8/8** frozen fresh profiles.
Every trajectory array matched the approved study counterpart exactly.
There were zero penetrations, safe-speed violations, clipping flags,
or rejected tracking solves. The D stop interval was **0.19352–0.19969 mm**.
The minimum B/C clearance was **0.25000 mm** to the reported precision
and the minimum including the tube wall was **0.24422 mm**. The maximum
inserted-shaft radius was **9.75578 mm** of 10 mm. Measured speed in each
structure's safe region stayed at or below 80.0% of the relevant limit
to the reported precision. Simulated cooperative times ranged from
77.32 s to 190.36 s. [Per-profile results](experiments/final_integration/report_evidence/validation_profiles.csv) ·
[Exact summary metrics](experiments/final_integration/report_evidence/validation_summary.json)

### Remaining limitations

The 0.25 mm margin is a first-order target. A finite step along the
curved wall produced the slightly lower measured clearance above.
Shaft validation uses a centerline model and short tilted-start probes.
It does not cover finite shaft radius, shaft contacts with internal
anatomy, or recovery from a penetrated state. A sustained force with no
feasible component or insufficient insertion can still leave the tool
stationary. The tested profiles establish these simulation results
under the supplied model and limits.
