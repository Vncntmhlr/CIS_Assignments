# CIS I — Assignment 4 Classroom Mathematical Methods

**Purpose:** A local mathematical reference for Assignment 4 (Robot Virtual Fixtures), EN.601.455/655, Fall 2026. Consult this document before choosing methods; use the original sources to verify notation and citations. This is a method-selection guide, not a completed controller, a claim of validation, or a specification overriding the TA starter. The student must choose and understand the actual virtual-fixture formulation, gain curves and design parameters before implementation.

## 0. Sources and navigation

Paths below are relative to the repository root. PDF pages are **1-based physical PDF pages**; slide numbers are the printed slide numbers, not PDF page indices.

| Key | Local source |
|---|---|
| A4 | `assignment4/2026_assignment_4.pdf` (Nov. 21, 2026), pp. 1–6 |
| E5 | `Course_Material/cis_i_exercise_5_-_2026(1).pdf` (Nov. 3, 2026), pp. 1–6 |
| L2 | `Course_Material/lecture2_frames.pdf` (2025), pp. 1–61 |
| L4-LS | `Course_Material/lecture4_mathreview_leastsquaresreview.pdf`, pp. 1–6 |
| L9-I | `Course_Material/lecture9_medical_robots_part_1.pdf` (2022), pp. 1–30 |
| L9-II | `Course_Material/lecture9_02_medical_robots_part_2.pdf` (2024), pp. 1–31 |
| Starter | `assignment4/README.md`, `notebooks/assignment4_template.ipynb`, `src/student/`, `src/tools/`, `src/simulation/`, `tests/` under `assignment4/` |

The official starter was inspected at `LCSR-CIIS/CIS_I_Course`, `main`, commit `1cd6d42ee0a7b8adfe08984eee5f0d184ff606a2`. Check the locally imported version before depending on any interface. The source folder is `assignments/assignment4/` upstream. The starter also imports the upstream Assignment 2 robot and `data_types` packages; use compatible, isolated course dependencies rather than changing completed student assignments.

**Provenance labels:** `[COURSE]` lecture/exercise method; `[A4]` assignment/starter requirement; `[DERIVED]` algebraic adaptation of those methods; `[ENGINEERING]` candidate numerical/design choice requiring justification and testing. Do not cite an engineering recommendation as a formula stated by the professor.

| Student module | Main sources (printed slides / PDF pages) |
|---|---|
| `jacobian.py` | L2 pp. 11–12, 17–18, 31–35, 49–54, 57; L9-I slides 20–24 (pp. 9–11), 56–57 (pp. 27–28); E5 Q3–4 (p. 4); A4 pp. 1, 5 |
| `wrench.py` | A4 p. 3; starter `wrench.py` / README correction; L2 pp. 7–12 for frame algebra |
| `virtual_fixtures.py` | L9-I slides 42–48 (pp. 20–23), 52–54 (pp. 25–26), 58–61 (pp. 28–30); L9-II slides 8 (p. 4), 15–16 (p. 8), 31–34 (pp. 14–15), 47–55 (pp. 21–25); E5 Q2, Q9–10 |
| `approach.py` | L9-II slides 56–57 (pp. 25–26); E5 Q5–7 (p. 4); A4 p. 3 and starter trajectory hints |
| `gains.py` | L9-I slides 31–33 (pp. 15–16); L9-II slides 48–54 (pp. 21–24); E5 Q8–9 (p. 5); A4 pp. 2–4 and starter gain hints |
| `cooperative.py` | L9-I slides 43–49 (pp. 21–24), 51–57 (pp. 25–28); L9-II slides 15–16 (p. 8), 48–55 (pp. 21–25); A4 pp. 3–4 |
| All optimization modules | L4-LS slides 1–10 (pp. 1–5): LS and orthogonal decomposition; L9-I slide 47: constrained LS |

Prefer these local sources. Do not load all PDFs for every step; open the relevant pages when checking a formula, selecting a method, or recording a report citation.

## 1. Assignment scope and common notation

[A4] Two phases: (1) autonomous synchronized straight-line translation and fixed-axis rotation to the tube entrance, starting and ending at rest; (2) force-driven cooperative motion through the tube, avoiding forbidden anatomy, staying near its axis and keeping the tool axis near vertical, ending at rest within 0.2 mm of type-D stopper without penetration. Log actual tool poses, joint states and relevant structure distances. Use the official evaluation functions and tests; passing unit tests alone is not sufficient to establish design quality.

- `R`: robot base; `W`: wrist; `T`: tool-tip frame; `C` or `tube`: anatomy reference; `S`: individual structure frame. `F_AB=[R_AB,p_AB]` maps coordinates from B to A. `F_AC=F_AB F_BC` and `F_AB^-1=[R_AB^T,-R_AB^T p_AB]`.
- `q` has six components: three prismatic (mm) and three revolute (rad). `dq` is a **joint increment**, not a velocity. `dt=0.020 s`, `qdot_cmd=dq/dt`. Angular quantities precede translational quantities in `eta=[alpha;epsilon]`; torque precedes force in `zeta=[tau;phi]`. Use mm, rad, s, N, N mm consistently.
- `F_RT=F_RW F_WT`; `F_RS=F_tube F_S`; `x_S=F_RS^-1 p_RT`. Distinguish point transformation (rotation plus translation) from free vector transformation (rotation only).
- `sk(a)b=a×b=-sk(b)a`. `R sk(a) R^T=sk(R a)`. Rotations must be proper orthogonal matrices.
- **Right perturbation:** `F(q+dq) ≈ F(q)[I+sk(alpha),epsilon]`, `eta=J_body(q)dq`. `alpha` and `epsilon` are expressed in the moving frame; `epsilon` is the incremental displacement of its origin expressed there. Do not use Assignment 3's left-perturbation convention.

[A4] Read the current `constants.py` for numerical specifications. The inspected starter specifies radius 10 mm, tube length 100 mm, `F_WT=[I,(0,0,-150)]`, `F_start=F_tube=[I,(750,300,300)]`, force limit 5 N and free-space nominal speed 25 mm/s. Prismatic speed/acceleration limits are 100 mm/s and 25 mm/s²; revolute limits are pi/6 rad/s and pi/24 rad/s². Joint 2 starts the cooperative phase at its upper travel limit. Do not hardcode duplicate constants or assume a requested tip motion is reachable. There is no hidden kinematic calibration error in this starter. The assignment intentionally simplifies detailed tool-shaft/anatomy intersections; do not implement Exercise 5's full uncertain-registration or shaft collision system as a new requirement.

**Source discrepancies:** starter README/constants document the handout wrench matrix typo, the ZYX interpretation of initial pose angles (distinct from the wrist joint chain), bounded hand-force wobble, and the simulator's velocity → acceleration → travel clipping order. Use the actual starter convention and explain any substantive discrepancy; do not silently edit the simulator.

## 2. Jacobians (`jacobian.py`)

### 2.1 Small frames and frame changes

[COURSE: L2 pp. 34–35; L9-I slides 21, 56–57] For `F=[R,p]`, body increment `[alpha_b;epsilon_b]` and left increment `[alpha_l;epsilon_l]` are related by `DeltaF_l F = F DeltaF_b`.

Expanding rotations and positions to first order gives:

$$\alpha_b=R^T\alpha_l,\qquad \epsilon_b=R^T(\epsilon_l-\operatorname{sk}(p)\alpha_l).$$

$$J_b=\begin{bmatrix}R^T&0\\-R^T\operatorname{sk}(p)&R^T\end{bmatrix}J_l.$$

Important: a **left perturbation translation** `epsilon_l` is not generally the robot-coordinate displacement of the frame origin. The latter is `alpha_l × p + epsilon_l = R epsilon_b`. If starting from the geometric Jacobian of the origin, rotate its angular and linear blocks separately, with no additional translation term.

### 2.2 Analytic wrist Jacobian

[A4: p. 5; starter `jacobian.py`] The nominal kinematic chain is

$$F_{RW}=F_c(q_1,q_2,q_3)F_{cw}F_w(q_4,q_5,q_6)F_{we},$$

with `F_c=[I,(q1,q2,q3)]`, `F_cw=[I,(500,0,0)]`, `F_w=[Rx(q4) Ry(q5) Rz(q6),0]`, `F_we=[I,(100,0,0)]`. Let `o=(q1+500,q2,q3)` be the common rotational joint center and `p_W` the wrist-frame origin returned by forward kinematics. The rotation axes expressed in R are

$$\omega_4=e_x,\quad\omega_5=R_x(q_4)e_y,\quad\omega_6=R_x(q_4)R_y(q_5)e_z.$$

[DERIVED] Geometric columns at the wrist origin, expressed in R, are

$$j_k^g=\begin{cases}[0; e_k],&k=1,2,3,\\[\omega_k;\omega_k\times(p_W-o)],&k=4,5,6.\end{cases}$$

Transform to the required body Jacobian by

$$J_{RW}=\operatorname{diag}(R_{RW}^T,R_{RW}^T)J^g.$$

The wrist-chain product is **Rx Ry Rz**, not the ZYX initial-pose convention. Respect intermediate rotations and the 100 mm lever arm. Use the actual provided forward kinematics to cross-check. For a general serial chain, use each revolute joint's own axis origin rather than assuming a common center.

### 2.3 Tool offset Jacobian

[COURSE: E5 Q3; L9-I slides 56–57; DERIVED] Given `F_WT=[Q,r]` constant,

$$F'_{RT}=F_{RW}\Delta F_W F_{WT}=F_{RT}(F_{WT}^{-1}\Delta F_W F_{WT}).$$

Therefore `DeltaF_T=F_WT^-1 DeltaF_W F_WT`. Expanding:

$$\alpha_T=Q^T\alpha_W,\qquad\epsilon_T=Q^T(\epsilon_W+\alpha_W\times r)=Q^T(\epsilon_W-\operatorname{sk}(r)\alpha_W).$$

$$J_{RT}=\begin{bmatrix}Q^T&0\\-Q^T\operatorname{sk}(r)&Q^T\end{bmatrix}J_{RW}.$$

For the actual tool offset `Q=I`, but the public API and tests also use rotated tool frames. Keep the general formula. The robot-coordinate tip displacement Jacobian and angular Jacobian are

$$J_p=R_{RT}J_{RT}[3:6,:],\qquad J_\omega=R_{RT}J_{RT}[0:3,:].$$

The notation `[3:6,:]` uses Python zero-based slicing; both are 3×6. `dp_R=J_p dq` and `domega_R=J_omega dq`. Use these for robot-coordinate forces and gradients, not the unrotated body Jacobian blocks.

[ENGINEERING] Verify analytic columns against `pose_error_body(F(q),F(q+h e_k))/h` or central differences as in the official tests. Check multiple joint poses, nonidentity `F_WT` rotation, singular configurations and correct units. Finite differences are a useful independent validation, not a reason to discard an available analytic formula.

## 3. Wrenches (`wrench.py`)

[A4: p. 3; starter README and wrench tests] Wrench is torque followed by force, measured about a specified origin. Force is independent of the reference point, but torque is not. The handout matrix has a documented typo; derive the physically correct transform.

Let `F_WT=[Q,r]`, `r` the position of the tool tip in wrist coordinates. The moment about W is the moment about T (in W coordinates) plus `r×phi_W`. Thus

$$\phi_T=Q^T\phi_W,\qquad\tau_T=Q^T(\tau_W-r\times\phi_W).$$

$$\zeta_T=\begin{bmatrix}Q^T&-Q^T\operatorname{sk}(r)\\0&Q^T\end{bmatrix}\zeta_W.$$

To express the **same wrench about the tool tip** in robot coordinates, use `zeta_RT=diag(R_RT,R_RT) zeta_T`. Do not add the lever arm to the robot base unless explicitly computing the moment about that different origin. The handout's `R_RW` equals `R_RT` for its nonrotated tool; the starter API expects `R_RT` in general. The cooperative law uses only the translational force, not torque, as required by A4 p. 4.

[DERIVED check] Power is invariant under compatible wrench/twist changes: `zeta_W^T eta_W = zeta_T^T eta_T` for the first-order increments at their respective origins. Test a pure force, nonzero torque, rotated tool and reconstruct `tau_W=Q tau_T+r×phi_W`. Do not confuse the wrench transform with the motion Jacobian transform.

## 4. Constrained least squares and joint limits (`virtual_fixtures.py`)

### 4.1 Standard controller optimization

[COURSE: L9-I slides 23, 43–48; L9-II slides 8, 15–16; L4-LS slides 1–10]

$$\min_{dq}\sum_i w_i\|A_i dq-b_i\|^2\quad\text{s.t. }Gdq\le h,\quad l\le dq\le u.$$

Substitute all task-space increments using the appropriate Jacobian. Stack objectives as rows of `A` and `b`, scaling each block by `sqrt(w_i)` when `w_i` denotes the coefficient of its squared norm. Hard constraints encode requirements; soft objectives express preferences. Do not replace mandatory collision/limit constraints by a large objective weight alone. Rotation (rad) and displacement (mm) have different scales; explicitly justify their relative weighting.

Ordinary unconstrained LS: `dq=A^+ b`, preferably QR/SVD rather than explicit normal-equation inversion. This is not a replacement for the constrained solve. Use the supplied `LsqProblem` / `solve_lsqlin` in `src/tools/solver.py` and inspect their actual API. Check return status, finite results and constraint residuals. If near rank deficiency, optional regularization `lambda^2 ||D dq||²` is a candidate, not a mandatory course formula; scaling and its task-error tradeoff must be tested. Do not silently replace the provided solver.

[COURSE] L9-II slides 31–34 discuss soft constraints and barrier costs; slides 37–45 compare linear and nonlinear formulations. Prefer the starter's linear constrained LS with frequent relinearization. A nonlinear solver, slack, or another approximation is justified only for an actual limitation. Never soften a safety constraint just to achieve convergence.

### 4.2 Position, velocity and acceleration

[COURSE: E5 Q2; A4 pp. 2, 5; DERIVED] From one-step position `q+dq`, commanded velocity `dq/dt` and velocity change `dq/dt-qdot`:

$$q_{min}-q\le dq\le q_{max}-q,$$
$$-\dot q_{max}dt\le dq\le \dot q_{max}dt,$$
$$\dot q\,dt-\ddot q_{max}dt^2\le dq\le \dot q\,dt+\ddot q_{max}dt^2.$$

Intersect componentwise:

$$l=\max(q_{min}-q,-\dot q_{max}dt,\dot q\,dt-\ddot q_{max}dt^2),$$
$$u=\min(q_{max}-q,\dot q_{max}dt,\dot q\,dt+\ddot q_{max}dt^2).$$

These are six lower and six upper bounds, equivalent to `G=[I;-I]`, `h=[u;-l]`. Use the provided measured `qdot`, not an assumed previous command if they differ. A tiny numerical tolerance/margin may be needed, but keep feasible equality at a travel limit (zero increment allowed). If any `l>u`, the windows do not overlap; do not fabricate a feasible interval or pretend clipping is success.

[ENGINEERING] One-step feasibility alone does not guarantee future stopping feasibility. Anticipate travel limits with a braking envelope, especially joint 2. For remaining upper-limit distance `s>=0`, a continuous conservative design starts from `v²<=2 a s`; account for discrete steps and actual acceleration limits when using it. One exact discrete check for velocity magnitude `v` commanded now is `d_stop(v)=dt sum_{j=0}^{ceil(v/(a dt))-1} max(v-j a dt,0)` (command this velocity for one period, then brake maximally). This is a derived design aid, not a lecture requirement. It can be used to bound inward speed without relying on simulator clipping. If the existing state is already infeasible, diagnose the cause and use a verified safe braking/failure path; no universal recovery command exists.

[COURSE: L9-I slide 49; E5 Q1] Fixed-period control separates calculation from output to avoid variable optimization time changing command timing. In A4, the provided simulation loop advances time on `send_command(dq/dt)`; do not add a one-sample delay or real-time sleeping to the starter just to mimic the lecture. Respect its actual interface.

## 5. Autonomous approach (`approach.py`)

[COURSE: L9-II slides 56–57, E5 Q5–7; A4 p. 3] The desired translation is straight and rotation is around a single axis. Both must use the same scalar progress variable `s(t)` in [0,1]. The lecture's remaining-time fraction is equivalent to a forward progress variable. Let `F_0=[R_0,p_0]`, `F_g=[R_g,p_g]`.

$$p(s)=p_0+s(p_g-p_0),\qquad R(s)=R_0\exp(s\operatorname{sk}(a)),\quad a=\operatorname{Log}(R_0^T R_g).$$

Here `Log` denotes the 3-vector rotation logarithm, not an elementwise logarithm. The two formulae use a common `s`, not separate independent schedules. Use the provided `rot_log`, `rot_exp`, and frame helpers; do not linearly interpolate matrix entries or Euler angles. Check endpoints, halfway displacement, halfway rotation angle and fixed axis, zero translation/rotation, and near-pi rotation cases.

[COURSE] For constant progress speed the motion duration satisfies `T >= max(||p_g-p_0||/v_max, ||a||/omega_max)`. This explains the coordinated speed selection in slide 56, but alone does not enforce joint accelerations or start/end rest.

### 5.1 Feasible time parameterization

[A4: starter `plan_approach` hint] Sample the path using `robot.tool_inv_kins(F(s),seed)` with branch-continuous seeds. Verify joint ranges and continuity. Estimate path derivatives with respect to **dimensionless s**, not time:

$$\dot q=q'(s)\dot s,\qquad \ddot q=q'(s)\ddot s+q''(s)\dot s^2.$$

For a monotone profile with `s(0)=0`, `s(T)=1`, `sdot(0)=sdot(T)=0`, verify each component against `qd_max` and `qdd_max` over the trajectory. Finite sampling is evidence, not an analytical guarantee for every point. A discontinuous IK branch must be diagnosed, not smoothed away and called the original path.

[ENGINEERING] Candidate time profiles: (a) trapezoidal/triangular progress speed, nearly uniform in its cruise segment, or (b) smooth polynomial progress if warranted. For symmetric trapezoidal progress, choose `a_s>0`, `v_s>0`; ramp time `t_a=v_s/a_s`, cruise time `t_c=(1-v_s^2/a_s)/v_s` when nonnegative. If the cruise time is negative, use a triangular profile with `v_peak=sqrt(a_s)` and no cruise. Integrate progress speed piecewise so total distance is 1; clamp outside the time interval. Joint acceleration includes the curvature term even in cruise. A conservative design can use sampled envelopes `M1_k=max|q'_k|`, `M2_k=max|q''_k|`, enforcing `M1_k v_s<=qd_max,k` and `M1_k a_s+M2_k v_s²<=qdd_max,k`, with sampling margins and end-to-end verification. This is a candidate adaptation, not a prescribed final profile or tuned choice. An alternative is time-scaling a fixed normalized profile: velocities scale as `1/T`, accelerations as `1/T²`.

### 5.2 One-period pose tracking

[COURSE: L9-II slide 57; DERIVED] Given current `F=[R,p]` and next intermediate target `F_d=[R_d,p_d]`, the body-frame pose error is

$$e=\begin{bmatrix}\operatorname{Log}(R^T R_d)\\R^T(p_d-p)\end{bmatrix}.$$

Solve `min ||W (J_RT dq-e)||²` subject to joint motion bounds, using the supplied solver. `W` contains residual scales, not squared-norm coefficients. Recompute at every period. The desired pose is the **next** time sample; don't command an entire long path in one linearized step. No need to compute an SE(3) logarithm with coupled translation if the starter uses the separate rotation log and body translation above. In E5 Q6/Q7, deficient robots minimize unreachable task residual and detect lack of progress; redundant robots add secondary goals such as staying near joint midpoints. These are general class methods, not extra required A4 behaviors for the nominal six-joint robot.

[ENGINEERING] Verify the actual logs: straight-line cross-track error, fixed-axis orientation error, translation/rotation progress agreement, joint speed/acceleration, endpoint pose, final stopped velocity and command-limit flags. Follow the supplied `move_tool_to` loop and its termination criteria, unless a documented blocker requires permission to change it. Do not treat simulator clipping as a successful profile.

## 6. Signed distance and virtual fixtures (`virtual_fixtures.py`)

### 6.1 Geometry and gradient

[COURSE: L9-II slides 47–49; A4 pp. 3–4] For each structure, use the supplied SDF and gradient API. In the starter, positive distance means allowed space, zero the boundary, negative penetration. In particular the tube's interior is allowed: its radial wall distance inside the tube is `r_tube - sqrt(x²+y²)`, not the SDF of a solid cylinder with forbidden interior. Use the supplied finite tube/end geometry, not a replacement infinite-cylinder formula. The provided structures include tube, torus/donut, sphere and half-plane; the starter README warns that the handout's donut core formula is inconsistent with a torus. Do not rewrite geometry functions for the controller.

For a structure pose `F_RS=[R_RS,p_RS]`:

$$x_S=R_{RS}^T(p_R-p_{RS}),\quad d_S=D_S(x_S),\quad g_R=R_{RS}\nabla D_S(x_S).$$

`distance_at(p_R)` and `gradient_at(p_R)` already do the appropriate transformations. Do not rotate twice. The gradient of an exact differentiable SDF has unit norm and points toward increasing clearance; at singular/nondifferentiable locations, e.g. some symmetry axes, check the supplied gradient behavior rather than blindly dividing by its norm. In free space far from a structure, omit its fixture if the starter marks it inactive; consider motion over the upcoming step when choosing a safety margin.

### 6.2 Linearized nonpenetration

[COURSE: L9-II slide 48; L9-I slides 52–54] Taylor expansion gives

$$D_S(p_R+dp_R)\approx d_S+g_R^Tdp_R=d_S+g_R^TJ_p dq.$$

For a selected minimum clearance `m_S>=0`, a linear row is

$$-g_R^T J_p dq\le d_S-m_S.$$

Stack one row per relevant structure, returning shape `(0,6)` and `(0,)` if none are relevant. The sign is important: a motion toward anatomy decreases `d`, so it is the negative gradient that consumes clearance. If the current distance is already below the proposed margin, requiring immediate restoration can be infeasible. For recovery from penetration, E5 Q9 requires no deeper motion (`g_R^T J_p dq>=0`); an additional recovery goal can favor increasing distance. Do not silently allow further penetration. Distinguish a no-penetration requirement from a chosen additional margin; verify feasibility, discrete nonlinear distance after stepping, and stopping behavior.

[ENGINEERING] A clearance-consumption bound such as `g_R^T dp_R >= -gamma(d_S-m_S)` for `0<gamma<=1` when outside the margin can provide gradual approach. Its linearized interpretation is that at most a fraction `gamma` of clearance can be consumed per sample. The parameter is a design choice. A type-D margin must not prevent reaching the required 0.2 mm stop band. A first-order constraint does not alone guarantee finite-step nonpenetration on curved geometry: measure actual SDFs and choose step size, margins, and braking consistently. At `d=0`, motion along the boundary is only a first-order statement.

### 6.3 Centerline guidance

[COURSE: L9-II slide 49, spring model guiding; L9-I slides 58–61, path guidance] For tube coordinates `x=F_tube^-1 p_R`, the centerline projection is `(0,0,x_z)`. The perpendicular offset is `e_perp=(x_x,x_y,0)`. A simple candidate bias in robot coordinates is

$$f_{bias}=-k_c R_{tube} e_{perp}.$$

`k_c` is in N/mm if this is a force bias. It is a **soft guidance term**, not the collision constraint. Its magnitude may be capped/smoothed so it does not dominate the hand force, and it must vanish on the centerline. The final admittance calculation must also bound the total desired speed after adding the bias. L9-II slide 49 presents a related displacement bias toward a path, not this exact A4 force-bias formula; this is a derived adaptation. Geometry may require moving away from the centerline to avoid obstacles. Don't penalize that deviation as a hard violation if the assignment specifies a preference.

## 7. Variable admittance and speed profiles (`gains.py`)

### 7.1 Classroom directional admittance

[COURSE: L9-I slides 31–33; L9-II slides 50–51, 53–55; E5 Q8–9] Admittance maps applied force to desired movement. For a unit SDF gradient `g`, decompose the force `f` into normal and tangential components: `f_n=(g^T f)g`, `f_t=f-f_n`. One lecture model is

$$C(f)=\begin{cases}\kappa_1 f,&g^T f\ge0,\\\kappa_1 f_t+\kappa_2 f_n,&g^T f<0.\end{cases}$$

Choosing a smaller inward gain reduces approach speed while retaining escape/tangential movement. Slide 51 uses a free-space command followed by dimensionless scaling factors; slide 54 applies such modifications sequentially for multiple fields. E5 Q9 names its inward and other-direction gains differently from slide 50; map by physical meaning, not by matching subscripts. Sequential directional modification can depend on structure order. It does not automatically prove compliance with every simultaneous hard constraint.

### 7.2 Actual A4 scalar gain interface

[A4: pp. 2–4; `gains.py` and tests] The starter asks for scalar `speed_limit(structure,d)`, `kappa_structure(structure,d,phi_max)` and `kappa_combined(structures,distances,phi_max)`. Do **not** implement the full Exercise 5 directional matrix law in place of this API. A course-consistent scalar choice is based on the most restrictive speed cap:

$$\kappa_S(d)=v_S(d)/\phi_{max},\qquad \kappa_{combined}\le\min_S\kappa_S(d_S).$$

Nominal free-space gain from A4 is `V_FREE/PHI_MAX` (25/5 = 5 mm/(s N) with inspected constants). A gain must be positive in the tested distance domain and cannot imply a speed above the free-space maximum. For finite `v_safe`, require `v_S(d)<=v_safe` for `d<=d_safe`, with a justified margin for actual velocity tracking. The tube type A has no finite safe-speed threshold in the starter; handle infinity without arithmetic such as `inf-inf`. For cooperative travel the design may need a lower effective top speed inside the tube. Read all structure specifications and do not invent universal thresholds.

The candidate curve is chosen by the student. Two useful families:

- [COURSE-inspired] A piecewise-linear curve between safe-region speed and outer-region speed, e.g. `u=clip((d-d_safe)/(d_range-d_safe),0,1)` and `v=v_low+(v_high-v_low)u`. Use a valid range and positive `v_low`; enforce `v_low<=v_safe`. This is an illustrative parameterization, not the final design. Verify that braking is possible over the transition range.
- [ENGINEERING / starter hint] Braking-aware envelope from `v²-v_safe²<=2 a_eff max(d-d_safe,0)` gives `v<=sqrt(v_safe²+2 a_eff max(d-d_safe,0))`. Cap by the selected outer speed, allow for latency, step distance, curvature and changing direction. `a_eff` is a **Cartesian achievable deceleration** estimate, not automatically equal to a joint acceleration limit. A conservative bound must be justified by kinematics/actual simulated tracking. A curve that jumps at the influence boundary may be untrackable; test continuity and transition behavior.

The speed cap from the minimum gain is for desired velocity when force magnitude is bounded. It is not a guarantee of the actual velocity: the robot has acceleration limits, the centering bias can add force, and the optimizer can trade off objectives. Validate measured speed at each structure and throughout deceleration. If needed, include additional feasible linear constraints or a conservative approximation to a norm cap, and justify the choice. Componentwise limits of `v_max` on all three axes allow norm up to `sqrt(3)*v_max`; don't confuse box limits with Euclidean speed limits. Using a box with component caps `v_max/sqrt(3)` is sufficient but conservative.

### 7.3 Terminal stopping near D

[A4] `stop_distance=0.2 mm`. The provided cooperative loop calls `robot.halt()` when within that distance, which may take more than one sample. Therefore it is not sufficient to limit the next position to nonpenetration or to assume zero command causes immediate rest. Design the final approach speed and clearance-consumption constraints so that the **actual stopped tip** is in the required band `0<=d_D<=0.2 mm` after braking. The gain tests require positive gains, so do not zero the gain permanently outside the stop band. A braking-aware cap based on remaining clearance, with nonzero progress until entering the stop band, is one candidate. Check direction of motion, state velocity, discrete step distance, and any potential lateral effects. Do not tune by changing the stopper, stop tolerance, or tests.

## 8. Cooperative constrained control (`cooperative.py`)

[A4] Use only the translational hand force for the compliance law. The measured wrench is resolved at the tool and then expressed in robot coordinates (Section 3). In the simplified task, the desired robot-coordinate displacement per control sample is

$$dp_{des}=dt\,\kappa_{combined}(p_R)(\phi_R+f_{bias}).$$

The explicit factor `dt` converts velocity admittance in mm/(s N) to a displacement in mm. Exercise 5 Q8 instead defines gains as displacement per sample and divides by `dt` for velocity; do not apply both conversions. If the force-plus-bias norm exceeds the bound used when choosing gains, saturate the vector consistently or cap the resulting desired speed, with a defined zero-norm case.

### 8.1 Orientation preference

[COURSE: L9-I slides 42–45; DERIVED] Let the tool axis in robot coordinates be `u=R_RT e_z`, and the desired tube axis `z_R=R_tube e_z` (equals robot z for A4). For a small body increment converted to robot coordinates,

$$\Delta u\approx (J_\omega dq)\times u=-\operatorname{sk}(u)J_\omega dq.$$

A candidate least-squares term is `|| -sk(u) J_omega dq - (z_R-u)||²` with appropriate scaling/limited correction. Another local choice is a rotation-vector error that aligns the axes without demanding rotation about the shaft. A direction-only preference should not inadvertently constrain all three rotational DOFs. This term should be soft: limited tilting is permitted if needed to move around anatomy. Verify the angle via `atan2(||u×z_R||,u^T z_R)` or a clipped acos; check zero and opposite-axis cases. This is a candidate mathematical formulation, not the selected final weight.

### 8.2 Assemble and solve

[COURSE: L9-I slide 47; L9-II slides 8, 15–16, 48] A candidate controller problem is

$$\min_{dq}\ w_p\|J_p dq-dp_{des}\|^2+w_u\|A_u dq-b_u\|^2+w_q\|D_q dq\|^2,$$
$$\text{subject to } G_{anatomy}dq\le h_{anatomy},\quad l\le dq\le u.$$

The last term is optional for joint-motion regularity or redundancy, not a mandatory objective; if used, account for mixed joint units and explain its effect. Apply any additional velocity/stopping bounds needed for the actual assignment. Prefer the supplied constrained least-squares solver; check feasibility and solver status. A zero increment may violate acceleration bounds when already moving, so a failure fallback must be checked against the current state and constraints. Report infeasible situations rather than silently relying on `SendCommand` clipping. Do not weaken required anatomy or joint limits to make a run pass.

Conceptual one-cycle data flow (not a replacement for the provided loop):

```text
ReadState -> FK / J_RT / wrench at T and expressed in R
          -> structure distances and gradients -> gain + center bias -> desired dp
          -> joint bounds + SDF rows + pose/axis objective
          -> constrained LS -> validated dq -> SendCommand(dq/dt)
          -> next state / trajectory log / stop check
```

Use the existing `cooperative_control_mode` loop and its logging/stop handling; the diagram is conceptual, not a claim that the original loop calls functions in precisely this order. Inspect actual code before documenting the final workflow diagram.

## 9. Validation and selection checklist

[A4 / ENGINEERING] Start with the supplied simulation baseline; then focused unit tests; then the provided full-run tests and notebook. Keep infrastructure, constants, original test assertions and evaluation unchanged. Use actual measured evidence rather than hypothetical test results.

| Component | Required checks / useful diagnostics |
|---|---|
| Jacobians | Shapes, frame order, analytic vs finite differences at multiple poses, rotated tool, singularities |
| Wrench | Pure force, moment lever-arm sign, rotated tool, force/moment reconstruction |
| Joint bounds | At travel limits, moving toward a limit, intersection feasibility, actual `rc` flags and measured acceleration |
| Approach | Endpoint/midpoint, monotone synchronized fraction, start/end rest, straightness, orientation-axis and progress errors, joint limits |
| SDF fixtures | Gradient and sign, active/inactive structures, inward/outward/tangential moves, nonlinear actual distances, concurrent nearby structures |
| Gains | Safe region, range boundaries, positive gains, finite values with `v_safe=inf`, min combination, bias cap, braking |
| Cooperative | No penetration, safe measured tip speed, minimum per-structure distances, centerline deviation, axis angle, stop distance and stopped velocity, elapsed simulated time and solver failures |

Official commands (run in `assignment4/` after verifying imports and the environment): `python -m pytest tests/test_simulation.py`; `python -m pytest tests/test_student.py -m 'not slow'`; `python -m pytest tests/test_student.py`. Check the actual `src/tools/evaluation.py` and tests for precise thresholds; do not infer unlisted tolerances. Note the difference between simulated duration and wall-clock duration.

**Priorities for method selection:** preserve frame and unit conventions; establish reliable Jacobians and wrench conversion; formulate joint bounds and all active anatomy constraints; establish feasible approach trajectory; design and justify gain curves and centerline guidance; integrate and validate. Use classroom equations first. Prefer simple, explainable methods; compare alternatives only when a real shortcoming is observed. Report the methods and parameter values actually selected and tested in `REPORT_NOTES.md`, with verified slide references and observed limitations. This document intentionally does not set final objective weights, centering strength, safety margins, approach timing, braking speed, or gain shape.

**Scope boundaries:** Exercise 5 Q10–13 discuss shaft fixtures, uncertain registration, proximity-sensor updates and ablation inside D. They are useful conceptual extensions, but the simplified Assignment 4 starter does not require these complete methods. Do not add them merely because they appear in the exercise. Likewise ICP, point registration and TRE from earlier assignments are not active A4 tasks.
