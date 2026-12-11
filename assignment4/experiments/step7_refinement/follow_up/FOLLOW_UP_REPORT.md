# Assignment 4 Step 7 follow-up

## Recommendation for review

Use the guarded radial spring, the tube-only shaft constraints and the 3 mm/s² braking envelope on top of the 0.25 mm non-stopper clearance candidate. The guard recovered all three development timeouts and one fresh timeout. The shaft rows protected a tilted rim pose even when the tip was clear. The slower envelope reduced the upper tail of actual tip acceleration on both development and fresh runs. Both stopper margins are 0.05 mm, the stopper criterion is 0.2 mm and the approach uses the existing trapezoidal profile. The proposal is isolated in the [review patch](evidence/patches/guarded_shaft_brake_3.diff).

| Configuration | Development | Fresh held-out | Original tests | Original notebook profiles |
|---|---:|---:|---:|---:|
| 0.25 mm baseline | 12/15 | 7/8 | 47/47 | 5/5 |
| Guarded spring plus shaft, 5 mm/s² | 15/15 | 8/8 | 47/47 | 5/5 |
| Guarded spring plus shaft, 3 mm/s² | 15/15 | 8/8 | 47/47 | 5/5 |

The 15 development cases include the notebook profiles. The eight fresh cases were fixed before tuning and first run after the [finalist configurations were frozen](final_validation.json). The recommended variant had zero penetrations, safe-speed violations, joint-clipping flags, or rejected constrained solves in these 23 distinct long simulations. The actual stopped tip was 0.19352–0.19969 mm from D. The maximum measured speed within each structure's safe zone was no more than 80.0% of that structure's limit to the reported precision. Minimum non-stopper clearance was 0.24422 mm, including the tube. Minimum B/C anatomy clearance was 0.25000 mm, and the maximum exact inserted-shaft radius was 9.75578 mm in the standard-start suite. [Suite summaries](evidence/tables/suite_summary.csv) · [Per-run metrics](evidence/tables/comparison_by_run.csv)

## Timeouts and feasible motion

At four times spanning the last minute of each baseline timeout, the diagnostic script reconstructed the hand force and spring in robot coordinates, the SDF gradient projections and inequality slacks, the actual finite-step tip velocity and the controller's desired velocity. An offline linear program maximized downward tip speed with the same joint bounds and SDF rows while keeping tool orientation fixed. It also maximized velocity along the measured hand direction to distinguish useful motion from a locally feasible detour. The LP never sent commands. [Timeout snapshots](evidence/tables/timeout_states.json) · [Gradient projection table](evidence/tables/timeout_gradient_projections.csv)

| Development push, robot-frame N | Binding rows at timeout | Desired and observed downward speed, mm/s | Largest feasible local downward speed with fixed orientation, mm/s | Baseline → recommended |
|---|---|---:|---:|---|
| Strong −x `[-2.35, 0, −4.40]` | Tube, S6 sphere | 0.704 / ≈0 | 0.0082 | 300 s, 75.248 mm left → 190.36 s |
| −x / −y `[-1.55, −1.65, −4.40]` | Tube, S4 donut | 2.112 / ≈0 | 0.0847 | 300 s, 22.234 mm left → 97.44 s |
| +x / +y `[1.30, 1.80, −4.45]` | Tube, S7 sphere | 0.695 / 0.531 | 1.0303 | 300 s, 33.156 mm left → 179.00 s |

For the first two cases the hand force had negative projections on both binding SDF gradients. The baseline spring contributed about +0.975 N of wall relief in each case, but only +0.016 N along the S6 gradient and +0.116 N along the S4 gradient. The tip could move inward and slightly down locally, while the greatest component along the hand was effectively zero. At S6 the gradient was almost axial `[0.0164, 0, 0.9999]`. At S4 it was `[0.0788, 0.0893, 0.9929]`. The joint bounds were included in both diagnostics. No joint row bound the actual near-zero final increment, although joint 2 was near its upper travel limit in the strong −x case.

The +x / +y case was still descending. It traveled 6.39 mm in the last 20 s, and the measured final robot-frame tip velocity was `[−0.082, −0.149, −0.531]` mm/s. Its centering bias was `[0.855, −0.470, 0]` N and projected −0.714 N onto the S7 clearance gradient, worsening the local conflict with the hand's −2.554 N projection. The isolated and combined experiments establish that changing the earlier path can help avoid these configurations. They do not imply that increasing the spring everywhere will improve escape from a fixed stalled pose. [Stopper-distance trajectories](evidence/figures/lateral_timeout_progress.png)

## Proposed changes and rationale

### Guard the stronger radial spring

In `intent_bias.py`, let `r` be the tip's radial distance from the tube axis, `e_r` its outward radial unit vector in robot coordinates and `e_z` the tube axis in robot coordinates. Let `m_0 = min(0.10r, 1)` N be the existing spring magnitude for an inserted tip. During a downward insertion command use

```text
F_out = φ_R · e_r
m = max(m_0, min(0.28r, 2.4 N, F_out))
bias_R = -m e_r
```

Use the original bias when outside the tube depth, on its centerline, or when `φ_R · e_z ≥ −10⁻¹⁰ N`. The small axial tolerance avoids treating floating-point residue on a horizontal force as insertion. The extra bias is radial, does not change the hand's tangential or axial force before scalar saturation, and cannot reverse a radial request that the original bias would leave outward. A simulator sweep over 1,440 inputs, including a rotated tube, verified the axial and tangential bias components within numerical precision and the axial sign of the desired motion. The controller can still redirect actual motion through the existing constrained solve. The stronger branch has no independent axial command. [Intent check](evidence/tables/intent_check.json)

`cooperative.desired_tip_motion()` uses this bias before the existing 5 N saturation and minimum-gain admittance. The higher stiffness moves the tool toward a more central track earlier during a sustained outward push. At 20 mm insertion on the strong −x case, the static stronger spring had already reduced radius from 8.69 to 6.10 mm. The gradient-gated experiments mostly began their corrections later. The force term is an adaptation of the course virtual spring, as described in Lecture 9 Part II slide 49 and the classroom reference §6.3. The two stiffnesses and force limits are engineering choices.

### Add positional Jacobian rows for the inserted shaft

`shaft_rows.py` clips the 150 mm centerline segment to the finite tube. The radial norm along the clipped segment is convex as a function of shaft offset, so its maximum is at an endpoint. The existing tip row handles a clipped endpoint at the tip.

For any other endpoint at offset `l` from the tip, an increment at a fixed shaft offset gives `J_l = R_tubeᵀ (J_p − [l a]× J_ω)`, where `a` is the robot-frame tool axis and `J_p` and `J_ω` are robot-frame point and angular Jacobians. For a sliding end-plane intersection, replace `J_l` by `(I − a_tube e_zᵀ / a_tube,z) J_l`, using the tube-frame axis and vertical unit vector in that expression. This enforces the fixed axial coordinate of the intersection to first order. The radial unit vector selects the outward component. Enforce `e_r,tubeᵀ J_l Δq ≤ 0.05 max(10 mm − 0.05 mm − r_l, 0)`, with the radius read from the scene. A tip row and both stopper reserves remain as before. The moving-intersection Jacobian matched central finite differences to (2.8 \times 10^{-8}) in the tested pose. This is an adaptation of the handout's SDF constraints and classroom reference §§2.3 and 6.2. [Jacobian check](evidence/probe/shaft/jacobian_check.log)

The isolated rows did not bind in the seven standard-start screen runs, and the trajectories and outcomes were unchanged to numerical precision. A controlled 36-pose tube-and-stopper probe started with positive rim clearance and a 4.69 N outward/downward hand force. Tip-only control crossed the 10 mm shaft radius in 29 poses and reached 10.53841 mm. With the rows, none crossed and the maximum was 9.99502 mm. Every probe completed its 0.4 s horizon with no solver error or clipping flags. The rows bound on 589 of 720 controller steps with shaft constraints alone and 487 in the recommended combination, which also had zero crossings. An identical-state replay of 501 normal steps in four process pairs added about **35 μs** per step at the median, roughly **0.18%** of the 20 ms sample period. The median paired increment across repeats ranged from 30 to 40 μs. The calculation covers shaft-to-tube containment only. [Paired probe table](evidence/tables/shaft_probe_pairs.csv) · [Combined probe](evidence/probe/guarded_shaft_brake_3/shaft_probe.json) · [Rim trajectory](evidence/figures/shaft_rim_probe.png) · [CPU replay](evidence/timing/shaft_cpu_pairs.json)

### Lower the braking-envelope acceleration

In `gains.py` change `BRAKING_ACCEL_MM_S2` from 5 to 3. The bounded speed envelope is `min(v_free, sqrt(v_low² + 2 a_eff max(d − d_slow − v_free Δt, 0)))`. This follows the assignment's braking-distance relation and classroom reference §7.2. The 25 mm/s free-space cap, 5 mm/s tube cap, 0.8 per-structure safety multiplier, sample travel reserve and minimum across structures are preserved. The new effective acceleration begins braking farther from a safe zone for any given speed. It does not change the simulator's joint acceleration limits.

On the isolated baseline comparison across 12 common development successes, 3 mm/s² lowered the median paired 99th-percentile tip acceleration by **38.2%** and RMS tip acceleration by **8.6%**, with **+1.53 s** median completion time and the same 12/15 completion result. With the guarded spring and shaft already present, the change from 5 to 3 lowered the median paired 99th percentile by **39.4%** on development and **36.7%** on fresh cases. It added **1.50 s** and **1.60 s** respectively. Median RMS tip acceleration fell **7.6%** and **7.3%**. The reduction in normalized RMS joint jerk was smaller, about **1–2%**, so the main benefit is smoother Cartesian braking. All official safety and completion checks still passed for both variants. [Nominal braking trace](evidence/figures/nominal_braking_comparison.png)

## Rejected alternatives and trade-offs

| Option | Measured outcome and reason |
|---|---|
| Single-factor spring sweep | Stiffness from 0 to 0.35 N/mm with the 1 N cap and caps of 0.5, 1.5 and 2.5 N at 0.10 N/mm each passed 4/7. The higher cap alone was inactive. Stiffness 0.35 N/mm increased nominal time from 89.98 to 99.24 s while retaining all three timeouts. |
| Static stronger spring | 0.28 N/mm and 2.4 N passed 15/15, but can add an inward request regardless of the hand's outward or downward intent. The median delay on the 12 baseline successes was +4.09 s versus +2.17 s for the strictly guarded spring at 5 mm/s². |
| SDF-gradient-gated assistance | The narrow gate recovered one timeout, and the wider gate recovered two. The best early-gate detour trial still timed out on strong −x with 74.35 mm remaining. The wider gate's +x / +y completion was 273.02 s, versus 177.26 s with the strictly guarded spring at the same braking setting. |
| Allow 10% radial reversal | The relaxed guard passed 7/7 on the same screen as the strict guard, with no measured recovery advantage. It raised the −x / −y time from 94.72 to 96.80 s and can reverse the outward component of the requested motion. |
| 5 mm/s² with guarded spring and shaft | All completion and safety outcomes matched 3 mm/s². Its small time saving traded away a consistent reduction in high-percentile tip acceleration. |

The recommended combination was slower than baseline in some shared scenarios. Nominal cooperative time went from 89.98 to 96.74 s, and the largest shared-case slowdown was the notebook +x push, 81.74 to 100.00 s. Two fresh sustained lateral cases finished 52.14 s and 45.98 s faster, and the fresh −x / −y push that timed out at 22.210 mm remaining reached the stopper in 103.78 s. The largest fresh slowdown among shared completions was 14.68 s. [Per-run comparison](evidence/tables/comparison_by_run.csv)

## Implemented study workflow

```mermaid
flowchart TD
    Start["TA move_tool_to → robot at tube entrance"]
    Read["TA loop reads state, tool pose, distances; records sample"]
    Stop{"D ≤ 0.2 mm?"}
    Halt["TA halt → record until at rest"]
    Time{"TA default timeout exceeded?"}
    Error["Retain partial log and error"]
    Wrench["Resolve measured wrist wrench to robot-frame hand force"]
    Bias["Guarded radial bias → 5 N saturation → minimum gain × Δt"]
    Constraints["SDF tip rows + shaft endpoint rows + joint bounds"]
    Solve["Constrained tip and orientation tracking"]
    Feasible{"Feasible increment?"}
    Brake["Existing constrained braking fallback"]
    Command["TA send_command with Δq/Δt"]
    Audit["TA trajectory evaluators + independent clearance and motion metrics"]
    Probe["Separate tilted-pose, CPU replay and intent checks"]
    Start --> Read --> Stop
    Stop -- Yes --> Halt --> Audit
    Stop -- No --> Time
    Time -- Yes --> Error --> Audit
    Time -- No --> Wrench --> Bias --> Solve
    Read --> Constraints --> Solve --> Feasible
    Feasible -- Yes --> Command --> Read
    Feasible -- No --> Brake
    Brake -- Feasible --> Command
    Brake -- Infeasible --> Error
    Probe --> Audit
```

## Limits of the evidence

The eight held-out profiles sample five constant directions and three wobbles within the 5 N force limit. They do not establish convergence for every admissible command. A sustained blocked or insufficient insertion request may still stop progress. The linearized fixtures bound first-order clearance consumption. The 0.24422 mm minimum measured in the full suite is below the 0.25 mm non-stopper target because of finite curved steps. The tilted starts deliberately begin with 0.005–0.050 mm shaft clearance and evaluate avoidance of a tube-wall crossing in a short horizon. They do not cover a moving tool that is already penetrating, entry/exit plane switches with large perturbations, finite shaft radius, or shaft collisions against internal anatomy. Replay CPU figures describe this host and the controller calculation only.

The handout's simplified shaft scope, original student test interfaces, original notebook evaluation code and both protected control loops were preserved. The study ran all changes in isolated snapshots. Production files were left as found. [Reproduction commands](README.md) · [Isolation check](evidence/isolation_check.log) · [Patch dry run](evidence/patch_dry_run.log)
