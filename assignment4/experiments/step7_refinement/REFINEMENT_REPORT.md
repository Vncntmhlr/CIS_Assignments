# Assignment 4 Step 7 refinement

## Recommendation

Raise the **non-stopper minimum clearance from 0.05 to 0.25 mm** in `structure_constraints()`. Keep the **type-D base clearance and terminal reserve at 0.05 mm** and the stop threshold at **0.2 mm**. These are the only proposed source changes. The 0.25 mm setting increased the measured internal anatomy clearance by about 0.20 mm and passed every scenario the baseline completed. It did not resolve the three sustained-side-push timeouts shared by both versions.

Keep the trapezoidal approach, existing cooperative gain envelope, orientation objective, and tip constraints. The pure quintic is a tested option with substantially lower jerk. The handout describes uniform approach motion and the existing trapezoid has a constant-speed cruise. The clearance-only recommendation preserves that cruise. All changes in this study are isolated candidates for review.
[Exact recommended patch](evidence/patches/margin_250.diff) · [Assignment handout, pp. 2–4](../../2026_assignment_4.pdf)

## Design and validation split

Baseline `d3701beb` was archived before testing. Each clearance, shaft, gain, or profile experiment changed one factor. The 11 development scenarios comprised the nominal run, the four original notebook force profiles, and six additional profiles. Six of those scenarios formed the screening subset. Only after the single-factor screen were the 0.25 mm margin, quintic, and optional 3 mm/s² braking envelope evaluated in combination. The quintic combination was fixed before the initial seven held-outs. The final clearance-only recommendation was selected for the handout's uniform-motion specification and confirmed in three additional previously unused scenarios. Both variants used the same forces and TA checks. No tuning used a held-out outcome.
[Exact configurations](config.json) · [Combination freeze](selection.json) · [Final recommendation freeze](recommendation_freeze.json)

## Clearance sweep

The existing robot-frame row is $-g_S^T J_p\Delta q\le0.05\max(d_S-m_S,0)$.
The fixture uses the configured minimum $m_S$ to limit how much excess clearance can be consumed per sample. Larger clearances reduce the corridor available for lateral escape. In all sweep variants the type-D row uses its baseline value, even when the other structures use a larger clearance. The separate terminal row and stop condition are identical throughout.

| Non-D margin (mm) | Screen passes | Lowest internal clearance (mm) | Largest paired increase in completion time among passing cases |
|---:|---:|---:|---:|
| 0.000 | 3/6 | 0.000001 | None among completing passes |
| 0.025 | 6/6 | 0.0250 | None |
| 0.050 | 6/6 | 0.0500 | Reference |
| 0.075 | 6/6 | 0.0750 | 0.15% |
| 0.100 | 6/6 | 0.1000 | 0.31% |
| 0.150 | 6/6 | 0.1500 | 0.78% |
| **0.250** | **6/6** | **0.2500** | **2.22%** |
| 0.500 | 6/6 | 0.5000 | 15.56% |
| 1.000 | 3/6 | 1.0000 | Three timeouts |
| 2.000 | 3/6 | 1.9996 | Three timeouts |

The zero-margin run violated the tube wall and shaft checks under the +x notebook force, −x and stronger −y. The maximum wall penetration among those runs was 0.00332 mm. At 0.5 mm, the stronger −y case took 83.48 s versus 72.24 s. The 1 and 2 mm variants timed out on all three sustained pushes in the screen and ended about 17.24 and 18.87 mm from D, respectively. The 0.25 mm setting retained the measurable clearance benefit with little time cost. Its lowest internal clearance over all measured cases was 0.249997 mm, including incomplete trajectories.
[Margin plot](evidence/plots/margin_sweep.png) · [Full trial table](evidence/tables/trials.csv)

## Shaft containment

The experiment models the shaft centerline as $p(\ell)=p_T+\ell\hat u$, clipped to the tube's finite axial interval. The radial norm is convex in $\ell$, so its maximum over the inserted segment is at an endpoint. The tip fixture already covers the tool end. At a shaft endpoint the fixed-point Jacobian is $J_\ell=J_p-[\ell\hat u]_\times J_\omega$ in robot coordinates. When an endpoint is at a tube end plane, its material coordinate slides along the shaft. With the axis expressed in tube coordinates as $\hat u_t$, the corrected Jacobian there is $J_{\rm rim}=(I-\hat u_t e_z^T/(\hat u_t)_z)R_{\rm tube}^\top J_\ell$. The experimental rows apply the outward radial derivative and the existing fractional clearance rule. They constrain the shaft against the tube only. The orientation preference is unchanged.

A constructed tilted pose with a 9.955 mm rim radius verified the moving-endpoint Jacobian against finite differences to $2.79\times10^{-8}$ maximum absolute entry difference. Its outward test increment passed the tip-wall row and exceeded the shaft row by 0.00196 mm. In six complete runs the explicit rows produced effectively identical durations, clearances and shaft radii to the tip-only baseline. The largest exact inserted centerline radius across those cases was 9.95339 mm for both controllers. The extra rows are therefore excluded from the proposal. The constructed check demonstrates why they could matter for a tilted entry or a configuration that allows more rotation.
[Shaft trial patch](evidence/patches/shaft.diff) · [Derivative check](evidence/shaft_jacobian.log) · [Exercise 5, Q10, p. 5](<../../../Course_Material/cis_i_exercise_5_-_2026(1).pdf#page=5>)

## Cooperative speed peaks

Times below use the robot clock, which includes the 8.00 s approach. Actual velocity is the difference between consecutive logged positions divided by elapsed time. SDF slack and joint boxes come from the original solver inputs and its checked output.

| Robot time | Desired and actual speed | Gain and controlling structure | In-range SDF rows | Binding rows and joint bounds |
|---:|---:|---|---|---|
| 49.72 s | Both 3.0616 mm/s | 0.62415 mm/(s N), S7 after crossover from S6 | S1, S6, S7 | None. Least SDF slack 0.183 mm |
| 92.58 s | Both 4.8948 mm/s | 1.00000 mm/(s N), tube S1 between S5 and D | S1, S5, D and D reserve | None. Least SDF slack 0.160 mm |

At the first peak the actual robot-frame velocity was approximately $(-0.226,-0.852,-2.932)$ mm/s. The S6 and S7 clearances were 4.421 and 4.410 mm, above their 3 mm safe-region thresholds. At the second it was $(1.127,-0.434,-4.744)$ mm/s, with S5 and D clearances of 7.009 and 6.002 mm. The peaks track the admittance target through regions where it can recover between obstacles. There was no target overshoot and the official safe-region speed checks passed. For the recommendation, the depth-matched peaks were 3.153 and 4.902 mm/s. This refinement does not reduce those two peaks.

| Single gain change | Depth-matched peaks (mm/s) | Nominal cooperative time | Screen | Measured tradeoff |
|---|---:|---:|---:|---|
| Existing gain | 3.062 / 4.895 | 89.84 s | 6/6 | Reference |
| Braking envelope at 3 mm/s² | 2.377 / 4.432 | 92.46 s | 6/6 | Nominal 99th-percentile tip acceleration fell from 4.696 to 2.958 mm/s² |
| Exponential rounding, 0.75 mm | 2.105 / 5.000 | 93.94 s | 6/6 | Delayed the second peak and slightly raised its depth-matched maximum |
| Positive speed slew limit, 1.5 mm/s² | 1.795 / 4.360 | 120.50 s | 5/6 | −x timed out 74.33 mm from D |

The lower braking acceleration reduces the speed envelope while retaining the safe-region floors. Rounding replaces the available distance $x$ with $x-w(1-e^{-x/w})$. This is between zero and $x$ with slope in $[0,1]$, so the original braking bound is preserved. The slew limit only reduces commands that would increase speed faster than allowed. No variant delayed a commanded decrease. The 3 mm/s² curve improved smoothness but added time in 10 of 11 scenarios when added to the tested margin-plus-quintic combination, with no change in pass count. The original gain curve is preferred for this proposal.
[Speed and gain plot](evidence/plots/cooperative_speed_peaks.png) · [Per-sample constraints and velocities](evidence/tables/peak_windows.csv) · [Depth-matched comparison](evidence/tables/depth_matched_peaks.csv)

## Approach profile

The quintic experiment keeps the same pose interpolation and 201 seeded IK samples. It substitutes $s(u)=10u^3-15u^4+6u^5$ for the trapezoidal progress law, with $u=t/T$. Position, velocity and acceleration match rest at both ends. The peak normalized velocity is $15/8$ and the peak normalized acceleration magnitude is $10/\sqrt3$. Substituting these into the existing bounds on $q'(s)\dot s$ and $q'(s)\ddot s+q''(s)\dot s^2$ with the 90% limits gives a planned interval of 8.14 s, compared with 7.98 s for the trapezoid.

| Measured approach metric | Trapezoid | Quintic |
|---|---:|---:|
| Time through rest (s) | 8.00 | 8.16 |
| Peak tip speed (mm/s) | 23.50 | 34.55 |
| Joint speed / limit, peak | 0.3270 | 0.4793 |
| Joint acceleration / limit, peak | 0.8380 | 0.7173 |
| Normalized peak / RMS joint jerk (1/s) | 25.786 / 1.530 | 0.833 / 0.281 |
| Straight-line deviation (mm) | 0.000581 | 0.001138 |
| Rotation-axis deviation (deg) | 0.001696 | 0.001416 |
| Translation–rotation progress error | $2.89\times10^{-6}$ | $5.05\times10^{-6}$ |
| Final position / orientation error (mm / rad) | $2.66\times10^{-8}$ / $1.89\times10^{-10}$ | $1.53\times10^{-12}$ / $1.07\times10^{-14}$ |

Both passed the original approach evaluation. The quintic lowered measured peak jerk by 96.8% and peak joint acceleration, with a 0.16 s longer approach, slightly larger path and progress errors, and no constant-speed portion. The trapezoid better preserves the handout's cruise behavior.
[Approach comparison plot](evidence/plots/approach_profiles.png) · [Quintic patch](evidence/patches/quintic.diff)

## Final official and extended results

| Scope or nominal metric | 0.05 mm baseline | 0.25 mm recommendation |
|---|---:|---:|
| Original simulator and student tests | 47/47 | 47/47 |
| Original notebook cooperative scenarios, including nominal | 5/5 | 5/5 |
| Additional tuning profiles | 6/6 | 6/6 |
| Initial held-outs | 4/7 | 4/7 |
| Fresh confirmation profiles | 3/3 | 3/3 |
| Nominal approach / cooperative time (s) | 8.00 / 89.84 | 8.00 / 89.98 |
| Nominal internal clearance (mm) | 0.050127 | 0.250125 |
| Nominal final stopper clearance (mm) | 0.193757 | 0.197465 |
| Nominal peak tip speed (mm/s) | 4.991 | 4.991 |
| Maximum exact shaft radius over all 21 scenarios (mm) | 9.95567 | 9.75626 |
| Command-limit flags over all 21 scenarios | 0 | 0 |

In the 11 official and tuning scenarios, mean cooperative time increased from 100.23 to 101.32 s. In the seven successful held-out and confirmation pairs it increased from 110.63 to 111.86 s. All completed trajectories stopped with clearance in the 0.2 mm band. The maximum stopping clearance on completed validation runs was 0.199922 mm for the recommendation. The optional margin-plus-quintic combination passed the 47 tests, the original notebook scenarios, every tuning profile, and the same four initial held-outs.

| Held-out or confirmation force | Baseline | Recommendation |
|---|---:|---:|
| −x stronger | Timeout, 75.050 mm from D | Timeout, 75.248 mm from D |
| +y stronger | 131.10 s | 134.22 s |
| −x/−y diagonal | Timeout, 22.049 mm from D | Timeout, 22.234 mm from D |
| +x/+y diagonal | Timeout, 27.978 mm from D | Timeout, 33.156 mm from D |
| Slow phased wobble | 101.32 s | 102.04 s |
| Fast phased wobble | 103.36 s | 104.18 s |
| Reverse phased wobble | 111.68 s | 112.44 s |
| Fresh −x/+y diagonal | 121.44 s | 123.94 s |
| Fresh medium wobble | 96.26 s | 96.94 s |
| Fresh fast reverse wobble | 109.22 s | 109.28 s |

The shared timeouts showed no penetration, shaft containment violation, near-structure speed violation, or limit flag. The −x and −x/−y cases plateaued at the wall with S6 and S4 respectively binding. The +x/+y case still moved late in both runs with the wall and S7 binding. In the final 60 s it advanced about 15.01 mm on the baseline and 10.34 mm on the candidate. Progress under sustained lateral loading remains the main limitation. The study tests the nominal anatomy and simulated robot, with SDF checks at the logged samples and a straight shaft centerline. Swept clearances between samples, tool thickness, and anatomy changes were outside these experiments.
[Paired case data](evidence/tables/baseline_candidate.csv) · [Timeout trajectory plots](evidence/plots/holdout_stalls.png) · [Timeout diagnostics](evidence/tables/holdout_stall_diagnostics.csv)
