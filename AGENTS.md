# CIS I — Assignment 4 Development and Report Guidance

This repository-root `AGENTS.md` defines the development and report-quality rules for the currently active `assignment4/` (Robot Virtual Fixtures). Work only on the step explicitly requested. Assignments 1–3 are complete; leave their code, reports, tests, and documentation unchanged.

## Shared TA report rubric

- Read `TA_Report_Rubric_Reference.md` before significant report planning and when documenting report-worthy code, experiments, or results. If the file is stored elsewhere locally, locate the existing copy rather than duplicating it. This is a cross-assignment report-quality reference, not a substitute for the Assignment 4 handout, official README, notebook, or specific grading criteria. Apply only relevant rubric items.
- Prioritize a **precise, readable workflow diagram** reflecting actual implemented functions, inputs/outputs, data-flow arrows, loops, decision branches, and separate validation paths where relevant. The photographed rubric gives the diagram more weight than pseudocode, and the TA reportedly emphasized it verbally; concise, accurate pseudocode is still expected.
- Keep report terminology and notation clear and course-aligned; include concrete designs, mathematical derivations, assumptions, testing methods, measured results, and limitations where relevant. Explain uncommon terms rather than adding them for sophistication.
- Ensure notebook outputs and final report numbers agree; never invent or label anticipated test results as measured.
- The student will handle all required AI-use and prompt disclosures personally in the final report and any required notebook section. **Do not maintain an AI disclosure log, record prompts for disclosure, draft AI-use declarations, or repeatedly request disclosure details during development.** Continue to document mathematical methods, design decisions, and verified technical results normally.

## 1. Sources, scope, and initial setup

- Student project: https://github.com/Vncntmhlr/CIS_Assignments
- Official TA/course repository: https://github.com/LCSR-CIIS/CIS_I_Course/tree/main/assignments/assignment4
- Read the local Assignment 4 handout (`assignment4/2026_assignment_4.pdf`), TA `README.md`, `notebooks/assignment4_template.ipynb`, relevant `src/student/` stubs, `src/simulation/constants.py`, provided solver API, and `tests/test_student.py` before deciding what to implement. Use official upstream only to obtain missing starter/support files or verify an actual discrepancy. Do not routinely pull, re-clone, or overwrite working files.
- When asked to set up Assignment 4, import the official TA starter without replacing existing user or teammate changes or the local handout. Preserve upstream provenance (including commit SHA); keep implementation, experiments, results, and documentation inside `assignment4/`.
- The A4 simulator imports the official `assignments.assignment2.src.robot` and `data_types` packages. Resolve these dependencies using compatible, unmodified course support files and an isolated A4 environment. Verify actual imports and baseline simulation tests; do not edit completed assignments or substitute student calibration code for the official robot implementation.
- Follow the TA's documented Python dependencies and working-directory conventions. Keep environment setup notes in `assignment4/SETUP.md` only when useful.
- The original lecture slides and Exercise 5 are available in the repository-root `Course_Material/` directory. Use the mathematical methods reference as the primary method-selection guide, and consult the relevant original PDF pages when verifying equations, derivations, or report citations. Avoid repeatedly reading all course PDFs when only a specific mathematical method is needed.
- Prefer mathematical methods taught in the course, especially Exercise 5 and Lecture 9 (Medical Robots Parts 1 and 2). If `assignment4/CIS_I_Assignment4_Classroom_Math_Methods.md` is available, consult it first when selecting or deriving mathematical methods. Treat it as a selection guide, not evidence of implementation or testing. Distinguish classroom formulas, derived adaptations, and engineering choices.

## 2. Work step by step

- Implement **only the step or specific functions requested by the user**. Do not silently complete later steps or replace agreed methods.
- For each step: inspect the actual starter API and tests; state the goal, inputs/outputs, frame convention, selected classroom method, relevant alternatives/trade-offs, and key assumptions; implement the agreed method; run focused tests; report results and remaining limitations.
- If a step depends on unfinished modules, use explicitly labeled synthetic test data or mocks for isolated verification. Never report mock or planned outcomes as actual simulator results.
- Preserve the notebook as a teaching and validation entry point. Student modules must remain independently importable and testable without relying on notebook globals.
- Choose simple, course-supported approaches as the baseline. Add complexity only when measured accuracy, robustness, conditioning, or runtime motivates it. Explain significant deviations from classroom methods. Discuss consequential virtual-fixture and admittance-gain design choices with the student before implementing them; the student must understand and be able to justify the formulation.

## 3. Protect TA starter code and interfaces

- Implement documented student TODOs in `src/student/jacobian.py`, `wrench.py`, `virtual_fixtures.py`, `approach.py`, `gains.py`, and `cooperative.py`; fill student-designated notebook TODO cells and explicitly student-TODO tests when appropriate.
- Treat `src/simulation/`, `src/tools/`, original non-TODO tests, provided data, and other TA infrastructure as read-only by default. The provided portions of `move_tool_to()` and `cooperative_control_mode()` are also protected even though they are inside student modules. Reuse the provided solver, logging, and evaluation interfaces.
- Do not rewrite the notebook's original Markdown, equations, example code, evaluation cells, non-TODO code, or layout without explicit permission. Prefer a separate working copy or an `experiments/` script for additional investigations.
- Keep public function signatures, expected `Frame`/`vct3`/NumPy types, array shapes, simulator methods, and solver interfaces compatible with the official starter and grader.
- Additional helper code may be written inside authorized student implementations. Put extra offline experiments, benchmarks, and supplementary tests in separate `assignment4/experiments/` files where useful; never shadow TA packages.
- If a necessary fix appears to require changing a protected file or API, explain the specific blocker and ask permission before editing it.
- Inspect the Git working tree and diffs before and after changes. Preserve other people's work. **Do not commit, push, alter branches/remotes, or change GitHub settings unless explicitly requested.**

## 4. Mathematical defaults and frame invariants

- Use the handout and starter's right/body perturbation convention: `F_RW(q + dq) ≈ F_RW(q) DeltaF_RW`, with `eta_RW = [alpha_RW; epsilon_RW] = J_RW(q) dq`. The tool pose is `F_RT = F_RW F_WT`, and its Jacobian is also expressed in the tool frame. Convert displacements to robot or structure coordinates before applying spatial constraints. Verify Jacobians by finite differences, including a rotated tool offset.
- Use the starter's wrench convention `[tau; phi]` (torque first, force second). The official README identifies a typo in the handout's wrench transformation; derive the correct transform from moment balance and validate with the tests. Explicitly note relevant handout/starter discrepancies rather than silently mixing conventions.
- Use explicit frame names, check multiplication order, dimensions, units (mm, radians, seconds, N, N mm), and valid rotation matrices (`R.T @ R ≈ I`, `det(R) ≈ +1`). Distinguish incremental motion `dq` from commanded velocity `dq/dt` and acceleration. Use the provided controller period and constants.
- Prefer the course's constrained least-squares formulation using the provided solver. Enforce joint position, velocity, and acceleration constraints in the controller, not merely through simulator clipping. Account for stopping distance and infeasible bounds near travel limits; handle solver failure explicitly.
- Approach phase: synchronized straight-line tip translation and fixed-axis rotation, with a feasible motion profile starting and ending at rest. Cooperative phase: force-driven translational admittance, SDF-based anatomy constraints, centerline bias, and a preference for tool-axis alignment. Explain the actual formulation, objective weights, gain curves, and safety margins. Respect per-structure safe speed limits and the required stop within 0.2 mm of structure D without penetration. Follow the handout's simplified shaft scope and the starter's geometry and conventions.
- Avoid unexplained advanced methods. Check numerical conditioning, feasibility, physical meaning, and relevant edge cases. Do not treat first-order SDF constraints or nominal desired velocities alone as proof that the simulated trajectory is safe.

## 5. Tests, simulator access, and numerical evidence

- From `assignment4/`, run the official baseline `python -m pytest tests/test_simulation.py -q`. Run `python -m pytest tests/test_student.py -m 'not slow' -q` for focused/quick student tests and `python -m pytest tests/test_student.py -q` for full simulated runs. Early `NotImplementedError` failures are expected; do not misreport them as regressions or success.
- Follow the official README's suggested implementation order unless the user requests otherwise: Jacobians, wrench transformation, virtual-fixture bounds and constraints, approach, gains, cooperative control.
- Cover finite-difference Jacobians, wrench moment balance, joint limits, SDF gradient constraints, centering bias, gain limits, coordinated pose interpolation, motion profile, and controller convergence and stopping where relevant.
- Once the pipeline works, use the actual simulator, `TrajectoryLog`, and provided evaluation functions to assess approach accuracy/path deviation, joint motion limits, clipping flags, anatomy clearance, actual tip speeds near obstacles, stopper distance, and other reported criteria. Record settings and numerical results. Distinguish simulated time from wall-clock runtime.
- Keep the TA's original assertions, simulator constants, and evaluation rules unchanged. Complete student-designated TODO tests or add separate tests instead of weakening existing ones. Do not bypass constraints, hard-code a successful trajectory, or conceal failures.
- Clearly distinguish **PLANNED**, **VERIFIED**, **FAILED**, and **NOT RUN**. Never invent measurements, claim hidden-grader success, or extrapolate a single passing run into a general guarantee.

## 6. Continuous, report-ready documentation

- Maintain **`assignment4/REPORT_NOTES.md` throughout development**, guided by the shared TA rubric and Assignment 4 handout. Create it at the first substantive implementation milestone if missing. Update it after each important design choice, functioning algorithm, substantial change, or meaningful experiment—not after every tiny edit.
- Keep general mathematical references separate from `REPORT_NOTES.md`, which must describe methods actually chosen and used, what the code currently does, and what has really been measured. Replace or label superseded decisions rather than leaving contradictory descriptions.
- For every report-worthy milestone, capture concisely:
  1. Notebook step, function(s), source file(s), and contributor if known.
  2. Goal, input/output data, coordinate frames, and numerical units.
  3. Actual mathematical method, key derivation/equations, assumptions, and justification; relevant rejected alternatives when consequential.
  4. Verified course slide numbers and handout/README citations for major formulas; mark lecture-derived adaptations rather than attributing them verbatim to the professor.
  5. Short pseudocode or algorithm/data-flow description, including non-obvious edge cases.
  6. Reproducible validation: tests run, configurations, numeric results, tables/plots, timing, and paths to relevant figures/results.
  7. Limitations, observed failures, unresolved checks, and changes needed before integration or reporting.
- Organize notes for the eventual report/notebook write-up: design goals and specifications, mathematical approach, algorithmic approach and call hierarchy, autonomous approach and cooperative-control formulations, virtual-fixture and gain design rationale, verification and achieved performance, discussion, limitations, and team contributions. Maintain an up-to-date textual workflow outline for a later figure: entry points, function calls, data passed between stages, loops, decisions, failure handling, and validation paths.
- **Write for the CIS I TA, not for a specialist research audience.** Prefer terms and notation used in lectures: body Jacobian, wrench, constrained least squares, admittance control, signed distance field, virtual fixture, and joint-motion constraints. Define variables and abbreviations, explain what each equation physically does, and introduce unfamiliar technical language only when needed, with a plain-English definition.
- Avoid name-dropping methods not used in the final code; do not write speculative results or overcomplicate the math section. Favor a few correct, well-explained derivations over excessive terminology. Keep report prose clear and direct.
- Keep routine dependency installations, environment details, import troubleshooting, and verbose test logs out of `REPORT_NOTES.md`; put reusable instructions in `SETUP.md`, and link to concise reproducible evidence instead.
- If two teammates work in parallel, agree on ownership and function interfaces first. Preserve each person's code, and document verified individual technical contributions without assuming who did what.

## 7. End-of-step handoff

After each requested implementation step, provide a concise handoff stating: files/functions changed; selected mathematical method and reason; relevant tests passed/failed/not run with evidence; numerical and performance results; remaining risks or blockers; and the exact `REPORT_NOTES.md` sections updated. Review the diff before concluding. Do not advance to the next step unless requested.
