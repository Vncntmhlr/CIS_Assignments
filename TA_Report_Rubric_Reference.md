# CIS I — Shared TA Report Rubric (Screenshot Transcription)

**Status:** Transcribed from the three images provided by the student. Only visible text is included; the screenshots are partial, so this is **not necessarily the complete rubric**. Line breaks and bullet formatting have been normalized for readability. The rubric is a **shared report-quality reference across CIS I assignments**, while some photographed mathematical examples (such as `F_ptr`, `F_cal`, `p_sensed,j`, `p_tip`, and **hand-guided robot**) describe particular assignment scenarios. Check each assignment's own handout before applying those technical requirements.

## A. Programming part

| Rubric item | Grading rule shown |
|---|---|
| Does the notebook run? | Yes/No. If no: **−5 points**. If yes, no points added. |
| Does it look clearly AI-generated? | Yes/No. If yes, check that they credited AI in their report for code writing. If they don't state it: **−3 pts**. If no, **0 points**. |
| Do the results in the notebook (after you run it / saved results in the notebook) match the reported results in report? | Yes/No. If no, raise this with the TA: it means they reported wrong results in the report. |
| Total points | **0 if everything is okay. Deduct points if something was off.** |

## B. Report part

### 1. Design goals and required performance specs

Questions to answer:

- Are the design goals thoroughly described? If you didn't know the content of the assignment, would you be able to understand what the report is about? **(5 pts)**
- Are the required performance specs reported? **(5 pts)**
- Are ergonomic requirements stated? **(5 pts)**

**Visible subtotal: 15 points.**

### 2. Design summary

What it should (but not necessarily if full understanding is achieved) contain:

- Design sketch for the marker body with marker positions. Ideally, the marker-body design should include a sketch showing the marker body relative to the markers, account for ergonomic design, and align the marked positions with the proposed numerical locations. The image instructs deduction when it is merely an unspecific drawing of the system or the marker design lacks detail. **(10 pts)**
- Tabular summary with quantitative information about locations of markers / marker bodies. **(6 pts)**
- Narrative discussion of the design approach and the rationale behind it. Most importantly, demonstrate understanding of what was designed. **(10 pts)**

**Visible subtotal: 26 points.**

### 3. Mathematical approach

Questions to answer:

- Does it contain math for `F_ptr` and `F_cal`? If not explicitly, do they state how to estimate frames using tracker camera readings? **(5 pts)**
- Covariance of `p_sensed,j`. **(3 pts)**
- Mathematical formula for `p_tip`. **(5 pts)**
- Did they state how the positions of the hand-guided robot were chosen? **(1 pt)**
- Did they state the corner cases for estimating each parameter? **(7 pts)**

**Visible subtotal: 21 points.**

### 4. Algorithmic approach

Questions to answer:

- Pseudocode for every function used in notebook. **(5 pts)**
- Variable definition — briefly check that it is aligned with notebook. **(5 pts)**
- **Workflow diagram. (9 pts)**

**Printed total in screenshot: 18 pts.** **Note:** The individual entries add up to **19 pts**, not 18. Do not silently resolve this discrepancy; confirm with the TA if the exact point total matters.

**TA's verbal emphasis (student recollection):** The workflow diagram is especially important; pseudocode is comparatively less important. This remark is not independently visible in the screenshot, but is consistent with the pictured 9-point versus 5-point weighting.

### 5. Testing approach

Questions to answer:

- Test results are compliant with requirements in the assignment? **(10 pts)**
- If not, do they provide an explanation of what failed? If not, **−5 pts**.
- Did they provide an analysis of their test approach? Did they explain what the testing functions are? **(10 pts)**

**Note:** No overall section subtotal is visible in the screenshot; the items above are all that can be reliably transcribed.

---

## C. How to use this shared reference across assignments

- Keep this file once at the **repository level**: `docs/TA_Report_Rubric_Reference.md`. Do not duplicate it under individual assignment folders.
- For **each** assignment, use this common rubric to guide report structure and clarity: thorough goals/specifications; quantitative design figures and tables where relevant; reproducible mathematics and parameter definitions; concise pseudocode; a detailed workflow diagram; tests, measured results, and failure analysis.
- The **assignment-specific handout, starter interfaces, and any more recent assignment-specific rubric take precedence**. Do not require a `F_cal`, a hand-guided robot, a pointer, or marker-body diagrams when those are not part of the particular assignment.
- Treat the screenshot's printed numeric discrepancy (Algorithmic Approach: 5+5+9=19, printed total 18) as unresolved, not an excuse to modify point allocations.
- **Workflow diagram priority:** draw an end-to-end **implementation-faithful** diagram with meaningful function names, inputs/outputs, major decisions, loops, and exception/failure handling. Include separate validation paths if they differ from graded execution. Keep pseudocode concise but correct and consistent with the actual notebook.
- During coding, retain a concise report-ready workflow outline and tested design/mathematical evidence in the **active assignment's `REPORT_NOTES.md`**. Assemble polished diagrams and final prose after implementation and validation.

**Example for Assignment 3 (not universal):** `workflow.run_registration()` links patch planning, sample collection, coarse registration, ICP (closest points / outliers / convergence), covariance, predicted TRE, and `RegistrationReport`; practice-server truth evaluation is separate from graded execution.

**AI note:** The photographed programming rubric explicitly mentions crediting AI when applicable. The student will handle any required disclosure personally; no automatic AI disclosure log is requested.
