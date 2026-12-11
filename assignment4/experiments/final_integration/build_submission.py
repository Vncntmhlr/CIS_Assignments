"""Create the clean Assignment 4 review archive from an explicit file list."""
from pathlib import Path
import subprocess
import zipfile

HERE = Path(__file__).resolve().parent
PROJECT = HERE.parents[1]


def main():
    tracked = subprocess.check_output(
        ["git", "ls-files", "--", "assignment4/src", "assignment4/tests", "assignment4/course_support"],
        cwd=PROJECT.parent, text=True,
    ).splitlines()
    files = {Path(name).relative_to("assignment4") for name in tracked}
    files.update(map(Path, (
        "src/student/intent_bias.py", "src/student/shaft_rows.py", "requirements.txt", "README.md",
        "SETUP.md", "2026_assignment_4.pdf", "CIS_I_Assignment4_Classroom_Math_Methods.md",
        "notebooks/assignment4_template.ipynb", "notebooks/results/trajectory.csv",
    )))
    inputs = {name.as_posix(): (PROJECT / name).read_bytes() for name in files}
    notes = (PROJECT / "REPORT_NOTES.md").read_text().replace(
        "experiments/final_integration/report_evidence/", "report_evidence/",
    )
    inputs["REPORT_NOTES.md"] = notes.encode()
    inputs["SUBMISSION.md"] = (HERE / "SUBMISSION.md").read_bytes()
    for name in (
        "lateral_recovery.png", "nominal_motion.png", "nominal_clearances.csv",
        "validation_profiles.csv", "validation_summary.json",
    ):
        inputs[f"report_evidence/{name}"] = (HERE / "report_evidence" / name).read_bytes()

    output = HERE / "submission" / "CIS_I_Assignment_4.zip"
    output.parent.mkdir(exist_ok=True)
    with zipfile.ZipFile(output, "w", compression=zipfile.ZIP_DEFLATED, compresslevel=9) as archive:
        for name, content in sorted(inputs.items()):
            entry = zipfile.ZipInfo(f"assignment4/{name}")
            entry.external_attr = 0o100644 << 16
            archive.writestr(entry, content, compress_type=zipfile.ZIP_DEFLATED, compresslevel=9)
    with zipfile.ZipFile(output) as archive:
        assert archive.testzip() is None
        assert set(archive.namelist()) == {f"assignment4/{name}" for name in inputs}
    print(f"{output} | {len(inputs)} files | {output.stat().st_size} bytes")


if __name__ == "__main__":
    main()
