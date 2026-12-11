"""Execute the production notebook in a new Jupyter kernel and retain its outputs."""
import argparse
import json
import os
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

from jupyter_client import AsyncKernelManager
from jupyter_client.kernelspec import KernelSpecManager
from nbclient import NotebookClient
import nbformat

HERE = Path(__file__).resolve().parent
PROJECT = HERE.parents[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--project", type=Path, default=PROJECT)
    args = parser.parse_args()
    project = args.project.resolve()
    notebook_path = project / "notebooks" / "assignment4_template.ipynb"
    notebook = nbformat.read(notebook_path, as_version=4)
    for cell in notebook.cells:
        if cell.cell_type == "code":
            cell.execution_count = None
            cell.outputs = []

    env = os.environ.copy()
    for name in ("A4_STUDENT", "MPLBACKEND"):
        env.pop(name, None)
    env.update(
        PYTHONPATH=os.pathsep.join((str(project), str(project / "course_support"))),
        PYTHONDONTWRITEBYTECODE="1", OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1",
    )
    with TemporaryDirectory(prefix="cis-a4-kernel-") as scratch:
        kernel = Path(scratch) / "python3"
        kernel.mkdir()
        (kernel / "kernel.json").write_text(json.dumps({
            "argv": [sys.executable, "-m", "ipykernel_launcher", "-f", "{connection_file}"],
            "display_name": "Python 3",
            "language": "python",
        }))
        specs = KernelSpecManager(kernel_dirs=[scratch], ensure_native_kernel=False)
        manager = AsyncKernelManager(kernel_name="python3", kernel_spec_manager=specs,
                                     transport="ipc", ip=str(Path(scratch) / "socket"))
        client = NotebookClient(
            notebook, km=manager, timeout=180,
            resources={"metadata": {"path": str(notebook_path.parent)}},
        )
        client.execute(env=env, cleanup_kc=True)

    for cell in notebook.cells:
        if cell.cell_type == "code":
            for output in cell.outputs:
                if output.output_type == "stream":
                    print(output.text, end="")
    nbformat.validate(notebook)
    nbformat.write(notebook, notebook_path)
    code_cells = [cell for cell in notebook.cells if cell.cell_type == "code"]
    images = sum("image/png" in output.get("data", {}) for cell in code_cells for output in cell.outputs)
    print(f"\nExecuted {len(code_cells)} code cells in a new kernel, saved {images} PNG figures.")


if __name__ == "__main__":
    main()
