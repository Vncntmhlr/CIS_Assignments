"""Execute the original relevant notebook cells in an isolated checkout."""
import json
import os
from pathlib import Path
import sys

from IPython.core.interactiveshell import InteractiveShell
from IPython.utils.capture import capture_output

copy = Path.cwd()
sys.path.insert(0, str(copy))
notebook = copy / "notebooks/assignment4_template.ipynb"
cells = json.loads(notebook.read_text())["cells"]
os.chdir(notebook.parent)
shell = InteractiveShell.instance()
for i in (1, 3, 10, 15):
    result = shell.run_cell("".join(cells[i]["source"]))
    result.raise_error()
assert shell.user_ns["res_approach"]["passed"] and shell.user_ns["res_coop"]["passed"]
with capture_output() as captured:
    shell.run_cell("".join(cells[20]["source"])).raise_error()
print(captured.stdout, end="")
assert captured.stdout.count("PASS") == 4 and "FAIL" not in captured.stdout and "ERROR" not in captured.stdout
