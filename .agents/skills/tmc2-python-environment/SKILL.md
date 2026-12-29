---
name: tmc2-python-environment
description: Set up or repair TMC2's project-local Python environment for code checks, builds, or CTC reporting.
---

# Set up the TMC2 Python environment

Run from the TMC2 repository root. Use Python 3.12 or newer and install from
[requirements.txt](../../../requirements.txt). It pins the Python and C++
check tools, CMake, Ninja, and the dependencies used by the CTC reporting
workflow.

Reuse `.venv` if its interpreter works and meets the version requirement. Run
the first command below only when creating the environment.

## POSIX

~~~sh
python3 -m venv .venv
. .venv/bin/activate
python -m pip install -r requirements.txt
python -c "import sys; print(sys.executable); print(sys.version)"
python -m pip check
~~~

## Windows PowerShell

~~~powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install -r requirements.txt
python -c "import sys; print(sys.executable); print(sys.version)"
python -m pip check
~~~

Confirm that `sys.executable` points inside `.venv`. If PowerShell blocks script
activation, use `.\.venv\Scripts\python.exe` for Python commands and the tools
under `.\.venv\Scripts\` directly. The following command also lets CMake find
Ninja in the current shell when activation is unavailable.

~~~powershell
$env:PATH = "$(Join-Path $PWD '.venv\Scripts');$env:PATH"
~~~

In a new shell, activate the environment again or use its executable paths.
If installation fails, report the unavailable package or version before relying
on the tool. A native C++ compiler and codec dependencies are handled by the
[build and test skill](../tmc2-build-and-test/SKILL.md).
