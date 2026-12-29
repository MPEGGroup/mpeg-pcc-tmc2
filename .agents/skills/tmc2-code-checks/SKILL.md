---
name: tmc2-code-checks
description: Check formatting, format changed files, or run Python and C++ static analysis in TMC2 using its pinned tool versions.
---

# Format and analyze TMC2 code

From the repository root, use the [project Python environment](../tmc2-python-environment/SKILL.md).
Select files relevant to the task. The commands below use example paths.
Keep dependency and submodule files out of routine TMC2 checks.

## Formatting

Use the check mode for the file's language to leave the source untouched.

~~~sh
python -m black --check ctc/gsc_parse_vpcc_results.py
clang-format --dry-run --Werror source/app/PccAppParser/PccAppParser.cpp
cmake-format --check source/app/PccAppParser/CMakeLists.txt
~~~

To format changed files, remove `--check` from Black, replace `--dry-run --Werror`
with `-i` for clang-format, or replace `--check` with `-i` for cmake-format. Review
the resulting diff for unrelated edits.

## Static analysis

Choose the relevant analyzer. These invocations leave source files untouched.

~~~sh
python -m mypy ctc/gsc_parse_vpcc_results.py
python -m vulture ctc/gsc_parse_vpcc_results.py
clang-tidy -p build source/app/PccAppParser/PccAppParser.cpp
~~~

Include relevant Python callers when interpreting Vulture results. clang-tidy
needs a `compile_commands.json` that contains the selected translation unit and
matches the compiler and build options. Use the
[build and test skill](../tmc2-build-and-test/SKILL.md) to configure and build.
For a header change, analyze a translation unit that includes it.

## Full-project checks

Use the [README workflow](../../../README.md#running-the-checks) when the task
calls for a full-project pass. `checks/format.py` rewrites tracked source files
outside `dependencies/`. `checks/static_analysis.py` runs mypy and Vulture, then
uses `clang-tidy --fix` with the compilation database in `build/`. Review the
diff after either script runs.
