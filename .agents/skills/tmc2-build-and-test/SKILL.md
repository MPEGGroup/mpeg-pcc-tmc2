---
name: tmc2-build-and-test
description: Configure and build TMC2 with CMake and Ninja, generate a compilation database, and run CTest regressions or the CTC Python parser test.
---

# Build and test TMC2

Run from the TMC2 repository root. Use CMake, Ninja, and Python from the
[project Python environment](../tmc2-python-environment/SKILL.md). Use a
toolchain with C++20 or newer standard library support. For MSVC, start in
an x64 Visual Studio Developer PowerShell or load the x64 compiler environment
before configuring Ninja.

## Configure and build

- Check [README.md](../../../README.md#building) and `CMakeLists.txt` for codec
  options. CMake can clone and patch enabled codec dependencies. For a
  reproducible experiment, set `HM_VERSION` and any other relevant codec options
  explicitly to the requested versions.
- The default build includes `v3c-cpp-coder`. If that submodule is uninitialized,
  run `git submodule update --init -- v3c-cpp-coder` from the TMC2 root. The
  submodule needs fmt if the C++ standard library lacks `std::format`.
- Reuse a build directory with a compatible generator and toolchain. Choose
  a separate build directory when changing either.

~~~sh
cmake -G Ninja -S . -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON -DTMC2_BUILD_TESTING=ON
cmake --build build --parallel
ctest --test-dir build --output-on-failure --no-tests=error
~~~

With the commands above, clang-tidy can use `build/compile_commands.json` and the
encoder and decoder executables are emitted under `bin/`. If you use another
build directory, give that path to `clang-tidy -p` and `ctest --test-dir`.

## Run focused tests

Use the affected test name from [test/bitstream/CMakeLists.txt](../../../test/bitstream/CMakeLists.txt).
These commands build and run only the GS spherical-harmonic mapping regression.

~~~sh
cmake --build build --target test_gs_sh_mapping --parallel
ctest --test-dir build -R '^gs_sh_mapping$' --output-on-failure --no-tests=error
~~~

The CTC result-parser test and header command run directly with Python.

~~~sh
python -m unittest discover -s ctc -p 'test_*.py'
python ctc/gsc_parse_vpcc_results.py --print-header-row
~~~

For end-to-end anchor runs, use the dependencies, data, and version requirements
in the [CTC guide](../../../ctc/README.md).
