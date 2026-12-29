# TMC2 repository guide

TMC2 is the MPEG V-PCC reference software for point clouds and Gaussian splats.
Run project commands from this repository root. Start with the
[main README](README.md) for codec builds and command-line usage.

## Where to work

| Area | Start here |
| --- | --- |
| Gaussian-splat encoder and configuration | [GS4 encoder guide](source/app/PccGs4AppEncoder/README.md), `source/lib/PccLibGSEncoder/`, `cfg/gs4/` |
| Decoder and bitstream syntax | `source/app/PccAppDecoder/`, `source/lib/PccLibDecoder/`, `source/lib/PccLibBitstreamCommon/`, `source/lib/PccLibBitstreamReader/`, `source/lib/PccLibBitstreamWriter/` |
| C++ regression tests | [test/bitstream/](test/bitstream/) |
| GS common test conditions, anchor runs, and CSV and workbook reporting | [CTC guide](ctc/README.md) and its companion scripts |

Keep bitstream syntax changes consistent across the reader and writer, and use
the relevant regression tests. Later `--config` files override earlier ones.
For anchor runs, retain the CTC configuration order and use the software versions
specified for the experiment.

Keep changes focused. `v3c-cpp-coder/` is a Git submodule. Codec downloads and
patches are managed under `dependencies/`. Use the owning dependency or the
repository's patch files when a change to an external codec is in scope.

## Shared skills

- [Set up the Python environment](.agents/skills/tmc2-python-environment/SKILL.md) for the pinned tools and CTC Python dependencies.
- [Format and analyze code](.agents/skills/tmc2-code-checks/SKILL.md) using the narrowest relevant check and formatting only files in scope.
- [Build and test TMC2](.agents/skills/tmc2-build-and-test/SKILL.md) with CMake, Ninja, CTest, and the CTC parser checks.
