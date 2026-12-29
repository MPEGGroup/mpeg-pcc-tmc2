# Conducting V-PCC GS experiments

## Introduction

This guide describes how to generate the V-PCC GS anchor and run V-PCC core
experiments. See [WG 7 N 1646](https://www.mpeg.org/wp-content/uploads/mpeg_meetings/156_Hangzhou/w26945.zip)
for the published CTC, including content, test conditions, and reporting.
Use the software versions specified for the experiment in the applicable CTC
and anchor report, and record the versions used.

## Dependencies

### Setting up Python

From the TMC2 repository root, use Python 3.12 or newer and install the
[required packages](../requirements.txt) in `.venv`.

#### POSIX

```shell
python3 -m venv .venv
. .venv/bin/activate
python -m pip install -r requirements.txt
```

#### Windows PowerShell

```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install -r requirements.txt
```

The experiment commands below use a POSIX shell and GNU `time` at
`/usr/bin/time` to record CPU time and peak memory for the reporting scripts.

### Building MPEG GSC Metrics

Clone the repository, replacing `TAG` with the version specified for the experiment:

```bash
git clone -b TAG https://github.com/MPEGGroup/mpeg-gsc-metrics.git
```

Build MPEG GSC Metrics following its [README](https://github.com/MPEGGroup/mpeg-gsc-metrics#readme).

### Building MPEG GSC Tools

Clone the repository, replacing `TAG` with the version specified for the experiment:

```bash
git clone https://git.mpeg.expert/MPEG/Explorations/GSC/gsc-software/mpeg-gsc-tools -b TAG
```

Build GsTools based on the [README.md](https://git.mpeg.expert/MPEG/Explorations/GSC/gsc-software/mpeg-gsc-tools/-/blob/main/gsTools/README.md?ref_type=heads) of that project.

### Building MPEG GSC Importance

Clone the repository, replacing `TAG` with the version specified for the experiment:

```bash
git clone -b TAG https://github.com/MPEGGroup/mpeg-gsc-importance.git
```

Build MPEG GSC Importance following its [README](https://github.com/MPEGGroup/mpeg-gsc-importance#readme).

## Building TMC2

Follow the build instructions in the main [README.md](../README.md). Enable
`BITSTREAM_TRACE` (on by default) to produce the encoder bitstream trace needed
for CSV generation.

## Computing the V-PCC GS anchor

The commands below run each step directly. Run them in order from the TMC2
repository root in the same shell. Put the built `gstools`,
`importance-scores`, and `mpeg-gsc-metrics` executables on `PATH`, or replace
their names with their paths. Check that each command succeeds before
continuing. A run script or job scheduler can be used to process conditions in
parallel, provided their dependencies and output files are kept separate.

* `bin/PccGs4AppEncoder` and `bin/PccAppDecoder` are the TMC2 binaries produced by the build.
* `cfg/gs4/` contains the GS configuration files.
* Each CTC sequence has Gaussian-splatting PLY files under `plys/` and COLMAP camera files under `colmap_data/`. Verify downloaded content against the checksums supplied with the CTC.
* Replace `/data/sequence` and `/output` with the actual input and output locations.

The anchor test set has two lengths: `1F` encodes one frame, and `NF` encodes 32 consecutive frames. For each applicable sequence and length, encode the five `C2` rate points (`r01`–`r05`) whereby `r05` uses lossless video coding. Rate configurations for the HM Main 10 profile are under `cfg/gs4/hm-main10/rate/`. The `r05.cfg` is a best-effort near-lossless configuration, not a guarantee of mathematically lossless reconstruction.

The example below is the `1F`, `r04` condition for `manwithfruit_tracked`,
whose first frame is 81. For an `NF` run, use `--frameCount=32` and process
each of the 32 frames; use the first frame and image dimensions specified for
each sequence. Only run `NF` where enough frames are available.

### Prepare output directories and timing

Create the result and frame-processing directories and set the format used by
the results parser:

```bash
mkdir -p /output/results/1F/manwithfruit_tracked/r04/plys \
  /output/results/1F/manwithfruit_tracked/r04/metrics \
  /output/results/frames/manwithfruit_tracked/frames \
  /output/results/1F/manwithfruit_tracked/importance_scores

TIME_FORMAT='user_time=%U wall_time=%E max_rss_KB=%M exit_status=%x'
```

### Prepare the source frame and importance scores

Add the COLMAP camera header to the source PLY using `gstools`:

```bash
gstools camera \
  --input=/data/sequence/plys/frame_0081.ply \
  --output=/output/results/frames/manwithfruit_tracked/frames/frame_0081.camerpos.ply \
  --image=/data/sequence/colmap_data/frame_0081/sparse/images.bin \
  --camera=/data/sequence/colmap_data/frame_0081/sparse/cameras.bin
```

Calculate importance scores with `--downscaleFactor=2`:

```bash
/usr/bin/time -f "$TIME_FORMAT" \
  -o /output/results/1F/manwithfruit_tracked/importance_scores/1F_manwithfruit_tracked_0081.importance.err \
  importance-scores --threads=2 \
  --source=/output/results/frames/manwithfruit_tracked/frames/frame_0081.camerpos.ply \
  --impScore=/output/results/frames/manwithfruit_tracked/frames/frame_0081.impScores.txt \
  --downscaleFactor=2
```

The importance tool's default `--downscaleMinWidth` is 1920: with this
downscale factor the output width is at least 1920 pixels, even if the original
is narrower. Prepare one camera-annotated PLY, score file, and importance timing
file for each source frame. Scores can be reused across rate points and lengths;
retain a correctly named timing file under each length's `importance_scores/`
directory for reporting.

### Encode

Apply [gs-ctc-anchor.cfg](../cfg/gs4/gs-ctc-anchor.cfg), followed by the
corresponding HM Main 10 rate-point file, such as [r04.cfg](../cfg/gs4/hm-main10/rate/r04.cfg).
Later configuration files override earlier ones.

```bash
/usr/bin/time -f "$TIME_FORMAT" \
  -o /output/results/1F/manwithfruit_tracked/r04/1F_manwithfruit_tracked_r04.encoder.err \
  bin/PccGs4AppEncoder \
  --uncompressedDataPath=/data/sequence/plys/frame_%04i.ply \
  --configurationFolder=cfg/gs4/ \
  --config=cfg/gs4/gs-ctc-anchor.cfg \
  --config=cfg/gs4/hm-main10/rate/r04.cfg \
  --importanceScoresPath=/output/results/frames/manwithfruit_tracked/frames/frame_%04i.impScores.txt \
  --startFrameNumber=81 \
  --frameCount=1 \
  --compressedStreamPath=/output/results/1F/manwithfruit_tracked/r04/1F_manwithfruit_tracked_r04.bin
```

`--uncompressedDataPath` accepts a single PLY path or a template containing a frame-number conversion (for example, `%04i`). `--startFrameNumber` is the first number substituted in that template and `--frameCount` is the number of consecutive frames to encode. The importance-score template must resolve to one score file for each encoded frame.

### Decode

Decode the generated bitstream with a matching output template:

```bash
/usr/bin/time -f "$TIME_FORMAT" \
  -o /output/results/1F/manwithfruit_tracked/r04/1F_manwithfruit_tracked_r04.decoder.err \
  bin/PccAppDecoder \
  --compressedStreamPath=/output/results/1F/manwithfruit_tracked/r04/1F_manwithfruit_tracked_r04.bin \
  --reconstructedDataPath=/output/results/1F/manwithfruit_tracked/r04/plys/1F_manwithfruit_tracked_r04_%04i.decoded.ply \
  --startFrameNumber=81 \
  --computeMetrics=0 \
  --computeChecksum=0
```

`--reconstructedDataPath` is a `printf`-style template for the reconstructed PLY files.

### Objective evaluation

Evaluate each reconstructed frame with MPEG GSC Metrics, using the
camera-annotated source, decoded PLY, and reference view resolution:

```bash
/usr/bin/time -f "$TIME_FORMAT" \
  -o /output/results/1F/manwithfruit_tracked/r04/metrics/1F_manwithfruit_tracked_r04_0081.metric.err \
  mpeg-gsc-metrics --verbose=1 --save=0 \
  --startFrame=0 --frameCount=1 --cpu=1 --threads=2 \
  --useCameraPosition=1 --width=3840 --height=2160 \
  --source=/output/results/frames/manwithfruit_tracked/frames/frame_0081.camerpos.ply \
  --decode=/output/results/1F/manwithfruit_tracked/r04/plys/1F_manwithfruit_tracked_r04_0081.decoded.ply \
  --output=/output/results/1F/manwithfruit_tracked/r04/metrics/1F_manwithfruit_tracked_r04_0081.decoded.ply.metric
```

Run the metrics command once per decoded frame. Use the reference view width
and height for the selected sequence; the example values above are for
`manwithfruit_tracked`. When measuring an individual PLY rather than a frame
template, `--startFrame=0 --frameCount=1` selects that one file. Use a thread
count between one and the number of evaluated views.

#### Result names required for CSV generation

[gsc_parse_vpcc_results.py](gsc_parse_vpcc_results.py) constructs paths from its arguments; it does not search for result files. For the `1F`, `manwithfruit_tracked`, `r04` example, use `-f 81 -n 1` (one frame). For an `NF` result, use `-n 32`. The results directory is `/output/results/1F/manwithfruit_tracked/r04`, and the base name is `1F_manwithfruit_tracked_r04`.

```text
/output/results/1F/manwithfruit_tracked/r04/
├── 1F_manwithfruit_tracked_r04.bin
├── 1F_manwithfruit_tracked_r04_enc_bitstream.txt
├── 1F_manwithfruit_tracked_r04.encoder.err
├── 1F_manwithfruit_tracked_r04.decoder.err
├── plys/
│   └── 1F_manwithfruit_tracked_r04_0081.decoded.ply
├── metrics/
│   ├── 1F_manwithfruit_tracked_r04_0081.decoded.ply.metric
│   └── 1F_manwithfruit_tracked_r04_0081.metric.err
└── additional frames follow the same naming scheme

/output/results/1F/manwithfruit_tracked/importance_scores/
└── 1F_manwithfruit_tracked_0081.importance.err
```

The encoder produces `_enc_bitstream.txt` when built with `BITSTREAM_TRACE`.
The `.encoder.err`, `.decoder.err`, each `.metric.err`, and each
`.importance.err` file must contain exactly one matching timing line:

```text
user_time=<seconds> wall_time=<elapsed> max_rss_KB=<kilobytes> exit_status=<status>
```

The `exit_status` field is optional. The commands above use GNU `time -o` to
write timing output separately from the command's diagnostics. Peak RSS is a
high-water mark, not a sum of all processes' memory. Keep any full command
logs separately and do not report failed runs.

The parser expects a decoded PLY, metric file, and metric timing file for every
frame in the requested range. It accepts a missing importance timing file but
then reports zero importance time and memory for that frame, making total
encoding complexity incomplete. Include the timing files even when reusing
scores across rate points or lengths.

Initialize the proposal CSV with its header, then append one row for each completed sequence, length, and rate point. For the example condition:

```bash
python3 ctc/gsc_parse_vpcc_results.py --print-header-row > /output/VPCC-GS.csv
python3 ctc/gsc_parse_vpcc_results.py \
  -d /output/results/1F/manwithfruit_tracked/r04 \
  -l 1F -s manwithfruit_tracked -r r04 -f 81 -n 1 \
  >> /output/VPCC-GS.csv
```

The CSV can be compared with [the anchor results](anchor_results/VPCC-GS.csv) and used to populate the reporting template.
Packed maps 0–3 have separate byte columns; `packed4plus_Byte` contains the
combined bytes for all packed maps with index 4 or higher. Regenerate existing
summary rows before combining them with the updated CSV header.

To create a comparison workbook, use [gsc_csv2excel.py](gsc_csv2excel.py):

```bash
python3 ctc/gsc_csv2excel.py \
  -t ctc/templates/WG7N1646_template.xlsm \
  -a ctc/anchor_results/VPCC-GS.csv \
  -p /output/VPCC-GS.csv \
  -x /output/WG7N1646_results.xlsm
```

## Additional options for experiments

Do not add coding overrides when generating the anchor. In particular, keep the packing, SH transform, quantization, and geometry-prediction settings in the CTC configuration files. The options below are examples for separate experiments, not part of the anchor:

* `cfg/gs4/gs-pack-none.cfg` — do not pack maps.
* `cfg/gs4/gs-pack-attributes.cfg` — pack attributes.
* `cfg/gs4/gs-pack-attributes-dc.cfg` — split SH over three packed maps:
  partition 0 (DC) shares map 0 with scale, opacity and rotation; partitions
  1–8 use map 1; remaining partitions use map 2.
* `cfg/gs4/gs-pack-all-in-one.cfg` — pack all maps.

`attributeSHPartitionPackedMapIndex` assigns packed-map indices by SH partition,
not by individual channel. Entries not supplied use `attributeColorPackedMapIndex`.
For a two-map DC/AC split, use `attributeSHPartitionPackedMapIndex: 0` and
`attributeColorPackedMapIndex: 1`. Used map indices must be contiguous from
zero. Reduced SH inputs use only their active partitions; unused trailing
`packedMapColumnsCount` entries are ignored, and missing entries default to one
column.

For a custom run, a configuration value can be overridden on the command line after the `--config` arguments. Examples include:

* `--keepIntermediateFiles=1 --debugPath=/output/debug` retains intermediate files for diagnosis.
* `--implicitPacking=0|1` and `--temporalPacking=0|1` control packing behavior when a packing mode is selected.
* `--shMappingMode=VALUE` selects a spherical-harmonics mapping mode; use the encoder help and relevant configuration files for supported values.
* `--enableGeometryPrediction=0|1` and `--geometryPredictionSegmentVal=VALUE` control segmented PEPGA-Chain geometry residual prediction.
* `--GSColmapFolderPath=/data/sequence/colmap_data/frame_0081/sparse/` supplies COLMAP camera data as SEI metadata.
* `--decodedAtlasInformationHash=1|2|3` adds the decoded atlas information hash SEI (MD5, CRC or checksum); the decoder verifies it and fails on a mismatch.
* `--lodSplitRatios=30,70` enables encoder LoD partitioning. The values define the split ratios; use `--lodTargetLodMask` on the decoder to choose which levels to reconstruct. A nonzero decoder mask selects the desired levels: `1` selects L0, `2` selects L1, and `3` selects both.

With adaptive SH quantization, `--disableAdaptiveShPruning=1` keeps Gaussians
that would otherwise be pruned and assigns them the largest bit depth delta used
by a non-prunable group, so they are coded with the same SH precision as the
least important retained Gaussians (one SH bit if every group is prunable). Uniform
SH dequantization rejects zero-bit streams because its reconstruction formula
is undefined at zero bit depth.

Use `bin/PccGs4AppEncoder --help` and `bin/PccAppDecoder --help` for the complete, build-specific option lists.

### Conformance checks

Build both applications with `-DCONFORMANCE_TRACE=ON`, then add
`--checkConformance=1 --path=/output/results/1F/manwithfruit_tracked/r04/1F_manwithfruit_tracked_r04_`
to the decoder command. The path is the common prefix before `enc_` and `dec_`
in the conformance log names. Stage the encoder logs alongside the bitstream;
decoder logs are written beside its input bitstream, independently of `--path`.

GS post-adaptation checksums are generated before comparison, including when no
reconstructed PLY output is requested. Picture logs describe coded videos, not
the logical attributes unpacked from them. For the GS encoder's single-frame
access units, aggregate video bitrate uses the maximum one-second sliding
window at the configured conformance frame rate (`--fps`, default 30);
shorter streams contribute their actual bytes without extrapolation.
