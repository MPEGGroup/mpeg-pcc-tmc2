# Video Point Cloud Compression - VPCC - mpeg-pcc-tmc2 test model candidate software

## Building

Bash scripts can be use to build mpeg-pcc-tmc2 project: 
- build.sh: build solutions.  
- clear.sh: clear solututions ( ./clear.sh all: to clear dependencies)
 
### OSX
- mkdir build
- cd build
- cmake .. 
- cmake --build . --config Release --parallel 8

### Linux
- mkdir build
- cd build
- cmake .. 
- cmake --build . --config Release --parallel 8

### Windows
- md build
- cd build
- cmake .. 
- cmake --build . --config Release --parallel 8

### V-PCC Basic and Extended profiles

For V-PCC Basic and V-PCC Extended profile experiments build TMC2 with a different release of the HEVC test model:

- cmake .. -DHM_VERSION=HM-16.20+SCM-8.8

### External dependencies

According to the CMake options defined in the CMakeLists.txt, the TMC2 required some external dependencies to work:

  - USE_JMAPP_VIDEO_CODEC: use JM software to encoder and decoder videos (codecId parameters must be set equal to 0 and the videoEncoderOccupancyPath, videoEncoderGeometryPath and videoEncoderAttributePath but be set the JM applications)
  - USE_HMAPP_VIDEO_CODEC: use HM software to encoder and decoder videos (codecId parametesr must be set equal to 1 and the videoEncoderOccupancyPath, videoEncoderGeometryPath and videoEncoderAttributePath but be set the JM applications)
  - USE_JMLIB_VIDEO_CODEC: use JM library to encoder and decoder videos (codecId parameter must be set equal to 2)
  - USE_HMLIB_VIDEO_CODEC: use HM library to encoder and decoder videos (codecId parameter must be set equal to 3)
  - USE_VTMLIB_VIDEO_CODEC: use VTM library to encoder and decoder videos (codecId parameter must be set equal to 4)
  - USE_FFMPEG_VIDEO_CODEC: use Kvazaar (HEVC encoder) and FFmpeg (HEVC decoder) to encode and decode videos (codecId parameter must be set equal to 5, or `--videoCodecId=FFMPEG` for the GS4 encoder). See [Kvazaar (FFmpeg) video codec](#kvazaar-ffmpeg-video-codec).
  - USE_SHMAPP_VIDEO_CODEC: use SHM software to encoder and decoder videos (codecId parametesr must be set equal to 6, the videoEncoderGeometryPath and videoEncoderAttributePath using the SHM application, and the videoEncoderOccupancyPath using the HM application)
  - USE_HDRTOOLS: use HDRTools to convert the raw video files.

The video encoder softwares and libraries can be found in the corresponding repositories: 

  - JM: https://vcgit.hhi.fraunhofer.de/jct-vc/JM.git
  - HM: https://vcgit.hhi.fraunhofer.de/jvet/HM.git
  - VTM: https://vcgit.hhi.fraunhofer.de/jvet/VVCSoftware_VTM.git
  - SHM: https://vcgit.hhi.fraunhofer.de/jvet/SHM.git

Some changes have been made on these libraries to allow to use the three libraries at the same time and to increase the codec efficiencies for the V3C contents. The three codecs must be patched with the files:

  - JM: dependencies/jm-modification/PCC_JM.patch
	- HM: dependencies/hm-modification/<HM_VERSION>.patch
  - VTM: dependencies/vtm-modification/adaptions_for_vtm_11_2.patch

By default according the the CMake options, the dependencies are cloned and patched by the cmake process.
For HM, CMake uses `HM_VERSION` (default: `HM-16.20+SCM-8.8`) and applies one of:

	- dependencies/hm-modification/<HM_VERSION>.patch
	- dependencies/hm-modification/<HM_VERSION>_with_RDO.patch (when `USE_HM_PCC_RDO=ON`)

The recommended way to build with a specific HM version is via `build.sh`:

	./build.sh                  # Release build with default HM-16.20+SCM-8.8
	./build.sh hm=18.0          # Release build with HM-18.0
	./build.sh debug hm=18.0    # Debug build with HM-18.0

Alternatively, CMake can be invoked directly (build directory must match the mode):

	cmake -S . -B build/Release -DHM_VERSION=HM-18.0
	cmake --build build/Release --parallel 8

To skip patch application entirely (e.g. to test against a raw, unmodified HM checkout):

	cmake -S . -B build/Release -DHM_VERSION=HM-18.0 -DHM_SKIP_PATCH=ON

The in-process HM encoder disables content light level and ambient viewing
environment SEI messages, which are not exposed as encoder options. Requested
decoded-picture-hash SEI messages remain enabled.

### Kvazaar (FFmpeg) video codec

Kvazaar is a 10-bit HEVC encoder that can be used instead of HM for the Gaussian splat (GS4) coding. 

#### 1. Build Kvazaar and FFmpeg

Requirements: `git`, `cmake`, `pkg-config`, `make` and a C compiler.

	./dependencies/ffmpeg-kvazaar/build_ffmpeg_kvazaar.sh

The script clones and builds Kvazaar (with `KVZ_BIT_DEPTH=10`) and FFmpeg n6.1, and installs them in `dependencies/ffmpeg-kvazaar/install`. Delete this folder to undo the installation.

#### 2. Build TMC2 with the FFMPEG codec enabled

	./build.sh ffmpeg                 # Release build with Kvazaar/FFmpeg support
	./build.sh ffmpeg hm=18.0         # combined with other options

`build.sh ffmpeg` sets `-DUSE_FFMPEG_VIDEO_CODEC=ON -DFFMPEG_DIR=dependencies/ffmpeg-kvazaar/install` and fails if step 1 has not been done. The same can be done directly with CMake:

	export PKG_CONFIG_PATH=$PWD/dependencies/ffmpeg-kvazaar/install/lib/pkgconfig:$PWD/dependencies/ffmpeg-kvazaar/install/lib64/pkgconfig:$PKG_CONFIG_PATH
	cmake -S . -B build/Release -DUSE_FFMPEG_VIDEO_CODEC=ON -DFFMPEG_DIR=$PWD/dependencies/ffmpeg-kvazaar/install
	cmake --build build/Release --parallel 8

#### 3. Select Kvazaar at run time

Set `--videoCodecId=FFMPEG` (`ffmpeg` is also accepted; the default is HM) and use the Kvazaar configuration files. Paths of `--geometryConfig`, `--attributeConfig` and `--packConfig` are relative to `--configurationFolder`.

| Configuration file | Option | Use |
|---|---|---|
| `cfg/gs4/ffmpeg/gs-main10-kvazaar-geometry.cfg` | `--geometryConfig` | Lossless geometry video (`lossless`, all-intra, no deblocking) |
| `cfg/gs4/ffmpeg/gs-main10-kvazaar-attribute.cfg` | `--attributeConfig` | Lossy attribute videos (all-intra, no deblocking, SAO) |
| `cfg/gs4/ffmpeg/gs-main10-kvazaar-pack.cfg` | `--packConfig` | Lossy packed videos (all-intra, no deblocking, SAO) |
| `cfg/gs4/ffmpeg/gs-main10-kvazaar-lossless.cfg` | all three options above | Lossless rate point: replaces the three files above |
| `cfg/gs4/rate/rNN/encoder-kvazaar.cfg` (`r01`-`r04`) | `--config` | Rate point QPs (`geometryQP`, `attributeXxxQP`, `packQP`) tuned for Kvazaar; replaces `encoder.cfg` |
| `cfg/gs4/rate/lossless/encoder-kvazaar.cfg` | `--config` | Best-effort CW near-lossless setup; selects the Kvazaar lossless video config for all three streams |

Notes:

- The video configs contain a single `KvazaarParams` line (comma-separated Kvazaar options, e.g. `preset=veryslow,period=1,gop=0,no-deblock,sao=full`). The QP is appended by the encoder from the rate config.
- The GS4 encoder assumes HEVC Main 10 (codec group IDC 1) for `FFMPEG`; no HM-specific `Profile` key is required in these video configs.
- `cfg/gs4/rate/lossless/encoder-kvazaar.cfg` provides the best-effort CW near-lossless settings and selects the Kvazaar lossless video config for geometry, attributes, and packed video.
- The decoder (`PccAppDecoder`) needs no codec option (the codec is derived from the bitstream high-level syntax), but it must be built with `./build.sh ffmpeg`.
- Without `--videoCodecId`, the encoder uses the compile-time default codec (HM when built with HM).

Encoder example:

```
./bin/PccGs4AppEncoder \
	--uncompressedDataPath=<sequence>/frame_%04i.ply \
	--configurationFolder=cfg/gs4/ \
	--config=cfg/gs4/gs-main10-kvazaar.cfg \
	--config=cfg/gs4/rate/r03/encoder-kvazaar.cfg \
	--frameCount=1 \
	--videoCodecId=FFMPEG \
	--compressedStreamPath=foo.v3c
```

For the best-effort CW near-lossless setup, use `cfg/gs4/rate/lossless/encoder-kvazaar.cfg` as the rate config; it selects `ffmpeg/gs-main10-kvazaar-lossless.cfg` for all three video streams.

Decoder example:

```
./bin/PccAppDecoder \
	--compressedStreamPath=S_r03.bin \
	--reconstructedDataPath=S_r03_%04i.decoded.ply
```

The external dependencies could be downloaded, built and linked independenly: 

- JM:
   
   git clone checkout https://vcgit.hhi.fraunhofer.de/jct-vc/JM.git dependencies/jm19.0_lib
   cd dependencies/jm19.0_lib
   git patch ../jm-modification/PCC_JM.patch

- HM:

	HM_VERSION=HM-16.20+SCM-8.8
	git clone --depth 1 --branch ${HM_VERSION} https://vcgit.hhi.fraunhofer.de/jvet/HM.git dependencies/${HM_VERSION}
	cd dependencies/${HM_VERSION}
	git apply ../hm-modification/${HM_VERSION}.patch --whitespace=nowarn

- VTM:

   git clone checkout https://vcgit.hhi.fraunhofer.de/jvet/VVCSoftware_VTM.git dependencies/VTM-11.2    
   cd dependencies/VTM-11.2
   git patch ../vtm-modification/adaptions_for_vtm_11_2.patch
 
- HDRTools

    git clone -b 0.17-dev https://gitlab.com/standards/HDRTools.git dependencies/HDRTools       

The pointcloud metrics can be computed inside the TM2 encoder and decoder according to the input parameters: 

    - computeMetrics: Compute metrics
    - uncompressedDataPath: Input pointcloud to encode. Multi-frame sequences may be represented by %04i
    - normalDataPath:  Input pointcloud to encode. Multi-frame sequences may be represented by %04i
    - resolution: Specify the intrinsic resolution
    - dropdups: 0(detect), 1(drop), 2(average) subsequent points with same coordinates
    - neighborsProc: 0(undefined), 1(average), 2(weighted average), 3(min), 4(max) neighbors with same geometric distance

The computations of the metrics are the same than the distances computed with the pcc_distortion software that can be found in: https://git.mpeg.expert/MPEG/3dgh/v-pcc/software/mpeg-pcc-dmetric.git.

## Software checks

From the repository root, use Python 3.12 or newer and install the pinned tools
in `.venv`.

### POSIX

```shell
python3 -m venv .venv
. .venv/bin/activate
python -m pip install -r requirements.txt
```

### Windows PowerShell

```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install -r requirements.txt
```

### Running the checks

On Windows with MSVC, use an x64 Visual Studio Developer PowerShell for the
commands above and below so that Ninja can find the C++ toolchain.

The commands below run the full software checks. Both scripts can rewrite
tracked files in place. For file-scoped checks and formatting, see the
[code-checks skill](.agents/skills/tmc2-code-checks/SKILL.md).

```shell
cmake -G Ninja -S . -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
cmake --build build
python checks/format.py
python checks/static_analysis.py
```
	
## Running

Configuration files are provided in the cfg directory to aid configuring the encoder.  The general pattern of usage is illustrated below, where
multiple configuration files control different aspects of the test conditions.

NB: parameters set in one configuration file override the same parameter in earlier files.  ie. order matters.

Further help text describing option usage is available using "./bin/PccAppEncoder --help" or "./bin/PccAppDecoder --help".

### PccAppEncoder

```
./bin/PccAppEncoder \
	--configurationFolder=cfg/ \
	--config=cfg/common/ctc-common.cfg \
	--config=cfg/condition/ctc-all-intra.cfg \
	--config=cfg/sequence/longdress_vox10.cfg \
	--config=cfg/rate/ctc-r3.cfg \
	--uncompressedDataFolder=~/mpeg_datasets/CfP/datasets/Dynamic_Objects/People/ \
	--frameCount=1 \
	--videoEncoderPath=../external/HM-<version>/bin/TAppEncoderStatic \
	--colorSpaceConversionPath=../external/HDRTools/bin/HDRConvert \
	--reconstructedDataPath=S26C03R03_rec_%04d.ply \
	--compressedStreamPath=S26C03R03.bin 
```

### PccAppDecoder

```
./bin/PccAppDecoder \
	--compressedStreamPath=S26C03R03.bin \
	--videoDecoderPath=../external/HM-<version>/bin/TAppDecoderStatic \
	--colorSpaceConversionPath=../external/HDRTools/bin/HDRConvert \ 
	--inverseColorSpaceConversionConfig=cfg/hdrconvert/yuv420torgb444.cfg \
	--reconstructedDataPath=S26C03R03_dec_%04d.ply 
```

### Scripts

More examples of running could be found in ./test/runme_linux.sh. 

These examples can be start based on your system with the following scripts:
- ./test/runme_linux.sh
- ./test/runme_windows.bat
- ./test/runme_osx.sh

The V3C common test condition (CTC) command lines could be found in ./test/ctc_command_line.sh. 

## SHVC Information

The SHVC software used in the program can be obtained from the link below.
	https://hevc.hhi.fraunhofer.de/svn/svn_SHVCSoftware/tags/SHM-12.4/

The additional Enhanced Layer will be used by SHVC codec according to the number of entries entered in the SHVCLayer in the encoder.
SHVCRateX and SHVCRateY refer to the width and height resolution reduction rate of 2D images of additional layers.
The decoder uses the video corresponding to the layer entered into the SHVCLayerID. LID 0 has the lowest density, and if 3 layers are used, LID 2 has the same density as V-PCC TMC2 output.
Occupancy Map video encode/decode using same version of HM encooder/decoder.


### SHVC Running 3layer PccAppEncoder

```
./bin/PccAppEncoder \
	--configurationFolder=cfg/ \
	--config=cfg/common/ctc-common.cfg \
	--config=cfg/condition/ctc-random-access-svc-3L.cfg \
	--config=cfg/sequence/longdress_vox10.cfg \
	--config=cfg/rate/ctc-r3.cfg \
	--uncompressedDataFolder=~/mpeg_datasets/CfP/datasets/Dynamic_Objects/People/ \
	--frameCount=1 \
	--videoEncoderGeometryPath=..\bin\win\TAppEncoder.exe \
	--videoEncoderAttributePath=..\bin\win\TAppEncoder.exe \
 	--videoEncoderOccupancyPath=..\bin\win\occupancy\TAppEncoder.exe \
	--colorSpaceConversionPath=../external/HDRTools/bin/HDRConvert \
	--reconstructedDataPath=S26C03R03_rec_%04d.ply \
	--compressedStreamPath=S26C03R03.bin \
	--SHVCLayer=2 \
	--SHVCRateX=2 \
	--SHVCRateY=2
```

### SHVC Running 3layer PccAppDecoder

```
./bin/PccAppDecoder \
	--compressedStreamPath=S26C03R03.bin \
	--videoDecoderGeometryPath=..\bin\win\TAppDecoder.exe \
	--videoDecoderAttributePath=..\bin\win\TAppDecoder.exe \
	--videoDecoderOccupancyPath=..\bin\win\occupancy\TAppDecoder.exe \
	--colorSpaceConversionPath=../external/HDRTools/bin/HDRConvert \ 
	--inverseColorSpaceConversionConfig=cfg/hdrconvert/yuv420torgb444.cfg \
	--reconstructedDataPath=S26C03R03_dec_%04d.ply \
	--SHVCLayerID=2 
```

### PccGs4AppEncoder

```
./bin/PccGs4AppEncoder \
	--uncompressedDataPath=/path/to/ply_file.ply \
   	--configurationFolder=./mpeg-pcc-tmc2/cfg/gs4/ \
	--config=./mpeg-pcc-tmc2/cfg/gs4/hm-main10/gs-main10-common.cfg \
	--config=./mpeg-pcc-tmc2/cfg/gs4/gs-pack-none.cfg \
	--config=./mpeg-pcc-tmc2/cfg/gs4/hm-main10/rate/r04.cfg \
	--compressedStreamPath=/path/to/compressed_file.v3c \
```

more information you can find [here](source/app/PccGs4AppEncoder/README.md) 

### Software manual

More informations can be found in the [user manuel](doc/mpeg-pcc-tm2-sw-manual.pdf).


###
