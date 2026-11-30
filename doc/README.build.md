Obtaining the software
======================

Clone
---------------
The authoritative location of the software is the following git
repository:
   <https://git.mpeg.expert/MPEG/3dgh/v-pcc/software/mpeg-pcc-tmc2>

Each released version may be identified by a version control system tag in
the form `release-v24.0` [1].

An example:

```console 
$ git clone \
   https://git.mpeg.expert/MPEG/3dgh/v-pcc/software/mpeg-pcc-tmc2.git
$ cd mpeg-pcc-tmc2
```

> It is strongly advised to obtain the software using the version control
> system rather than to download a zip (or other archive) of a particular
> release.  The build system uses the version control system to accurately
> identify the version being built.

Building 
------- 

The codec is supported on Linux, OSX and Windows platforms.  The build
configuration is managed using CMake.

> It is strongly advised to build the software in a separate build directory.

### Scripts

Bash scripts can be use to build mpeg-pcc-tmc2 project: 
- build.sh: build solutions.  
- clear.sh: clear solututions ( ./clear.sh all: to clear dependencies)
   
### OSX

```console
$ mkdir build
$ cd build
$ cmake ..
$ cmake --build . --config Release --parallel 8 
```

### Linux

```console
$ mkdir build
$ cd build
$ cmake ..
$ cmake --build . --config Release --parallel 8 
```

### Windows

```console
$ md build
$ cd build
$ cmake ..
$ cmake --build . --config Release --parallel 8 
```

### Regression tests

Configure with `-DTMC2_BUILD_TESTING=ON`, then build and run the GS regression tests:

```console
$ cmake --build build --config Release --target test_gs_sh_mapping test_gs_sh_point_set
$ cd build
$ ctest -C Release --output-on-failure -R gs_sh_
```

GS point-cloud adaptation currently supports 3 to 48 SH components in groups of three.
Larger or incomplete groups are rejected by the decoder and PLY readers.

### External dependencies

According to the CMake options defined in the CMakeLists.txt, the TMC2 required some external dependencies to work: 

* USE_JMAPP_VIDEO_CODEC: use JM software to encoder and decoder videos (codecId parameters must be set equal to 0 and the videoEncoderOccupancyPath, videoEncoderGeometryPath and videoEncoderAttributePath but be set the JM applications)
* USE_HMAPP_VIDEO_CODEC: use HM software to encoder and decoder videos (codecId parametesr must be set equal to 1 and the videoEncoderOccupancyPath, videoEncoderGeometryPath and videoEncoderAttributePath but be set the JM applications)
* USE_JMLIB_VIDEO_CODEC: use JM library to encoder and decoder videos (codecId parameter must be set equal to 2)
* USE_HMLIB_VIDEO_CODEC: use HM library to encoder and decoder videos (codecId parameter must be set equal to 3)
* USE_VTMLIB_VIDEO_CODEC: use VTM library to encoder and decoder videos (codecId parameter must be set equal to 4)
* USE_FFMPEG_VIDEO_CODEC: use FFMPEG library to encoder and decoder videos (codecId parameter must be set equal to 5). This mode is only available in the FFMPEG branch. 
* USE_SHMAPP_VIDEO_CODEC: use SHM software to encoder and decoder videos (codecId parametesr must be set equal to 6, the videoEncoderGeometryPath and videoEncoderAttributePath using the SHM application, and the videoEncoderOccupancyPath using the HM application)
* USE_HDRTOOLS: use HDRTools to convert the raw video files.

The video encoder softwares and libraries can be found in the corresponding repositories: 

* JM: https://vcgit.hhi.fraunhofer.de/jct-vc/JM.git
* HM: https://vcgit.hhi.fraunhofer.de/jvet/HM.git
* VTM: https://vcgit.hhi.fraunhofer.de/jvet/VVCSoftware_VTM.git
* SHM: https://vcgit.hhi.fraunhofer.de/jvet/SHM.git

Some changes have been made on these libraries to allow to use the three libraries at the same time and to increase the codec efficiencies for the V3C contents. The three codecs must be patched with the files:

* JM: dependencies/jm-modification/PCC_JM.patch
* HM: dependencies/hm-modification/<HM_VERSION>.patch
* VTM: dependencies/vtm-modification/adaptions_for_vtm_11_2.patch

By default according the the CMake options, the dependencies are cloned and patched by the cmake process.
For HM, CMake uses `HM_VERSION` (default: `HM-16.20+SCM-8.8`) and applies one of:

* dependencies/hm-modification/<HM_VERSION>.patch
* dependencies/hm-modification/<HM_VERSION>_with_RDO.patch (when `USE_HM_PCC_RDO=ON`)
 
The external dependencies could be downloaded, built and linked independenly.

JM: 
```console
   $ git clone checkout \
       https://vcgit.hhi.fraunhofer.de/jct-vc/JM.git \
       dependencies/jm19.0_lib
   $ cd dependencies/jm19.0_lib
   $ git patch ../jm-modification/PCC_JM.patch
``` 

HM: 
```console
   $ HM_VERSION=HM-16.20+SCM-8.8
   $ git clone checkout \
       https://vcgit.hhi.fraunhofer.de/jvet/HM.git \
       dependencies/${HM_VERSION}
   $ cd dependencies/${HM_VERSION}
   $ git apply ../hm-modification/${HM_VERSION}.patch --whitespace=nowarn
```

To test another HM baseline during migration:
```console
   $ cmake -S . -B build -DHM_VERSION=HM-18.0
```

For bootstrap configuration before patch porting:
```console
   $ cmake -S . -B build -DHM_VERSION=HM-18.0 -DHM_SKIP_PATCH=ON
```

VTM: 
```console
   $ git clone checkout \
       https://vcgit.hhi.fraunhofer.de/jvet/VVCSoftware_VTM.git \
       dependencies/VTM-11.2    
   $ cd dependencies/VTM-11.2
   $ git patch ../vtm-modification/adaptions_for_vtm_11_2.patch
``` 

HDRTools: 
```console
    $ git clone -b 0.17-dev \
       https://gitlab.com/standards/HDRTools.git \
       dependencies/HDRTools      
``` 

The pointcloud metrics can be computed inside the TM2 encoder and decoder according to the input parameters: 

* computeMetrics: Compute metrics
* uncompressedDataPath: Input pointcloud to encode. Multi-frame sequences may be represented by %04i
* normalDataPath:  Input pointcloud to encode. Multi-frame sequences may be represented by %04i
* resolution: Specify the intrinsic resolution
* dropdups: 0(detect), 1(drop), 2(average) subsequent points with same coordinates
* neighborsProc: 0(undefined), 1(average), 2(weighted average), 3(min), 4(max) neighbors with same geometric distance

The computations of the metrics are the same than the distances computed with the pcc_distortion software that can be found in: https://git.mpeg.expert/MPEG/3dgh/v-pcc/software/mpeg-pcc-dmetric.git.





