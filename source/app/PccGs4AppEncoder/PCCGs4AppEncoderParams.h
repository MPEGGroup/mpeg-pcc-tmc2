/* The copyright in this software is being made available under the BSD
 * License, included below. This software may be subject to other third party
 * and contributor rights, including patent rights, and no such rights are
 * granted under this license.
 *
 * Copyright (c) 2026, ISO/IEC
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 *  * Redistributions of source code must retain the above copyright notice,
 *    this list of conditions and the following disclaimer.
 *  * Redistributions in binary form must reproduce the above copyright notice,
 *    this list of conditions and the following disclaimer in the documentation
 *    and/or other materials provided with the distribution.
 *  * Neither the name of the ISO/IEC nor the names of its contributors may
 *    be used to endorse or promote products derived from this software without
 *    specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS
 * BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF
 * THE POSSIBILITY OF SUCH DAMAGE.
 */
#ifndef _CRT_SECURE_NO_WARNINGS
#define _CRT_SECURE_NO_WARNINGS
#endif

#include "PCCGSEncoder.h"
#include "PCCAdaptation.h"
#include <program_options_lite.h>
#include <set>

using namespace std;

//---------------------------------------------------------------------------
// :: Command line / config parsing helpers

namespace pcc {

static std::istream &operator>>( std::istream &in, PCCCodecId &val ) {
  val = UNKNOWN_CODEC;
  std::string tmp;
  in >> tmp;
#ifdef USE_JMAPP_VIDEO_CODEC
  if ( tmp == "JMAPP" || tmp == "jmapp" ) { val = JMAPP; }
#endif
#ifdef USE_HMAPP_VIDEO_CODEC
  if ( tmp == "HMAPP" || tmp == "hmapp" ) { val = HMAPP; }
#endif
#ifdef USE_SHMAPP_VIDEO_CODEC
  if ( tmp == "SHMAPP" || tmp == "shmapp" || tmp == "shm" || tmp == "shm2" || tmp == "shm3" ) { val = SHMAPP; }
#endif
#ifdef USE_JMLIB_VIDEO_CODEC
  if ( tmp == "JMLIB" || tmp == "jmlib" || tmp == "jm" || tmp == "avc" ) { val = JMLIB; }
#endif
#ifdef USE_HMLIB_VIDEO_CODEC
  if ( tmp == "HMLIB" || tmp == "hmlib" || tmp == "hm" || tmp == "hevc" ) { val = HMLIB; }
#endif
#ifdef USE_VTMLIB_VIDEO_CODEC
  if ( tmp == "VTMLIB" || tmp == "vtmlib" || tmp == "vtm" || tmp == "vvc" ) { val = VTMLIB; }
#endif
#ifdef USE_VVLIB_VIDEO_CODEC
  if ( tmp == "VVLIB" || tmp == "vvlib" || tmp == "vv" || tmp == "vvenc" ) { val = VVLIB; }
#endif
#ifdef USE_FFMPEG_VIDEO_CODEC
  if ( tmp == "FFMPEG" || tmp == "ffmpeg" ) { val = FFMPEG; }
#endif
  if ( val == UNKNOWN_CODEC ) { fprintf( stderr, "PCCCodecId could not be indentified from: \"%s\" \n", tmp.c_str() ); }
  return in;
}

static std::istream &operator>>( std::istream &in, std::vector<int> &vector ) {
  std::string str;
  in >> str;
  str.erase( std::remove( str.begin(), str.end(), ' ' ), str.end() );
  size_t pos = 0;
  while ( ( pos = str.find( "," ) ) != std::string::npos ) {
    vector.push_back( std::stoi( str.substr( 0, pos ) ) );
    str.erase( 0, pos + 1 );
  }
  vector.push_back( std::stoi( str.substr( 0, pos ) ) );
  return in;
}

}  // namespace pcc

struct PCCApplicationParameters {
  std::string configurationFolder_;
  std::string uncompressedDataPath_;
  std::string compressedStreamPath_;
  std::string geometryConfig_;
  std::string attributeConfig_;
  std::string packConfig_;
  size_t      startFrameNumber_ = 0;
  size_t      frameCount_       = 0;
  size_t      nbThread_         = 0;

  // Column width shared with PCCGSEncoderParameters::print() and PCCAdaptationParameters::print()
  // so that the three reported sections line up.
  static std::string field( const std::string &label ) {
    std::string s = label + ":";
    if ( s.size() < 38 ) { s.resize( 38, ' ' ); }
    return s;
  }

  void print() const {
    std::cout << "Application parameters: \n";
    std::cout << "  " << field( "configurationFolder" ) << configurationFolder_ << "\n";
    std::cout << "  " << field( "uncompressedDataPath" ) << uncompressedDataPath_ << "\n";
    std::cout << "  " << field( "compressedStreamPath" ) << compressedStreamPath_ << "\n";
    std::cout << "  " << field( "geometryConfig" ) << geometryConfig_ << "\n";
    std::cout << "  " << field( "attributeConfig" ) << attributeConfig_ << "\n";
    std::cout << "  " << field( "packConfig" ) << packConfig_ << "\n";
    std::cout << "  " << field( "startFrameNumber" ) << startFrameNumber_ << "\n";
    std::cout << "  " << field( "frameCount" ) << frameCount_ << "\n";
    std::cout << "  " << field( "nbThread" ) << nbThread_ << "\n";
  }
};

//---------------------------------------------------------------------------
// :: Command line / config parsing

bool parseParameters( int                           argc,
                      char                         *argv[],
                      PCCApplicationParameters     &applicationParams,
                      pcc::PCCGSEncoderParameters  &encoderParams,
                      pcc::PCCAdaptationParameters &adaptationParams ) {
  namespace po    = df::program_options_lite;
  bool print_help = false;

  // The definition of the program/config options, along with default values.
  //
  // NB: when updating the following tables:
  //      (a) please keep to 80-columns for easier reading at a glance,
  //      (b) do not vertically align values -- it breaks quickly
  //
  // clang-format off
  po::Options opts;
  opts.addOptions()
    ( "help", print_help, false, 
      "This help text" )
    ( "c,config", 
    po::parseConfigFile, 
      "Configuration file name" )
    ( "configurationFolder",
      applicationParams.configurationFolder_,
      applicationParams.configurationFolder_,
      "Folder where the configuration files are stored,use for cfg relative paths." )
    ( "uncompressedDataPath",
      applicationParams.uncompressedDataPath_,
      applicationParams.uncompressedDataPath_,
      "Input pointcloud to encode. Multi-frame sequences may be represented by %04i" )
    ( "compressedStreamPath",
      applicationParams.compressedStreamPath_,
      applicationParams.compressedStreamPath_,
      "Output(encoder) compressed bitstream" )
    ( "geometryConfig",
      applicationParams.geometryConfig_,
      applicationParams.geometryConfig_,
      "HM configuration file for geometry video compression" )
    ( "attributeConfig",
      applicationParams.attributeConfig_,
      applicationParams.attributeConfig_,
      "HM configuration file for attribute video compression" )
    ( "packConfig",
      applicationParams.packConfig_,
      applicationParams.packConfig_,
      "HM configuration file for packed video compression" )
    ( "startFrameNumber",
      applicationParams.startFrameNumber_,
      applicationParams.startFrameNumber_,
      "First frame to process in a multi-frame sequence" )
    ( "frameCount",
      applicationParams.frameCount_,
      applicationParams.frameCount_,
      "Number of frames to process from startFrameNumber (0 = all frames)" )
    ( "nbThread",
      applicationParams.nbThread_,
      applicationParams.nbThread_,
      "Number of threads to use (0 = auto)" )
    
    // Adaptation parameters
    ( "enableDuplicateMerging",
      adaptationParams.enableDuplicateMerging_,
      adaptationParams.enableDuplicateMerging_,
      "Enable merging of duplicate positions (default: 0)" )
    ( "rotQuaternionRepresentationType",
      adaptationParams.rotQuaternionRepresentationType_,
      adaptationParams.rotQuaternionRepresentationType_,
      "Rotation representation: 0=3-component tangent-space x/w,y/w,z/w (default), 1=4-component w,x,y,z" )
    ("shExplicitMappingFlag",
      adaptationParams.shExplicitMappingFlag_,
      adaptationParams.shExplicitMappingFlag_,
      "Mapping spherical harmonics AC coefficients to video using interleaved mode")
    ( "isPlanar",
      adaptationParams.isPlanar_,
      adaptationParams.isPlanar_,
      "Indicate whether SH mapping is planar (default: false). Only considered when shExplicitMappingFlag is 1" )
    ( "adaptiveQuantizationMode",
      adaptationParams.adaptiveQuantizationMode_,
      adaptationParams.adaptiveQuantizationMode_,
      "Adaptive SH quantization mode: 0=log, 1=percentile" )
    ( "enableAdaptiveShQuantization",
      adaptationParams.enableAdaptiveShQuantization_,
      adaptationParams.enableAdaptiveShQuantization_,
      "Enable adaptive SH quantization" )
     ( "disableAdaptiveShPruning",
      adaptationParams.disableAdaptiveShPruning_,
      adaptationParams.disableAdaptiveShPruning_,
      "Disable pruning of Gaussians assigned 0 adaptive SH bits; such Gaussians use the largest bit depth delta of "
      "the non-prunable groups (one SH bit if all groups are prunable)" )
    ( "adaptiveBitshifts",
      adaptationParams.adaptiveShBitshifts_,
      adaptationParams.adaptiveShBitshifts_,
      "Comma-separated mapping from quantization group ID to SH bitshift" )
    ( "importanceScoresPath",
      adaptationParams.importanceScoresPath_,
      adaptationParams.importanceScoresPath_,
      "Path to text file containing gaussian importance scores" )
    // Encoder parameters
    ( "geometryQP",
      encoderParams.geometryQP_,
      encoderParams.geometryQP_,
      "QP for compression of geometry video" )
    ( "attributeScaleQP",
      encoderParams.attributeScaleQP_,
      encoderParams.attributeScaleQP_,
      "QP for compression of scale attribute video" )
    ( "attributeOpacityQP",
      encoderParams.attributeOpacityQP_,
      encoderParams.attributeOpacityQP_,
      "QP for compression of opacity attribute video" )
    ( "attributeRotationQP",
      encoderParams.attributeRotationQP_,
      encoderParams.attributeRotationQP_,
      "QP for compression of rotation attribute video" )
    ( "attributeColorQP",
      encoderParams.attributeColorQP_,
      encoderParams.attributeColorQP_,
      "QP for compression of color/SH attribute video" )
    ( "packQP",
      encoderParams.packQP_,
      encoderParams.packQP_,
      "QP for compression of packed video" )
    ( "occupancyResolution",
      encoderParams.occupancyResolution_,
      encoderParams.occupancyResolution_,
      "Occupancy resolution for raw points patches" )
    ( "geometryBitDepth3D",
      encoderParams.geometryBitDepth3D_,
      encoderParams.geometryBitDepth3D_,
      "Bit depth for 3D geometry coordinates" )
    ( "geometryBitDepth2D",
      encoderParams.geometryBitDepth2D_,
      encoderParams.geometryBitDepth2D_,
      "Bit depth for 2D geometry representation" )
    ( "attributeBitDepth2D",
      encoderParams.attributeBitDepth2D_,
      encoderParams.attributeBitDepth2D_,
      "Bit depth for 2D attribute representation" )
    ( "minimumImageWidth",
      encoderParams.minimumImageWidth_,
      encoderParams.minimumImageWidth_, 
      "Minimum width of packed patch frame" )
    ( "minimumImageHeight",
      encoderParams.minimumImageHeight_,
      encoderParams.minimumImageHeight_,
      "Minimum height of packed patch frame" )
    ( "raw3dOffsetBitCountExplicitModeFlag",
      encoderParams.raw3dOffsetBitCountExplicitModeFlag_,
      encoderParams.raw3dOffsetBitCountExplicitModeFlag_,
      "Enable explicit mode for 3D offset bit count" )
    ( "patchTranspositionFlag",
      encoderParams.patchTranspositionFlag_,
      encoderParams.patchTranspositionFlag_,
      "Patch Transposition" )
    ( "raw3dOffsetAxisBitCountMinus1",
      encoderParams.raw3dOffsetAxisBitCountMinus1_,
      encoderParams.raw3dOffsetAxisBitCountMinus1_,
      "3D offset axis bit count minus 1 (used when explicit mode is enabled)" )
    ( "packGeometry",
      encoderParams.packGeometry_,
      encoderParams.packGeometry_,
      "Pack geometry using the packed video extension (VPS_EXT_PACKED_2)" )
    ( "packAttributes",
      encoderParams.packAttributes_,
      encoderParams.packAttributes_,
      "Pack attributes using the packed video extension (VPS_EXT_PACKED_2)" )
    ("implicitPacking", //m76092
      encoderParams.implicitPacking_,
      encoderParams.implicitPacking_,
      "Enable implicit packing (0(default): explicit mode, 1: implicit mode)")
    ("temporalPacking", //m76086
      encoderParams.temporalPacking_,
      encoderParams.temporalPacking_,
      "Temporal packing (0(default): disabled, 1: enabled)")
    ( "automaticPackedMaps",
      encoderParams.automaticPackedMaps_,
      encoderParams.automaticPackedMaps_,
      "Automatically assign regions to dimension-limited packed maps" )
    ( "automaticPackedMapsCtcQpGroups",
      encoderParams.automaticPackedMapsCtcQpGroups_,
      encoderParams.automaticPackedMapsCtcQpGroups_,
      "Separate SH and non-SH attributes into CTC QP groups in automatic packed maps" )
    ( "maxPackedMapWidth",
      encoderParams.maxPackedMapWidth_,
      encoderParams.maxPackedMapWidth_,
      "Maximum coded packed map width in luma samples" )
    ( "maxPackedMapHeight",
      encoderParams.maxPackedMapHeight_,
      encoderParams.maxPackedMapHeight_,
      "Maximum coded packed map height in luma samples" )
    ( "lodSplitRatios", //m76746
      encoderParams.lodSplitRatios_,
      encoderParams.lodSplitRatios_,
      "LoD split ratios (vector of positive integers), the length of the vector indicating the number of LoD levels; defaults to { 1 } for no splitting." )
    ( "geometryPackedMapIndex",
      encoderParams.geometryPackedMapIndex_,
      encoderParams.geometryPackedMapIndex_,
      "Packed map index for geometry" )
    ( "attributeScalePackedMapIndex",
      encoderParams.attributeScalePackedMapIndex_,
      encoderParams.attributeScalePackedMapIndex_,
      "Packed map index for scale attribute" )
    ( "attributeOpacityPackedMapIndex",
      encoderParams.attributeOpacityPackedMapIndex_,
      encoderParams.attributeOpacityPackedMapIndex_,
      "Packed map index for opacity attribute" )
    ( "attributeRotationPackedMapIndex",
      encoderParams.attributeRotationPackedMapIndex_,
      encoderParams.attributeRotationPackedMapIndex_,
      "Packed map index for rotation attribute" )
    ( "attributeColorPackedMapIndex",
      encoderParams.attributeColorPackedMapIndex_,
      encoderParams.attributeColorPackedMapIndex_,
      "Packed map index for texture and default for SH partitions" )
    ( "attributeSHPartitionPackedMapIndex",
      encoderParams.attributeSHPartitionPackedMapIndex_,
      std::vector<int>{},
      "Packed map index for each SH partition, comma-separated; remaining partitions use the default" )
    ( "packedMapColumnsCount",
      encoderParams.packedMapColumnsCount_,
      std::vector<int>{},
      "Number of columns for each packed map (e.g., '4,8' for 4 columns in map 0, 8 in map 1)" )
    ( "debugPath",
      encoderParams.debugPath_,
      encoderParams.debugPath_,
      "Path for debug output files" )
    ( "videoCodecId",
      encoderParams.videoCodecId_,
      encoderParams.videoCodecId_,
      "Video codec used for geometry/attribute/packed video (e.g. HMLIB, FFMPEG)" )
    ( "GSColmapFolderPath",
      encoderParams.gsColmapFolderPath_,
      encoderParams.gsColmapFolderPath_,
      "Colmap based Base Sparse Folder containing images.txt/cameras.txt and images.bin/cameras.bin files")
    
    // Gaussian Splatting encoder parameters
    ( "gsdTransform2dPresentFlag",
      encoderParams.gsdTransform2dPresentFlag_,
      encoderParams.gsdTransform2dPresentFlag_,
      "Enable 2D transform for SH (m75038 or m75790)" )
    ( "dataAdaptiveShTransformEnabled",
      encoderParams.dataAdaptiveShTransformEnabled_,
      encoderParams.dataAdaptiveShTransformEnabled_,
      "Enable data adaptive SH transform (m75790)" )
    ( "adaptivePcaEnabled",
      encoderParams.adaptivePcaEnabled_,
      encoderParams.adaptivePcaEnabled_,
      "Enable adaptive global/group PCA selection (m76164)" )
    ( "gsdPcaDcFlag",
      encoderParams.gsdPcaDcFlag_,
      encoderParams.gsdPcaDcFlag_,
      "Enable PCA for DC component of SH (m76858)" )
    ( "enableShNonUniformQuantization",
      encoderParams.enableShNonUniformQuantization_,
      encoderParams.enableShNonUniformQuantization_,
      "Enable non-uniform quantization for SH (m75025)" )
    ( "enableOpacityNonUniformQuantization",
      encoderParams.enableOpacityNonUniformQuantization_,
      encoderParams.enableOpacityNonUniformQuantization_,
      "Enable non-uniform quantization for opacity (m76122)" )
    ("linearOpacity",
      encoderParams.encodeLinearOpacity_,
      encoderParams.encodeLinearOpacity_,
      "Enable linear opacity encoding")
    ( "enableScaleNonUniformQuantization",
      encoderParams.enableScaleNonUniformQuantization_,
      encoderParams.enableScaleNonUniformQuantization_,
      "Enable non-uniform quantization for Scale (m76123)" )
    ( "shPredictionEnabled",
      encoderParams.shPredictionEnabled_,
      encoderParams.shPredictionEnabled_,
      "Enable SH linear prediction (m76155). Requires gsdTransform2dPresentFlag=1" )
    ( "enableScalePowerTransform",
      encoderParams.enableScalePowerTransform_,
      encoderParams.enableScalePowerTransform_,
      "Enable power transform + 2-segment PLS for scale (m76151)" )
    ( "enableShDimensionReduction",
      adaptationParams.enableShDimensionReduction_,
      adaptationParams.enableShDimensionReduction_,
      "Enable SH dimension reduction after 2D transform (m76859)" )
    ( "enableShDimensionReductionSkipNonretained",
      encoderParams.enableShDimensionReductionSkipNonretained_,
      encoderParams.enableShDimensionReductionSkipNonretained_,
      "When SH dimension reduction is enabled and this flag is 1, skip packing non-retained SH components (reduces bitstream)" )
    ( "enableGeometryPrediction",
      encoderParams.enableGeometryPrediction_,
      encoderParams.enableGeometryPrediction_,
      "Enable Geometry residual prediction aka PEPGA-Chain (m78255))." )
    ( "geometryPredictionSegmentVal",
      encoderParams.geometryPredictionSegmentVal_,
      encoderParams.geometryPredictionSegmentVal_,
      "Segment size for Geometry residual prediction; must be greater than zero when enabled (m78255)." )
    ( "rawPatchDataArrangementMethod",
      encoderParams.rawPatchDataArrangementMethod_,
      encoderParams.rawPatchDataArrangementMethod_,
      "Raw patch data arrangement method: 0=sequential (only 0 is supported) (m76580)" )

    // VUI parameters (Annex G – ISO/IEC 23090-5)
    ( "aspsVuiParametersPresentFlag",
      encoderParams.aspsVuiParametersPresentFlag_,
      encoderParams.aspsVuiParametersPresentFlag_,
      "Enable VUI parameters in ASPS (asps_vui_parameters_present_flag)" )
    ( "vuiTimingInfoPresentFlag",
      encoderParams.vuiTimingInfoPresentFlag_,
      encoderParams.vuiTimingInfoPresentFlag_,
      "VUI: timing info present flag (vui_timing_info_present_flag)" )
    ( "vuiNumUnitsInTick",
      encoderParams.vuiNumUnitsInTick_,
      encoderParams.vuiNumUnitsInTick_,
      "VUI: number of time units per clock tick (vui_num_units_in_tick)" )
    ( "vuiTimeScale",
      encoderParams.vuiTimeScale_,
      encoderParams.vuiTimeScale_,
      "VUI: time scale in Hz (vui_time_scale)" )
    ( "vuiPocProportionalToTimingFlag",
      encoderParams.vuiPocProportionalToTimingFlag_,
      encoderParams.vuiPocProportionalToTimingFlag_,
      "VUI: POC proportional to timing flag (vui_poc_proportional_to_timing_flag)" )
    ( "vuiNumTicksPocDiffOneMinus1",
      encoderParams.vuiNumTicksPocDiffOneMinus1_,
      encoderParams.vuiNumTicksPocDiffOneMinus1_,
      "VUI: num ticks poc diff one minus 1 (vui_num_ticks_poc_diff_one_minus1)" )
    ( "vuiHrdParametersPresentFlag",
      encoderParams.vuiHrdParametersPresentFlag_,
      encoderParams.vuiHrdParametersPresentFlag_,
      "VUI: HRD parameters present flag (vui_hrd_parameters_present_flag)" )
    ( "vuiUnitInMetresFlag",
      encoderParams.vuiUnitInMetresFlag_,
      encoderParams.vuiUnitInMetresFlag_,
      "VUI: coordinates expressed in metres (vui_unit_in_metres_flag)" )
    ( "vuiDisplayBoxInfoPresentFlag",
      encoderParams.vuiDisplayBoxInfoPresentFlag_,
      encoderParams.vuiDisplayBoxInfoPresentFlag_,
      "VUI: display box info present flag (vui_display_box_info_present_flag)" )
    ( "vuiDisplayBoxOriginX",
      encoderParams.vuiDisplayBoxOriginX_,
      encoderParams.vuiDisplayBoxOriginX_,
      "VUI: display box origin X (vui_display_box_origin[0])" )
    ( "vuiDisplayBoxOriginY",
      encoderParams.vuiDisplayBoxOriginY_,
      encoderParams.vuiDisplayBoxOriginY_,
      "VUI: display box origin Y (vui_display_box_origin[1])" )
    ( "vuiDisplayBoxOriginZ",
      encoderParams.vuiDisplayBoxOriginZ_,
      encoderParams.vuiDisplayBoxOriginZ_,
      "VUI: display box origin Z (vui_display_box_origin[2])" )
    ( "vuiDisplayBoxSizeX",
      encoderParams.vuiDisplayBoxSizeX_,
      encoderParams.vuiDisplayBoxSizeX_,
      "VUI: display box size X (vui_display_box_size[0])" )
    ( "vuiDisplayBoxSizeY",
      encoderParams.vuiDisplayBoxSizeY_,
      encoderParams.vuiDisplayBoxSizeY_,
      "VUI: display box size Y (vui_display_box_size[1])" )
    ( "vuiDisplayBoxSizeZ",
      encoderParams.vuiDisplayBoxSizeZ_,
      encoderParams.vuiDisplayBoxSizeZ_,
      "VUI: display box size Z (vui_display_box_size[2])" )
    ( "vuiAnchorPointPresentFlag",
      encoderParams.vuiAnchorPointPresentFlag_,
      encoderParams.vuiAnchorPointPresentFlag_,
      "VUI: anchor point present flag (vui_anchor_point_present_flag)" )
    ( "vuiAnchorPointX",
      encoderParams.vuiAnchorPointX_,
      encoderParams.vuiAnchorPointX_,
      "VUI: anchor point X integer coordinate (vui_anchor_point[0])" )
    ( "vuiAnchorPointY",
      encoderParams.vuiAnchorPointY_,
      encoderParams.vuiAnchorPointY_,
      "VUI: anchor point Y integer coordinate (vui_anchor_point[1])" )
    ( "vuiAnchorPointZ",
      encoderParams.vuiAnchorPointZ_,
      encoderParams.vuiAnchorPointZ_,
      "VUI: anchor point Z integer coordinate (vui_anchor_point[2])" )

    ( "keepIntermediateFiles",
      encoderParams.keepIntermediateFiles_,
      encoderParams.keepIntermediateFiles_,
      "Keep intermediate files: RGB, YUV and bin" )      
    ( "attributeOrder",
      encoderParams.attributeOrder_,
      encoderParams.attributeOrder_,
      "Comma-separated AttributeTypeId integers for VPS/V3C attribute order "
      "(e.g. '2,5,6,7' = opacity,SH,scale,rotation). Empty = default order." )
    ( "tierFlag",
      encoderParams.tierFlag_,
      encoderParams.tierFlag_,
      "V3C profile tier flag (0: tier 0, 1: tier 1, 2: automatic)" )
    ( "levelIdc",
      encoderParams.levelIdc_,
      encoderParams.levelIdc_,
      "V3C level IDC (0: select automatically; level 8.5 is used with a warning if no requested level fits)" )
    ( "ptlPriorityOrderEnableFlag",
      encoderParams.ptlPriorityOrderEnableFlag_,
      encoderParams.ptlPriorityOrderEnableFlag_,
      "Enable ptl_priority_order_enable_flag in profile_tier_level()" );

  // clang-format on
  po::setDefaults( opts );
  po::ErrorReporter         err;
  const list<const char *> &argv_unhandled = po::scanArgv( opts, argc, (const char **)argv, err );
  for ( const auto arg : argv_unhandled ) { printf( "Unhandled argument ignored: %s \n", arg ); }

  if ( argc == 1 || print_help ) {
    po::doHelp( std::cout, opts, 78 );
    return false;
  }

  applicationParams.print();

  // The vector parser appends, so the default is applied here instead of via setDefaults().
  if ( encoderParams.packedMapColumnsCount_.empty() ) { encoderParams.packedMapColumnsCount_ = { 4, 4 }; }

  // Validate attributeOrder if specified
  if ( !encoderParams.attributeOrder_.empty() ) {
    static const std::set<int> validIds = { 2, 5, 6, 7 };  // TRANSPARENCY, SH, SCALE, ROTATION
    if ( encoderParams.attributeOrder_.size() != 4 ) {
      std::cerr << "Error: attributeOrder must contain exactly 4 AttributeTypeId values\n";
      return false;
    }
    std::set<int> seen;
    for ( int id : encoderParams.attributeOrder_ ) {
      if ( !validIds.count( id ) ) {
        std::cerr << "Error: unsupported AttributeTypeId in attributeOrder: " << id << "\n";
        return false;
      }
      if ( !seen.insert( id ).second ) {
        std::cerr << "Error: duplicate AttributeTypeId in attributeOrder: " << id << "\n";
        return false;
      }
    }
  }

  // LoD is enabled if lodSplitRatios has 2 or more entries
  if ( encoderParams.lodSplitRatios_.size() >= 2 ) { encoderParams.lodEnabled_ = true; }

  if ( encoderParams.automaticPackedMaps_ ) {
    if ( encoderParams.temporalPacking_ ) {
      std::cerr << "Error: automaticPackedMaps cannot be combined with temporalPacking\n";
      return false;
    }
    if ( encoderParams.maxPackedMapWidth_ <= 0 || encoderParams.maxPackedMapHeight_ <= 0 ) {
      std::cerr << "Error: maximum packed map dimensions must be positive\n";
      return false;
    }
  }
  if ( encoderParams.automaticPackedMapsCtcQpGroups_ &&
       ( !encoderParams.automaticPackedMaps_ || !encoderParams.packAttributes_ ||
         encoderParams.packQP_.empty() || encoderParams.packQP_.size() > 2 ) ) {
    std::cerr << "Error: automaticPackedMapsCtcQpGroups requires automatic attribute packing "
                 "and one or two packQP values\n";
    return false;
  }

  if ( encoderParams.shPredictionEnabled_ && !encoderParams.gsdTransform2dPresentFlag_ ) {
    std::cerr << "Error: shPredictionEnabled=1 is not allowed with gsdTransform2dPresentFlag=0; "
                 "SH linear prediction is only applied after the 2D SH transform\n";
    return false;
  }

  if ( encoderParams.tierFlag_ < 0 || encoderParams.tierFlag_ > 2 ) {
    std::cerr << "Error: tierFlag must be 0, 1, or 2\n";
    return false;
  }
  if ( encoderParams.tierFlag_ == 2 && encoderParams.levelIdc_ != 0 ) {
    std::cerr << "Error: tierFlag=2 requires levelIdc=0\n";
    return false;
  }
  if ( encoderParams.levelIdc_ > std::numeric_limits<uint8_t>::max() ) {
    std::cerr << "Error: levelIdc must fit in the 8-bit PTL field\n";
    return false;
  }

  // report the current configuration (only in the absence of errors so
  // that errors/warnings are more obvious and in the same place).
  if ( err.is_errored ) { return false; }

  encoderParams.print();
  adaptationParams.print();

  return true;
}
