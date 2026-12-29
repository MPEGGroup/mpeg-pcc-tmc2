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

#include "PCCGSHlsBuilder.h"
#include "PCCGSEncoderConstant.h"
#include "PCCGSPackedMap.h"
#include "PCCGSConformance.h"
#include "CameraModelInfo.h"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <tuple>

using namespace pcc;

namespace {
constexpr size_t ATLAS_COUNT                = 1;
constexpr size_t ATLAS_INDEX                = 0;
constexpr size_t MAP_COUNT_MINUS1           = 0;
constexpr size_t PROFILE_TOOLSET_IDC        = 2;
constexpr size_t PROFILE_RECONSTRUCTION_IDC = 3;

bool getProfileString( const std::string &configFile, std::string &profile ) {
  auto stream = std::ifstream{ configFile };
  if ( !stream ) { return false; }
  auto line = std::string{};
  while ( std::getline( stream, line ) ) {
    auto substream = std::istringstream{ line.substr( 0, line.find( '#' ) ) };
    auto name      = std::string{};
    auto separator = std::string{};
    auto value     = std::string{};
    if ( substream >> name >> separator >> value &&
         ( ( name == "Profile" && separator == ":" ) || ( name == "ProfileIDC" && separator == "=" ) ) ) {
      profile = value;
      return true;
    }
  }
  return false;
}

bool detectCodecGroupIdc( const PCCGSEncoderParameters &params, uint8_t &profileCodecGroupIdc ) {
  if ( PCCGSConformance::deriveProfileCodecGroupIdc( params.videoCodecId_, {}, profileCodecGroupIdc ) ) { return true; }
  auto configFiles = std::vector<std::string>{};
  if ( !params.packGeometry_ || params.automaticPackedMaps_ ) {
    configFiles.push_back( params.geometryVideoEncoderConfig_ );
  }
  if ( !params.packAttributes_ ) { configFiles.push_back( params.attributeVideoEncoderConfig_ ); }
  if ( params.packGeometry_ || params.packAttributes_ ) { configFiles.push_back( params.packedVideoEncoderConfig_ ); }
  auto profiles = std::vector<std::string>{};
  for ( const auto &configFile : configFiles ) {
    std::string profile;
    if ( !getProfileString( configFile, profile ) ) { return false; }
    profiles.push_back( profile );
  }
  return PCCGSConformance::deriveProfileCodecGroupIdc( params.videoCodecId_, profiles, profileCodecGroupIdc );
}
}  // namespace

void PCCGSHlsBuilder::initialize( PCCHighLevelSyntax            &hls,
                                  PCCBitstreamStat              &bitstreamStat,
                                  const PCCGSEncoderParameters  &params,
                                  const PCCAdaptationParameters &adaptationParams ) {
  hls.setBitstreamStat( bitstreamStat );
  hls.setActiveVpsId( vpsParameterSetId_ );
  initializeV3CHls( hls, params, adaptationParams );
  initializeAtlasHls( hls, params, adaptationParams );
  initialized_ = true;
}

void PCCGSHlsBuilder::initializeV3CHls( PCCHighLevelSyntax            &hls,
                                        const PCCGSEncoderParameters  &params,
                                        const PCCAdaptationParameters &adaptationParams ) {
  hls.addV3CParameterSet();
  auto &vps = hls.getVpsList().back();
  vps.setV3CParameterSetId( vpsParameterSetId_ );
  vps.setAtlasCountMinus1( ATLAS_COUNT - 1 );
  vps.allocateAtlas();

  vps.setMapCountMinus1( ATLAS_INDEX, MAP_COUNT_MINUS1 );
  vps.setMultipleMapStreamsPresentFlag( ATLAS_INDEX, false );
  vps.setAuxiliaryVideoPresentFlag( ATLAS_INDEX, false );
  vps.setOccupancyVideoPresentFlag( ATLAS_INDEX, false );
  vps.setGeometryVideoPresentFlag( ATLAS_INDEX, true );
  vps.setAttributeVideoPresentFlag( ATLAS_INDEX, true );

  for ( size_t i = 0; i < MAP_COUNT_MINUS1 + 1; i++ ) {
    if ( i == 0 ) {
      vps.setMapAbsoluteCodingEnableFlag( ATLAS_INDEX, i, true );
      vps.setMapPredictorIndexDiff( ATLAS_INDEX, i, false );
    } else {
      vps.setMapAbsoluteCodingEnableFlag( ATLAS_INDEX, i, false );
      vps.setMapPredictorIndexDiff( ATLAS_INDEX, i, false );
    }
  }

  // V3C profile/tier/level related parameters
  auto   &ptl                  = vps.getProfileTierLevel();
  uint8_t profileCodecGroupIdc = 0;
  if ( !detectCodecGroupIdc( params, profileCodecGroupIdc ) ) {
    throw std::runtime_error(
        "Cannot determine a supported profile_codec_group_idc from the selected video codec "
        "and encoder profile configuration." );
  }
  if ( params.levelIdc_ > std::numeric_limits<uint8_t>::max() ) {
    throw std::runtime_error( "The requested GS level_idc is not defined by FDIS D20." );
  }
  const uint8_t initialLevelIdc = params.levelIdc_ == 0 ? 30 : static_cast<uint8_t>( params.levelIdc_ );
  if ( !PCCGSConformance::isSupportedLevelIdc( initialLevelIdc ) ) {
    throw std::runtime_error( "The requested GS level_idc is not defined by FDIS D20." );
  }
  ptl.setTierFlag( params.tierFlag_ == 1 );
  ptl.setProfileCodecGroupIdc( profileCodecGroupIdc );
  ptl.setProfileToolsetIdc( PROFILE_TOOLSET_IDC );
  ptl.setProfileReconstructionIdc( PROFILE_RECONSTRUCTION_IDC );
  ptl.setPriorityOrderEnableFlag( params.ptlPriorityOrderEnableFlag_ );
  ptl.setLevelIdc( initialLevelIdc );
  ptl.setToolConstraintsPresentFlag( false );

  // geometry information
  auto &gi = vps.getGeometryInformation( ATLAS_INDEX );
  gi.setGeometry3dCoordinatesBitdepthMinus1( params.geometryBitDepth3D_ - 1 );
  gi.setGeometry2dBitdepthMinus1( uint8_t( params.geometryBitDepth2D_ - 1 ) );
  gi.setGeometryMSBAlignFlag( false );
  gi.setGeometryCodecId( 0 );

  // Attribute information
  auto                        &ai = vps.getAttributeInformation( ATLAS_INDEX );
  std::vector<AttributeTypeId> attributeTypeIds;
  if ( params.attributeOrder_.empty() ) {
    attributeTypeIds = { ATTR_TRANSPARENCY, ATTR_SPHERICAL_HARMONICS, ATTR_SCALE, ATTR_ROTATION };
  } else {
    for ( int id : params.attributeOrder_ ) { attributeTypeIds.push_back( static_cast<AttributeTypeId>( id ) ); }
  }

  ai.setAttributeCount( 4 );
  ai.allocate();
  for ( size_t i = 0; i < ai.getAttributeCount(); i++ ) {
    ai.setAttributeTypeId( i, attributeTypeIds[i] );
    if ( attributeTypeIds[i] == ATTR_TEXTURE ) {
      ai.setAttributeDimensionMinus1( i, 2 );
    } else if ( attributeTypeIds[i] == ATTR_TRANSPARENCY ) {
      ai.setAttributeDimensionMinus1( i, 0 );
    } else if ( attributeTypeIds[i] == ATTR_SPHERICAL_HARMONICS ) {
      if ( adaptationParams.gsdTransform2dPresentFlag_ && adaptationParams.enableShDimensionReduction_ &&
           params.enableShDimensionReductionSkipNonretained_ ) {
        // Skip-nonretained packing: pack ceil(K/3) partitions of the retained components.
        int K = adaptationParams.shTotalRetainedComponents_;
        if ( K < 1 ) K = 1;
        const int shComponents = static_cast<int>( adaptationParams.shCoefficientCount_ ) * 3;
        if ( K > shComponents ) K = shComponents;
        const int numPartitions = ( K + 2 ) / 3;  // ceil( K / 3 )
        ai.setAttributeDimensionMinus1( i, K - 1 );
        ai.setAttributeDimensionPartitionsMinus1( i, numPartitions - 1 );
        for ( int j = 0; j < numPartitions; j++ ) { ai.setAttributePartitionChannelsMinus1( i, j, 2 ); }
      } else {
        int shCoeffCount = static_cast<int>( adaptationParams.shCoefficientCount_ );
        if ( shCoeffCount < 1 ) shCoeffCount = kMaxShCoefficientCount;
        ai.setAttributeDimensionMinus1( i, shCoeffCount * 3 - 1 );
        ai.setAttributeDimensionPartitionsMinus1( i, shCoeffCount - 1 );
        for ( int j = 0; j < shCoeffCount; j++ ) { ai.setAttributePartitionChannelsMinus1( i, j, 2 ); }
      }
    } else if ( attributeTypeIds[i] == ATTR_SCALE ) {
      ai.setAttributeDimensionMinus1( i, 2 );
      ai.setAttributeDimensionPartitionsMinus1( i, 0 );
      ai.setAttributePartitionChannelsMinus1( i, 0, 2 );
    } else if ( attributeTypeIds[i] == ATTR_ROTATION ) {
      if ( adaptationParams.rotQuaternionRepresentationType_ ) {
        // 4-component full quaternion (w, x, y, z): partition 0 = xyz, partition 1 = w
        ai.setAttributeDimensionMinus1( i, 3 );
        ai.setAttributeDimensionPartitionsMinus1( i, 1 );
        ai.setAttributePartitionChannelsMinus1( i, 0, 2 );
        ai.setAttributePartitionChannelsMinus1( i, 1, 0 );
      } else {
        // 3-component tangent-space (x/w, y/w, z/w): single partition
        ai.setAttributeDimensionMinus1( i, 2 );
        ai.setAttributeDimensionPartitionsMinus1( i, 0 );
        ai.setAttributePartitionChannelsMinus1( i, 0, 2 );
      }
    }

    ai.setAttribute2dBitdepthMinus1( i, params.attributeBitDepth2D_ - 1 );
    ai.setAttributeMapAbsoluteCodingPersistenceFlag( i, false );
    ai.setAttributeMSBAlignFlag( i, false );
    ai.setAttributeCodecId( i, 0 );
  }
}

void PCCGSHlsBuilder::initializeAtlasHls( PCCHighLevelSyntax            &hls,
                                          const PCCGSEncoderParameters  &params,
                                          const PCCAdaptationParameters &adaptationParams ) {
  hls.allocateAtlasHLS( ATLAS_COUNT );
  hls.setAtlasIndex( 0 );
  hls.getAtlasHighLevelSyntax().setMaxNumRefAtlasFrame( 1 );

  initializeAtlasAspsHls( hls, params );
  initializeAtlasAfpsHls( hls, params );
  initializeAtlasAapsHls( hls, params, adaptationParams );
}

void PCCGSHlsBuilder::initializeAtlasAspsHls( PCCHighLevelSyntax &hls, const PCCGSEncoderParameters &params ) {
  auto &asps = hls.addAtlasSequenceParameterSet( aspsParameterSetId_ );
  hls.getAtlasHighLevelSyntax( ATLAS_INDEX ).setActiveASPS( aspsParameterSetId_ );
  asps.setLog2PatchPackingBlockSize( std::log2( params.occupancyResolution_ ) );
  asps.setLog2MaxAtlasFrameOrderCntLsbMinus4( 6 );
  asps.setMaxDecAtlasFrameBufferingMinus1( 0 );
  asps.setNumRefAtlasFrameListsInAsps( 1 );
  asps.addRefListStruct();
  asps.setMapCountMinus1( 0 );
  asps.setLongTermRefAtlasFramesFlag( false );
  asps.setUseEightOrientationsFlag( false );
  asps.setExtendedProjectionEnabledFlag( false );
  asps.setMaxNumberProjectionsMinus1( 5 );
  asps.setNormalAxisLimitsQuantizationEnabledFlag( false );
  asps.setNormalAxisMaxDeltaValueEnabledFlag( false );
  asps.setPixelDeinterleavingFlag( false );
  if ( asps.getPixelDeinterleavingFlag() ) {
    asps.allocatePixelDeinterleavingMapFlag();
    for ( size_t i = 0; i <= asps.getMapCountMinus1(); i++ ) asps.setPixelDeinterleavingMapFlag( i, false );
  }
  asps.setPatchPrecedenceOrderFlag( false );
  asps.setPatchSizeQuantizerPresentFlag( false );
  asps.setEomPatchEnabledFlag( false );
  asps.setPLREnabledFlag( false );
  asps.setVuiParametersPresentFlag( params.aspsVuiParametersPresentFlag_ );
  if ( params.aspsVuiParametersPresentFlag_ ) {
    auto &vp = asps.getVuiParameters();
    vp.setTimingInfoPresentFlag( params.vuiTimingInfoPresentFlag_ );
    if ( params.vuiTimingInfoPresentFlag_ ) {
      vp.setNumUnitsInTick( params.vuiNumUnitsInTick_ );
      vp.setTimeScale( params.vuiTimeScale_ );
      vp.setPocProportionalToTimingFlag( params.vuiPocProportionalToTimingFlag_ );
      if ( params.vuiPocProportionalToTimingFlag_ ) {
        vp.setNumTicksPocDiffOneMinus1( params.vuiNumTicksPocDiffOneMinus1_ );
      }
      vp.setHrdParametersPresentFlag( params.vuiHrdParametersPresentFlag_ );
    }
    vp.setUnitInMetresFlag( params.vuiUnitInMetresFlag_ );
    vp.setDisplayBoxInfoPresentFlag( params.vuiDisplayBoxInfoPresentFlag_ );
    if ( params.vuiDisplayBoxInfoPresentFlag_ ) {
      vp.setDisplayBoxOrigin( 0, params.vuiDisplayBoxOriginX_ );
      vp.setDisplayBoxOrigin( 1, params.vuiDisplayBoxOriginY_ );
      vp.setDisplayBoxOrigin( 2, params.vuiDisplayBoxOriginZ_ );
      vp.setDisplayBoxSize( 0, params.vuiDisplayBoxSizeX_ );
      vp.setDisplayBoxSize( 1, params.vuiDisplayBoxSizeY_ );
      vp.setDisplayBoxSize( 2, params.vuiDisplayBoxSizeZ_ );
    }
    vp.setAnchorPointPresentFlag( params.vuiAnchorPointPresentFlag_ );
    if ( params.vuiAnchorPointPresentFlag_ ) {
      vp.setAnchorPoint( 0, params.vuiAnchorPointX_ );
      vp.setAnchorPoint( 1, params.vuiAnchorPointY_ );
      vp.setAnchorPoint( 2, params.vuiAnchorPointZ_ );
    }
  }
  asps.setExtensionFlag( true );
  asps.setVpccExtensionFlag( true );
  asps.setExtension7Bits( 0 );
  asps.setAuxiliaryVideoEnabledFlag( 0 );
  asps.setRawPatchEnabledFlag( 1 );
  if ( asps.getVpccExtensionFlag() ) {
    auto &ext = asps.getAspsVpccExtension();
    ext.setRemoveDuplicatePointEnableFlag( false );
    if ( asps.getPixelDeinterleavingFlag() || asps.getPLREnabledFlag() ) { ext.setSurfaceThicknessMinus1( 0 ); }
  }
  asps.setEomFixBitCountMinus1( 0 );
  asps.setGeometry2dBitdepthMinus1( uint8_t( params.geometryBitDepth2D_ - 1 ) );
  asps.setGeometry3dBitdepthMinus1( params.geometryBitDepth3D_ - 1 );
}

void PCCGSHlsBuilder::initializeAtlasAfpsHls( PCCHighLevelSyntax &hls, const PCCGSEncoderParameters &params ) {
  auto &afps = hls.addAtlasFrameParameterSet( afpsParameterSetId_ );
  hls.getAtlasHighLevelSyntax( ATLAS_INDEX ).setActiveAFPS( afpsParameterSetId_ );
  auto &asps = hls.getAtlasSequenceParameterSet( aspsParameterSetId_ );
  afps.setAtlasSequenceParameterSetId( asps.getAtlasSequenceParameterSetId() );
  afps.setNumRefIdxDefaultActiveMinus1( 0 );
  afps.setAdditionalLtAfocLsbLen( asps.getLongTermRefAtlasFramesFlag() ? 4 : 0 );
  afps.setRaw3dOffsetBitCountExplicitModeFlag( params.raw3dOffsetBitCountExplicitModeFlag_ );
  afps.setExtensionFlag( false );
  afps.setExtension8Bits( 0 );
  AtlasFrameTileInformationRbsp afti;
  afti.setSingleTileInAtlasFrameFlag( true );
  afps.setAtlasFrameTileInformationRbsp( afti );
}

void PCCGSHlsBuilder::initializeAtlasAapsHls( PCCHighLevelSyntax            &hls,
                                              const PCCGSEncoderParameters  &params,
                                              const PCCAdaptationParameters &adaptationParams ) {
  auto &aaps = hls.addAtlasAdaptationParameterSet( aapsParameterSetId_ );
  hls.getAtlasHighLevelSyntax( ATLAS_INDEX ).setActiveAAPS( aapsParameterSetId_ );
  aaps.setExtensionFlag( true );
  aaps.setVpccExtensionFlag( false );
  aaps.setVpccGsExtensionFlag( true );
  aaps.setExtension6Bits( 0 );

  auto &ext = aaps.getAapsVpccGsExtension();
  ext.setDequantizationPresentFlag( true );
  ext.setShPropertyPresentFlag( true );
  auto &dequant = ext.getGsDequantization();
  if ( adaptationParams.shCoefficientCount_ > kMaxShCoefficientCount ) {
    throw std::invalid_argument( "RecGS supports at most 16 spherical harmonics coefficients" );
  }
  size_t remainingCoefficients = adaptationParams.shCoefficientCount_;
  size_t bandCount             = 0;
  while ( remainingCoefficients > 0 ) {
    const size_t count = std::min( remainingCoefficients, 2 * bandCount + 1 );
    remainingCoefficients -= count;
    ++bandCount;
  }
  dequant.setShNumLvl( bandCount );
  remainingCoefficients = adaptationParams.shCoefficientCount_;
  for ( size_t band = 0; band < bandCount; ++band ) {
    const size_t count = std::min( remainingCoefficients, 2 * band + 1 );
    dequant.setShNumChan( band, 3 * count );
    remainingCoefficients -= count;
  }
  // Position dequantization parameters
  dequant.setDequantizationType( 0 );  // All other values are reserved.
  if ( adaptationParams.enablePositionQuantization_ ) {
    for ( size_t i = 0; i < 3; i++ ) {
      dequant.setMinPosition( i, adaptationParams.computedPositionMin_[i] );
      dequant.setMaxPosition( i, adaptationParams.computedPositionMax_[i] );
    }
  }

  if ( adaptationParams.enableOpacityQuantization_ ) {
    dequant.setOpacityPresentFlag( true );
    dequant.setOpacityMultipleRegionsEnableFlag( adaptationParams.enableOpacityNonUniformQuantization_ );
    dequant.setMinOpacity( adaptationParams.computedOpacityMin_ );
    dequant.setMaxOpacity( adaptationParams.computedOpacityMax_ );
    if ( adaptationParams.enableOpacityNonUniformQuantization_ ) {
      uint32_t M = adaptationParams.opacityNumRegionsMinus1_;
      dequant.setOpacityNumQuantRegionsMinus1( M );
      for ( uint32_t m = 0; m < M; m++ ) {
        dequant.setOpacityQuantRegionTransitionPoint( m, adaptationParams.opacityTransitionPoints_[m] );
        uint32_t curr = adaptationParams.opacityTransitionPoints_[m];
        if ( m == 0 )
          dequant.setOpacityQuantRegionTransitionPointDelta( m, curr );
        else {
          uint32_t prev = adaptationParams.opacityTransitionPoints_[m - 1];
          dequant.setOpacityQuantRegionTransitionPointDelta( m, curr - prev );
        }
      }
      for ( uint32_t m = 0; m < M; m++ ) {
        dequant.setOpacityRegionStepSize( m, adaptationParams.opacityStepSizes_[m] );
      }
    } else {
      dequant.setOpacityNumQuantRegionsMinus1( 0 );
    }
  }

  if ( adaptationParams.enableShQuantization_ && adaptationParams.shCoefficientCount_ != 0 ) {
    dequant.setShPresentFlag( true );
    dequant.setShMultipleRegionsEnableFlag( adaptationParams.enableShNonUniformQuantization_ );

    if ( adaptationParams.enableShNonUniformQuantization_ ) {
      // Compute shSameNumRegionMius1Flag
      bool sameNumQuantRegions = true;
      int  refNumRegions       = adaptationParams.shNumRegionsMinus1_[0];
      for ( size_t idx = 1; idx < adaptationParams.shCoefficientCount_ * 3; idx++ ) {
        if ( adaptationParams.shNumRegionsMinus1_[idx] != refNumRegions ) {
          sameNumQuantRegions = false;
          break;
        }
      }
      dequant.setShSameNumRegionMius1Flag( sameNumQuantRegions );

      // Compute shSameQuantRegionTransitionPointFlag
      bool sameTransitionPoints = true;
      int  tpRefOffset          = 0;
      for ( size_t idx = 1; idx < adaptationParams.shCoefficientCount_ * 3; idx++ ) {
        if ( adaptationParams.shNumRegionsMinus1_[idx] != refNumRegions ) {
          sameTransitionPoints = false;
          break;
        }
        int M        = adaptationParams.shNumRegionsMinus1_[idx];
        int tpOffset = 0;
        for ( size_t k = 0; k < idx; k++ ) { tpOffset += adaptationParams.shNumRegionsMinus1_[k]; }
        for ( int m = 0; m < M; m++ ) {
          if ( adaptationParams.shTransitionPoints_[tpOffset + m] !=
               adaptationParams.shTransitionPoints_[tpRefOffset + m] ) {
            sameTransitionPoints = false;
            break;
          }
        }
        if ( !sameTransitionPoints ) break;
      }
      dequant.setShSameQuantRegionTransitionPointFlag( sameTransitionPoints );

      // Compute shSameRegionStepSizeFlag
      bool sameStepSizes = true;
      int  ssRefOffset   = 0;
      for ( size_t idx = 1; idx < adaptationParams.shCoefficientCount_ * 3; idx++ ) {
        if ( adaptationParams.shNumRegionsMinus1_[idx] != refNumRegions ) {
          sameStepSizes = false;
          break;
        }
        int M        = adaptationParams.shNumRegionsMinus1_[idx];
        int ssOffset = 0;
        for ( size_t k = 0; k < idx; k++ ) { ssOffset += adaptationParams.shNumRegionsMinus1_[k] + 1; }
        for ( int m = 0; m < M; m++ ) {
          if ( adaptationParams.shStepSizes_[ssOffset + m] != adaptationParams.shStepSizes_[ssRefOffset + m] ) {
            sameStepSizes = false;
            break;
          }
        }
        if ( !sameStepSizes ) break;
      }
      dequant.setShSameRegionStepSizeFlag( sameStepSizes );
    }

    bool   sameMinMax = true;
    double minVal     = adaptationParams.computedShMin_[0][0];
    double maxVal     = adaptationParams.computedShMax_[0][0];
    for ( size_t i = 0; i < adaptationParams.shCoefficientCount_; i++ ) {
      for ( size_t j = 0; j < 3; j++ ) {
        if ( ( adaptationParams.computedShMin_[i][j] != minVal ) ||
             ( adaptationParams.computedShMax_[i][j] != maxVal ) ) {
          sameMinMax = false;
          break;
        }
      }
      if ( !sameMinMax ) break;
    }
    dequant.setShSameMinMaxFlag( sameMinMax );
    int    tpOffset  = 0;
    int    ssOffset  = 0;
    size_t component = 0;
    for ( size_t i = 0; i < bandCount; i++ ) {
      for ( size_t j = 0; j < dequant.getShNumChan( i ); j++, component++ ) {
        dequant.setMinSh( i, j, adaptationParams.computedShMin_[component / 3][component % 3] );
        dequant.setMaxSh( i, j, adaptationParams.computedShMax_[component / 3][component % 3] );

        if ( adaptationParams.enableShNonUniformQuantization_ ) {
          int idx = component;
          int M   = adaptationParams.shNumRegionsMinus1_[idx];
          dequant.setNumQuantRegionsMinus1( i, j, M );
          for ( int m = 0; m < M; m++ ) {
            dequant.setQuantRegionTransitionPoint( i, j, m, adaptationParams.shTransitionPoints_[tpOffset + m] );
            uint32_t curr = adaptationParams.shTransitionPoints_[tpOffset + m];
            if ( m == 0 ) {
              dequant.setQuantRegionTransitionPointDelta( i, j, m, curr );
            } else {
              uint32_t prev = adaptationParams.shTransitionPoints_[tpOffset + m - 1];
              dequant.setQuantRegionTransitionPointDelta( i, j, m, curr - prev );
            }
          }
          for ( int m = 0; m < M; m++ ) {
            dequant.setRegionStepSize( i, j, m, adaptationParams.shStepSizes_[ssOffset + m] );
          }
          tpOffset += M;
          ssOffset += M + 1;
        }
      }
    }
  }

  if ( adaptationParams.gsdTransform2dPresentFlag_ ) {
    uint32_t numShComps = 0;
    for ( uint32_t i = 0; i < dequant.getShNumLvl(); ++i ) { numShComps += dequant.getShNumChan( i ); }
    if ( numShComps / 3 == 0 ) {
      throw std::invalid_argument(
          "gsdTransform2dPresentFlag requires a nonzero signaled SH coefficient count; "
          "disable the SH transform or provide SH coefficients with SH quantization enabled" );
    }
  }

  if ( adaptationParams.enableScaleQuantization_ ) {
    dequant.setScalePresentFlag( true );
    dequant.setScaleMultipleRegionsEnableFlag( adaptationParams.enableScaleNonUniformQuantization_ );
    bool   scaleSameMinMax = true;
    double minVal          = adaptationParams.computedScaleMin_[0];
    double maxVal          = adaptationParams.computedScaleMax_[0];
    for ( size_t i = 0; i < 3; i++ ) {
      if ( adaptationParams.computedScaleMin_[i] != minVal || adaptationParams.computedScaleMax_[i] != maxVal ) {
        scaleSameMinMax = false;
        break;
      }
    }
    dequant.setScaleSameMinMaxFlag( scaleSameMinMax );

    for ( size_t i = 0; i < 3; i++ ) {
      dequant.setMinScale( i, adaptationParams.computedScaleMin_[i] );
      dequant.setMaxScale( i, adaptationParams.computedScaleMax_[i] );
    }
    if ( adaptationParams.enableScaleNonUniformQuantization_ ) {
      bool sameScaleNumQuantRegionsMinus1 = true;
      for ( int i = 1; i < 3; i++ ) {
        if ( adaptationParams.scaleNumRegionsMinus1_[i] != adaptationParams.scaleNumRegionsMinus1_[0] ) {
          sameScaleNumQuantRegionsMinus1 = false;
          break;
        }
      }
      dequant.setScaleSameNumQuantRegionMinus1_( sameScaleNumQuantRegionsMinus1 );

      if ( sameScaleNumQuantRegionsMinus1 ) {
        int  M                                   = adaptationParams.scaleNumRegionsMinus1_[0];
        bool sameScaleQuantRegionTransitionPoint = true;
        for ( int i = 1; i < 3 && sameScaleQuantRegionTransitionPoint; i++ ) {
          for ( int j = 0; j < M; j++ ) {
            if ( adaptationParams.scaleTransitionPoints_[i * M + j] != adaptationParams.scaleTransitionPoints_[j] ) {
              sameScaleQuantRegionTransitionPoint = false;
              break;
            }
          }
        }
        dequant.setScaleSameQuantRegionTransitionPoint_( sameScaleQuantRegionTransitionPoint );

        bool sameScaleRegionStepSize = true;
        for ( int i = 1; i < 3 && sameScaleRegionStepSize; i++ ) {
          for ( int j = 0; j < M; j++ ) {
            if ( adaptationParams.scaleStepSizes_[i * ( M + 1 ) + j] != adaptationParams.scaleStepSizes_[j] ) {
              sameScaleRegionStepSize = false;
              break;
            }
          }
        }
        dequant.setScaleSameRegionStepSize_( sameScaleRegionStepSize );
      } else {
        dequant.setScaleSameQuantRegionTransitionPoint_( false );
        dequant.setScaleSameRegionStepSize_( false );
      }

      for ( int i = 0; i < 3; i++ ) {
        int M = adaptationParams.scaleNumRegionsMinus1_[i];
        dequant.setScaleNumQuantRegionsMinus1( i, M );
        for ( int j = 0; j < M; j++ ) {
          dequant.setScaleQuantRegionTransitionPoint( i, j, adaptationParams.scaleTransitionPoints_[i * M + j] );
          uint32_t curr = adaptationParams.scaleTransitionPoints_[i * M + j];

          if ( j == 0 ) {
            dequant.setScaleQuantRegionTransitionPointDelta( i, j, curr );
          } else {
            uint32_t prev = adaptationParams.scaleTransitionPoints_[i * M + j - 1];
            dequant.setScaleQuantRegionTransitionPointDelta( i, j, curr - prev );
          }
        }
        for ( int j = 0; j < M; j++ ) {
          dequant.setScaleRegionStepSize( i, j, adaptationParams.scaleStepSizes_[i * ( M + 1 ) + j] );
        }
      }
    } else {
      dequant.setScaleSameNumQuantRegionMinus1_( false );
      dequant.setScaleSameQuantRegionTransitionPoint_( false );
      dequant.setScaleSameRegionStepSize_( false );
      for ( int i = 0; i < 3; i++ ) { dequant.setScaleNumQuantRegionsMinus1( i, 0 ); }
    }
  }

  if ( adaptationParams.enableRotationQuantization_ ) {
    dequant.setRotationPresentFlag( true );
    dequant.setRotQuaternionRepresentationTypeFlag( adaptationParams.rotQuaternionRepresentationType_ );
    int    rotDim        = adaptationParams.rotQuaternionRepresentationType_ ? 4 : 3;
    bool   rotSameMinMax = true;
    double minVal        = adaptationParams.computedRotationMin_[0];
    double maxVal        = adaptationParams.computedRotationMax_[0];
    for ( int i = 0; i < rotDim; i++ ) {
      if ( adaptationParams.computedRotationMin_[i] != minVal || adaptationParams.computedRotationMax_[i] != maxVal ) {
        rotSameMinMax = false;
        break;
      }
    }
    dequant.setRotSameMinMaxFlag( rotSameMinMax );
    for ( int i = 0; i < rotDim; i++ ) {
      const size_t index = adaptationParams.rotationRangeIndex( i );
      dequant.setMinRotation( i, adaptationParams.computedRotationMin_[index] );
      dequant.setMaxRotation( i, adaptationParams.computedRotationMax_[index] );
    }
  }
  ext.setAdaptiveQuantizationEnableFlag( adaptationParams.enableAdaptiveShQuantization_ );

  auto &shProp = ext.getGsShProperty();
  shProp.setShExplicitMappingFlag( adaptationParams.shCoefficientCount_ != 0 &&
                                   adaptationParams.shExplicitMappingFlag_ );
  if ( shProp.getShExplicitMappingFlag() ) {
    int tableSize;
    if ( adaptationParams.enableShDimensionReduction_ ) {
      int totalRetained = adaptationParams.shTotalRetainedComponents_;
      if ( totalRetained < 1 ) totalRetained = 1;
      const int shComponents = static_cast<int>( adaptationParams.shCoefficientCount_ ) * 3;
      if ( totalRetained > shComponents ) totalRetained = shComponents;
      shProp.setTotalCodedComponentsMinus1( totalRetained - 1 );
      tableSize = totalRetained;
    } else {
      int totalCoded = static_cast<int>( adaptationParams.shCoefficientCount_ ) * 3;
      if ( totalCoded < 1 ) totalCoded = 1;
      shProp.setTotalCodedComponentsMinus1( totalCoded - 1 );
      tableSize = totalCoded;
    }
    shProp.resizeShMappingTable( tableSize );
    for ( int m = 0; m < tableSize; ++m ) { shProp.setShMappingTable( m, adaptationParams.shMappingTable_[m] ); }
  }

  if ( adaptationParams.gsdTransform2dPresentFlag_ ) {
    ext.setTransform2DPresentFlag( true );
    auto &tr2d = ext.getGs2DTransform();
    tr2d.setTrRowNumGroups( adaptationParams.shTrGrpRow_.size() );
    tr2d.setDimensionReductionEnableFlag( adaptationParams.enableShDimensionReduction_ );
    int ki = 0;
    for ( size_t i = 0; i < adaptationParams.shTrGrpRow_.size(); ++i ) {
      if ( adaptationParams.shTrGrpRow_[i].empty() ||
           adaptationParams.shTrGrpRow_[i].size() > kMaxGsShTransformGroupSize ) {
        throw std::invalid_argument( "V-PCC GS SH transform groups must contain 1 to 3 coefficients" );
      }
      tr2d.setRowTrSizeMinus1( i, adaptationParams.shTrGrpRow_[i].size() - 1 );
      for ( size_t j = 0; j < adaptationParams.shTrGrpRow_[i].size(); ++j ) {
        tr2d.setTrRowGroupIdx( i, j, adaptationParams.shTrGrpRow_[i][j] );
      }
      tr2d.setKltFlag( i, adaptationParams.shKltFlag_[i] );
      if ( adaptationParams.shKltFlag_[i] == 1 ) {
        const auto &klt     = adaptationParams.shKltParams_[ki++];
        int         size    = adaptationParams.shTrGrpRow_[i].size();
        int         full    = 3 * size;
        int         kltSize = full;
        if ( adaptationParams.enableShDimensionReduction_ && i < adaptationParams.shNumRetainComponents_.size() ) {
          // Per-group retain count for all mapping modes (F6), clamped to [1, full].
          int retain = adaptationParams.shNumRetainComponents_[i];
          if ( retain < 1 ) retain = 1;
          if ( retain > full ) retain = full;
          tr2d.setNumOfRetainComponentsMinus1( i, retain - 1 );
          kltSize = retain;
        }
        // Write compact kltSize x FullSize KLT matrix and full-size mean/stdDev.
        for ( int m = 0; m < kltSize; m++ ) {
          for ( int n = 0; n < full; n++ ) { tr2d.setKltCoeff( i, m, n, klt.eigvec[m][n] ); }
        }
        for ( int m = 0; m < full; m++ ) {
          tr2d.setKltStdDev( i, m, klt.sigma[m] );
          tr2d.setKltMean( i, m, klt.mean[m] );
        }
        if ( adaptationParams.enableShDimensionReduction_ && adaptationParams.shExplicitMappingFlag_ == 0 &&
             i < adaptationParams.shNumRetainComponents_.size() ) {
          int fullSize = adaptationParams.shTrGrpRow_[i].size() * 3;
          int retain   = adaptationParams.shNumRetainComponents_[i];
          int minus1   = ( retain > 0 && retain <= fullSize ) ? ( retain - 1 ) : ( fullSize - 1 );
          tr2d.setNumOfRetainComponentsMinus1( i, minus1 );
        }
      } else {
        tr2d.setTrRowType( i, adaptationParams.shTrTypeRow_[i] );
      }
    }
    for ( size_t i = 0; i < kMaxShCoefficientCount; ++i ) { tr2d.setTrColType( i, adaptationParams.shTrTypeCol_[i] ); }
  }

  if ( adaptationParams.enableScalePowerTransform_ ) {
    ext.setScaleTransformPresentFlag( true );
    auto &gsst      = ext.getGsScaleTransform();
    bool  samePower = ( adaptationParams.computedScalePower_[0] == adaptationParams.computedScalePower_[1] &&
                        adaptationParams.computedScalePower_[1] == adaptationParams.computedScalePower_[2] );
    bool  sameScaling =
        ( adaptationParams.computedScaleScalingFactor_[0] == adaptationParams.computedScaleScalingFactor_[1] &&
          adaptationParams.computedScaleScalingFactor_[1] == adaptationParams.computedScaleScalingFactor_[2] );
    gsst.setSamePowerTransformFlag( samePower );
    gsst.setSameScalingFlag( sameScaling );
    for ( int i = 0; i < 3; i++ ) {
      gsst.setScalePower( i, static_cast<float>( adaptationParams.computedScalePower_[i] ) );
      gsst.setScaleScaling( i, static_cast<float>( adaptationParams.computedScaleScalingFactor_[i] ) );
    }
  }

  ext.setGeometryPredictionPresentFlag( true );
  if ( ext.getGeometryPredictionPresentFlag() ) {
    auto &geometryPrediction = ext.getGsGeometryPrediction();
    geometryPrediction.setGeometryPredictionEnableFlag( adaptationParams.enableGeometryPrediction_ );
    if ( adaptationParams.enableGeometryPrediction_ ) {
      if ( adaptationParams.geometryPredictionSegmentVal_ == 0 ||
           adaptationParams.geometryPredictionSegmentVal_ > std::numeric_limits<uint32_t>::max() ) {
        throw std::invalid_argument( "geometryPredictionSegmentVal must be between 1 and 4294967295" );
      }
      geometryPrediction.setGeometryPredictionSegmentVal(
          static_cast<uint32_t>( adaptationParams.geometryPredictionSegmentVal_ - 1 ) );
    } else {
      geometryPrediction.setGeometryPredictionSegmentVal( 0 );
    }
  }

  ext.setRawPatchDataArrangementMethod( adaptationParams.rawPatchDataArrangementMethod_ );
  ext.setLinearOpacityFlag( adaptationParams.encodeLinearOpacity_ );

  // The prediction syntax carries one entry per SH component, so it is only signalled when there are entries.
  ext.setPredEnableFlag( adaptationParams.shPredictionEnabled_ && !adaptationParams.shPredictionEntries_.empty() );
  if ( adaptationParams.shPredictionEnabled_ && !adaptationParams.shPredictionEntries_.empty() ) {
    auto &pred = ext.getGsPrediction();
    pred.setShNumComponents( adaptationParams.shPredictionEntries_.size() );
    for ( size_t i = 0; i < adaptationParams.shPredictionEntries_.size(); i++ ) {
      const auto &entry = adaptationParams.shPredictionEntries_[i];
      pred.setUsePredictionFlag( i, entry.usePrediction );
      if ( entry.usePrediction ) {
        pred.setNumPredSrcMinus1( i, entry.numPredSrcMinus1 );
        for ( size_t j = 0; j <= entry.numPredSrcMinus1; j++ ) {
          pred.setPredSrcIdx( i, j, entry.predSrcIdx[j] );
          pred.setPredCoeff( i, j, static_cast<float>( entry.predCoeff[j] ) );
        }
      }
    }
  }
  return;
}

void PCCGSHlsBuilder::replaceVpsHls( PCCHighLevelSyntax            &hls,
                                     const PCCGSEncoderParameters  &params,
                                     const PCCAdaptationParameters &adaptationParams ) {
  hls.getVpsList().clear();
  vpsParameterSetId_ = ( vpsParameterSetId_ + 1 ) % 16;
  hls.setActiveVpsId( vpsParameterSetId_ );
  initializeV3CHls( hls, params, adaptationParams );
}

void PCCGSHlsBuilder::replaceAtlasAspsHls( PCCHighLevelSyntax &hls, const PCCGSEncoderParameters &params ) {
  hls.getAtlasSequenceParameterSetList().clear();
  aspsParameterSetId_ = ( aspsParameterSetId_ + 1 ) % 64;
  initializeAtlasAspsHls( hls, params );
}

void PCCGSHlsBuilder::replaceAtlasAfpsHls( PCCHighLevelSyntax &hls, const PCCGSEncoderParameters &params ) {
  hls.getAtlasFrameParameterSetList().clear();
  afpsParameterSetId_ = ( afpsParameterSetId_ + 1 ) % 64;
  initializeAtlasAfpsHls( hls, params );
}

void PCCGSHlsBuilder::replaceAtlasAapsHls( PCCHighLevelSyntax            &hls,
                                           const PCCGSEncoderParameters  &params,
                                           const PCCAdaptationParameters &adaptationParams ) {
  hls.getAtlasAdaptationParameterSetList().clear();
  aapsParameterSetId_ = ( aapsParameterSetId_ + 1 ) % 64;
  initializeAtlasAapsHls( hls, params, adaptationParams );
}

void PCCGSHlsBuilder::removeAtlasFrames( PCCHighLevelSyntax &hls ) { hls.getAtlasTileLayerList().clear(); }

void PCCGSHlsBuilder::addAtlasFrame( PCCHighLevelSyntax                     &hls,
                                     std::vector<GSEncoderPatchInformation> &patches,
                                     size_t                                  mapWidth,
                                     size_t                                  mapHeight,
                                     const PCCGSEncoderParameters           &params ) {
  auto &afps = hls.getAtlasFrameParameterSet( afpsParameterSetId_ );
  auto &asps = hls.getAtlasSequenceParameterSet( afps.getAtlasSequenceParameterSetId() );
  atlasTiles_.clear();
  constexpr size_t tileAlignment = 64;

  if ( params.automaticPackedMaps_ && ( params.packGeometry_ || params.packAttributes_ ) ) {
    const size_t maxWidth  = static_cast<size_t>( params.maxPackedMapWidth_ ) / tileAlignment * tileAlignment;
    const size_t maxHeight = static_cast<size_t>( params.maxPackedMapHeight_ ) / tileAlignment * tileAlignment;
    if ( maxWidth == 0 || maxHeight == 0 ) {
      throw std::invalid_argument( "Automatic atlas tiling requires limits of at least 64 samples" );
    }
    if ( mapWidth == 0 || mapHeight == 0 || mapWidth > 65535 || mapHeight > 65535 ) {
      throw std::invalid_argument( "Automatic atlas tiling exceeds the supported atlas dimensions" );
    }

    std::vector<size_t> columnWidths;
    std::vector<size_t> rowHeights;
    for ( size_t left = 0; left < mapWidth; ) {
      const size_t extent = std::min( maxWidth, mapWidth - left );
      columnWidths.push_back( extent );
      left += extent;
    }
    for ( size_t top = 0; top < mapHeight; ) {
      const size_t extent = std::min( maxHeight, mapHeight - top );
      rowHeights.push_back( extent );
      top += extent;
    }
    const bool requiresTiling = columnWidths.size() > 1 || rowHeights.size() > 1;
    if ( requiresTiling && ( mapWidth % tileAlignment != 0 || mapHeight % tileAlignment != 0 ) ) {
      throw std::invalid_argument( "Automatic atlas tiling requires atlas dimensions aligned to 64 samples" );
    }
    if ( requiresTiling ) {
      for ( const auto width : columnWidths ) {
        if ( width < tileAlignment || width % tileAlignment != 0 ) {
          throw std::invalid_argument( "Automatic atlas tiling cannot form valid 64-sample tile columns" );
        }
      }
      for ( const auto height : rowHeights ) {
        if ( height < tileAlignment || height % tileAlignment != 0 ) {
          throw std::invalid_argument( "Automatic atlas tiling cannot form valid 64-sample tile rows" );
        }
      }
    }

    if ( columnWidths.size() * rowHeights.size() > 256 ) {
      throw std::invalid_argument( "Automatic atlas tiling exceeds the 256-tile limit" );
    }
    size_t top = 0;
    for ( size_t row = 0; row < rowHeights.size(); ++row ) {
      size_t left = 0;
      for ( size_t col = 0; col < columnWidths.size(); ++col ) {
        atlasTiles_.push_back( { left, top, columnWidths[col], rowHeights[row], 0, 0 } );
        left += columnWidths[col];
      }
      top += rowHeights[row];
    }

    if ( requiresTiling ) {
      std::cout << "Automatic atlas tiling uses " << atlasTiles_.size()
                << " standard atlas tiles; implicit packing is switched to explicit." << std::endl;
    }
    for ( auto &patchInfo : patches ) {
      const size_t patchLeft = patchInfo.patch.u0_;
      const size_t patchTop  = patchInfo.patch.v0_;
      if ( patchLeft > mapWidth || patchTop > mapHeight || patchInfo.patch.sizeU_ > mapWidth - patchLeft ||
           patchInfo.patch.sizeV_ > mapHeight - patchTop ) {
        throw std::invalid_argument( "A generated patch lies outside the atlas dimensions" );
      }
      const size_t patchRight  = patchLeft + patchInfo.patch.sizeU_;
      const size_t patchBottom = patchTop + patchInfo.patch.sizeV_;
      bool         assigned    = false;
      for ( size_t tileId = 0; tileId < atlasTiles_.size(); ++tileId ) {
        const auto &tile = atlasTiles_[tileId];
        if ( patchLeft >= tile.x && patchTop >= tile.y && patchRight <= tile.x + tile.width &&
             patchBottom <= tile.y + tile.height ) {
          patchInfo.patch.tileIndex_ = tileId;
          assigned                   = true;
          break;
        }
      }
      if ( !assigned ) {
        throw std::invalid_argument( "Automatic atlas tiling cannot preserve a generated patch within one tile" );
      }
      auto &tile      = atlasTiles_[patchInfo.patch.tileIndex_];
      tile.usedWidth  = std::max( tile.usedWidth, patchRight - tile.x );
      tile.usedHeight = std::max( tile.usedHeight, patchBottom - tile.y );
      if ( params.lodSplitRatios_.size() >= 2 && patchInfo.patch.getLodMask() == 0 ) {
        throw std::invalid_argument( "Automatic atlas tiling requires a LoD mask for every patch" );
      }
      tile.lodMasks |= patchInfo.patch.getLodMask();
    }
    for ( auto &tile : atlasTiles_ ) {
      if ( !requiresTiling ) {
        tile.usedWidth  = tile.width;
        tile.usedHeight = tile.height;
      } else if ( tile.usedWidth != 0 && tile.usedHeight != 0 ) {
        tile.usedWidth = std::min( tile.width, ( tile.usedWidth + tileAlignment - 1 ) / tileAlignment * tileAlignment );
        tile.usedHeight =
            std::min( tile.height, ( tile.usedHeight + tileAlignment - 1 ) / tileAlignment * tileAlignment );
      } else {
        tile.usedWidth  = 0;
        tile.usedHeight = 0;
      }
    }

    if ( requiresTiling ) {
      AtlasFrameTileInformationRbsp afti;
      afti.setSingleTileInAtlasFrameFlag( false );
      afti.setUniformPartitionSpacingFlag( false );
      afti.setNumPartitionColumnsMinus1( static_cast<uint32_t>( columnWidths.size() - 1 ) );
      afti.setNumPartitionRowsMinus1( static_cast<uint32_t>( rowHeights.size() - 1 ) );
      for ( size_t col = 0; col + 1 < columnWidths.size(); ++col ) {
        afti.setPartitionColumnWidthMinus1( col, static_cast<uint32_t>( columnWidths[col] / tileAlignment - 1 ) );
      }
      for ( size_t row = 0; row + 1 < rowHeights.size(); ++row ) {
        afti.setPartitionRowHeightMinus1( row, static_cast<uint32_t>( rowHeights[row] / tileAlignment - 1 ) );
      }
      afti.setSinglePartitionPerTileFlag( true );
      afti.setNumTilesInAtlasFrameMinus1( static_cast<uint32_t>( atlasTiles_.size() - 1 ) );
      afps.setAtlasFrameTileInformationRbsp( afti );
    }
  }
  if ( atlasTiles_.empty() ) { atlasTiles_.push_back( { 0, 0, mapWidth, mapHeight, mapWidth, mapHeight } ); }
  for ( auto &patchInfo : patches ) {
    if ( patchInfo.patch.tileIndex_ >= atlasTiles_.size() ) { patchInfo.patch.tileIndex_ = 0; }
  }

  size_t rawShiftBits = asps.getGeometry2dBitdepthMinus1() + 1;
  if ( afps.getRaw3dOffsetBitCountExplicitModeFlag() ) {
    if ( params.raw3dOffsetAxisBitCountMinus1_ > asps.getGeometry3dBitdepthMinus1() ) {
      throw std::invalid_argument( "Raw 3D offset precision exceeds the configured geometry bit depth" );
    }
    rawShiftBits = asps.getGeometry3dBitdepthMinus1() - params.raw3dOffsetAxisBitCountMinus1_;
  } else if ( params.geometryBitDepth3D_ <= params.geometryBitDepth2D_ ) {
    throw std::invalid_argument( "Geometry 3D bit depth must exceed the 2D bit depth for raw patches" );
  }
  if ( rawShiftBits >= std::numeric_limits<size_t>::digits ) {
    throw std::invalid_argument( "Raw 3D offset precision exceeds the implementation range" );
  }
  const size_t rawShift     = size_t{ 1 } << rawShiftBits;
  const size_t rawShiftMask = rawShift - 1;

  for ( size_t tileIndex = 0; tileIndex < atlasTiles_.size(); ++tileIndex ) {
    const auto &tile = atlasTiles_[tileIndex];
    auto       &af   = hls.addAtlasTileLayer( frameIndex_, tileIndex );
    auto       &ath  = af.getHeader();
    ath.setAtlasFrameParameterSetId( afps.getAtlasFrameParameterSetId() );
    ath.setAtlasAdaptationParameterSetId( aapsParameterSetId_ );
    ath.setId( static_cast<int>( tileIndex ) );
    ath.setType( PCCTileType::I_TILE );
    ath.setAtlasOutputFlag( true );
    ath.setAtlasFrmOrderCntLsb( frameIndex_ );
    ath.setPosMinDQuantizer( 0 );
    ath.setPosDeltaMaxDQuantizer( 0 );
    ath.setPatchSizeXinfoQuantizer( 0 );
    ath.setPatchSizeYinfoQuantizer( 0 );
    if ( afps.getRaw3dOffsetBitCountExplicitModeFlag() ) {
      ath.setRaw3dOffsetAxisBitCountMinus1( params.raw3dOffsetAxisBitCountMinus1_ );
    } else {
      ath.setRaw3dOffsetAxisBitCountMinus1( params.geometryBitDepth3D_ - params.geometryBitDepth2D_ - 1 );
    }
    ath.setNumRefIdxActiveOverrideFlag( false );
    ath.setRefAtlasFrameListSpsFlag( true );
    ath.setRefAtlasFrameListIdx( 0 );

    auto &atdu = af.getDataUnit();
    atdu.setTileOrder( static_cast<int>( tileIndex ) );
    for ( auto &patchInfo : patches ) {
      if ( patchInfo.patch.tileIndex_ != tileIndex ) { continue; }
      if ( ( patchInfo.patch.u1_ | patchInfo.patch.v1_ | patchInfo.patch.d1_ ) & rawShiftMask ) {
        throw std::invalid_argument( "Raw patch 3D offset is not aligned to the signalled raw offset precision" );
      }
      const size_t patchIndex = atdu.getPatchInformationData().size();
      auto        &pid        = atdu.addPatchInformationData( 1 );
      pid.setTileOrder( static_cast<int>( tileIndex ) );
      pid.setPatchIndex( patchIndex );
      auto &rpdu = pid.getRawPatchDataUnit();
      rpdu.setPatchIndex( patchIndex );
      rpdu.setFrameIndex( frameIndex_ );
      rpdu.setTileOrder( static_cast<int>( tileIndex ) );
      rpdu.setPatchInAuxiliaryVideoFlag( false );
      rpdu.set2dPosX( patchInfo.patch.u0_ - tile.x );
      rpdu.set2dPosY( patchInfo.patch.v0_ - tile.y );
      rpdu.set2dSizeXMinus1( patchInfo.patch.sizeU_ - 1 );
      rpdu.set2dSizeYMinus1( patchInfo.patch.sizeV_ - 1 );
      rpdu.set3dOffsetU( patchInfo.patch.u1_ / rawShift );
      rpdu.set3dOffsetV( patchInfo.patch.v1_ / rawShift );
      rpdu.set3dOffsetD( patchInfo.patch.d1_ / rawShift );
      rpdu.setRawPointsMinus1( patchInfo.patch.getNumberOfRawPoints() - 1 );
      rpdu.setShBitdepthDelta( patchInfo.patch.shBitdepthDelta_ );
    }
    atdu.addPatchInformationData( 14 );
    if ( tileIndex == 0 && !params.gsColmapFolderPath_.empty() ) {
      createGsCameraModelInfoSei( af, params.gsColmapFolderPath_ );
    }
  }
}

void PCCGSHlsBuilder::updateVps( PCCHighLevelSyntax           &hls,
                                 size_t                        mapWidth,
                                 size_t                        mapHeight,
                                 const PCCGSEncoderParameters &params ) {
  auto &vps = hls.getVpsList().front();
  vps.setFrameWidth( ATLAS_INDEX, mapWidth );
  vps.setFrameHeight( ATLAS_INDEX, mapHeight );

  if ( params.packGeometry_ == 1 ) { vps.setGeometryVideoPresentFlag( ATLAS_INDEX, false ); }
  if ( params.packAttributes_ == 1 ) { vps.setAttributeVideoPresentFlag( ATLAS_INDEX, false ); }

  if ( params.packGeometry_ || params.packAttributes_ ) {
    vps.setExtensionPresentFlag( true );
    vps.setExtensionCount( 1 );
    vps.setExtensionType( 0, VPS_EXT_PACKED_2 );
    auto &ai = vps.getAttributeInformation( ATLAS_INDEX );

    const bool   lodSplitActive = params.lodSplitRatios_.size() >= 2;
    const size_t lodCount       = params.lodSplitRatios_.empty() ? 1 : params.lodSplitRatios_.size();

    if ( lodSplitActive && params.implicitPacking_ && !params.automaticPackedMaps_ ) {
      std::cerr << "The combination of LoD and implicit packing is not supported because in general packed regions do "
                   "not have to be of equal size.\n";
      std::exit( -1 );
    }
    const size_t tileCount = params.automaticPackedMaps_ && !atlasTiles_.empty() ? atlasTiles_.size() : size_t{ 1 };
    const auto   tileHasRegions = [this, &params]( size_t tileId ) {
      return !params.automaticPackedMaps_ || atlasTiles_.empty() || atlasTiles_.at( tileId ).usedWidth != 0;
    };
    // Automatic LoD regions are created only for (tile, LoD) pairs that contain patches.
    const auto tileHasLodRegions = [this, &params, lodSplitActive, &tileHasRegions]( size_t tileId, size_t lodLevel ) {
      if ( !tileHasRegions( tileId ) ) { return false; }
      if ( !lodSplitActive || !params.automaticPackedMaps_ || atlasTiles_.empty() ) { return true; }
      return ( atlasTiles_.at( tileId ).lodMasks & ( 1U << lodLevel ) ) != 0;
    };
    const auto lodTileCount = [tileCount, &tileHasLodRegions]( size_t lodLevel ) {
      size_t count = 0;
      for ( size_t tileId = 0; tileId < tileCount; ++tileId ) {
        count += tileHasLodRegions( tileId, lodLevel ) ? 1 : 0;
      }
      return count;
    };
    auto       packedRegionsPerMap = std::vector<size_t>{};
    size_t     regionCount         = 0;
    const auto countRegion         = [&packedRegionsPerMap, &regionCount, &params]( int    packedMapIndex,
                                                                                    size_t dimensionPartitionsCount ) {
      if ( packedMapIndex < 0 || packedMapIndex >= std::numeric_limits<uint8_t>::max() ) {
        throw std::invalid_argument( "Packed map index must be in the range 0..254" );
      }
      if ( params.automaticPackedMaps_ && dimensionPartitionsCount > 256 - regionCount ) {
        throw std::invalid_argument( "Automatic packing requires at least " +
                                     std::to_string( regionCount + dimensionPartitionsCount ) +
                                     " regions; the atlas limit is 256" );
      }
      regionCount += dimensionPartitionsCount;
      while ( packedMapIndex >= packedRegionsPerMap.size() ) { packedRegionsPerMap.push_back( 0 ); }
      packedRegionsPerMap[packedMapIndex] += dimensionPartitionsCount;
    };

    if ( params.packGeometry_ ) {
      for ( size_t lodLevel = 0; lodLevel < lodCount; ++lodLevel )
        countRegion( params.automaticPackedMaps_ ? 0 : params.geometryPackedMapIndex_, lodTileCount( lodLevel ) );
    }
    if ( params.packAttributes_ ) {
      for ( uint8_t attrIdx = 0; attrIdx < ai.getAttributeCount(); ++attrIdx ) {
        for ( uint8_t partIdx = 0; partIdx <= ai.getAttributeDimensionPartitionsMinus1( attrIdx ); ++partIdx ) {
          const auto mapIdx = params.automaticPackedMaps_ ? 0
                                                          : params.getPackedMapIndexByAttributeTypeId(
                                                                ai.getAttributeTypeId( attrIdx ), partIdx );
          for ( size_t lodLevel = 0; lodLevel < lodCount; ++lodLevel ) countRegion( mapIdx, lodTileCount( lodLevel ) );
        }
      }
    }

    if ( packedRegionsPerMap.empty() ) {
      std::cerr << "Video packing is enabled, but there are no packed regions.\n";
      exit( -1 );
    }
    for ( const auto count : packedRegionsPerMap ) {
      if ( count == 0 ) { throw std::invalid_argument( "Packed map indices must be contiguous starting at zero" ); }
    }
    auto &vpe = vps.getVpsPackedVideoExtension();

    vpe.setTemporalPackingEnabledFlag( params.temporalPacking_ );
    vpe.setMultiplePackedMapsEnabledFlag( packedRegionsPerMap.size() > 1 );

    auto &pin = vpe.getPackingInformation( ATLAS_INDEX );
    pin.setPackedMapCountMinus1( static_cast<uint8_t>( packedRegionsPerMap.size() - 1 ) );

    auto nextConstituentFrameIndex = std::vector<uint8_t>( packedRegionsPerMap.size(), 0 );

    for ( size_t lodLevel = 0; lodLevel < lodCount; ++lodLevel ) {
      for ( size_t tileId = 0; tileId < tileCount; ++tileId ) {
        if ( !tileHasLodRegions( tileId, lodLevel ) ) { continue; }
        const auto initializeTileRegion = [this, tileId, &params]( PackedRegion &region ) {
          if ( !params.automaticPackedMaps_ || atlasTiles_.empty() ) { return; }
          const auto &tile = atlasTiles_.at( tileId );
          region.setTileId( static_cast<uint8_t>( tileId ) );
          region.setWidthMinus1( static_cast<uint16_t>( tile.usedWidth - 1 ) );
          region.setHeightMinus1( static_cast<uint16_t>( tile.usedHeight - 1 ) );
          region.setUnpackTopLeftX( static_cast<uint16_t>( tile.x ) );
          region.setUnpackTopLeftY( static_cast<uint16_t>( tile.y ) );
        };
        if ( params.packGeometry_ ) {
          pin.setGeometryPresentFlag( true );
          auto &region = pin.addRegion();
          region.setTypeIdMinus2( V3C_GVD - 2 );
          region.setPackedMapIndex( params.automaticPackedMaps_ ? 0 : params.geometryPackedMapIndex_ );
          initializeTileRegion( region );
          if ( lodSplitActive ) { region.setRegionLodMask( static_cast<uint8_t>( 1U << lodLevel ) ); }
          if ( params.temporalPacking_ )
            region.setConstituentFrameIndex( nextConstituentFrameIndex[region.getPackedMapIndex()]++ );

          std::cout << "region: typeIdMinus2=V3C_GVD - 2, packedMapIndex=" << int( region.getPackedMapIndex() )
                    << ", tileId=" << int( region.getTileId() )
                    << ", constituentFrameIndex=" << int( region.getConstituentFrameIndex() )
                    << ", lodLevel=" << lodLevel << std::endl;
        }

        if ( params.packAttributes_ ) {
          pin.setAttributePresentFlag( true );
          for ( uint8_t attrIdx = 0; attrIdx < ai.getAttributeCount(); ++attrIdx ) {
            for ( uint8_t partIdx = 0; partIdx <= ai.getAttributeDimensionPartitionsMinus1( attrIdx ); ++partIdx ) {
              auto &region = pin.addRegion();
              region.setTypeIdMinus2( V3C_AVD - 2 );
              region.setPackedMapIndex( params.automaticPackedMaps_ ? 0
                                                                    : params.getPackedMapIndexByAttributeTypeId(
                                                                          ai.getAttributeTypeId( attrIdx ), partIdx ) );
              region.setAttrIndex( attrIdx );
              region.setAttrPartitionIndex( partIdx );
              initializeTileRegion( region );
              if ( lodSplitActive ) { region.setRegionLodMask( static_cast<uint8_t>( 1U << lodLevel ) ); }
              if ( params.temporalPacking_ )
                region.setConstituentFrameIndex( nextConstituentFrameIndex[region.getPackedMapIndex()]++ );

              std::cout << "region: typeIdMinus2=V3C_AVD - 2, packedMapIndex=" << int( region.getPackedMapIndex() )
                        << ", tileId=" << int( region.getTileId() )
                        << ", constituentFrameIndex=" << int( region.getConstituentFrameIndex() )
                        << ", attrIndex=" << int( region.getAttrIndex() )
                        << ", attrPartitionIndex=" << int( region.getAttrPartitionIndex() ) << ", lodLevel=" << lodLevel
                        << std::endl;
            }
          }
        }
      }
    }

    std::vector<int> packedMapsColumnsCount = params.packedMapColumnsCount_;
    packedMapsColumnsCount.resize( packedRegionsPerMap.size(), 1 );
    for ( const auto columns : packedMapsColumnsCount ) {
      if ( !params.automaticPackedMaps_ && columns <= 0 ) {
        throw std::invalid_argument( "Packed map column counts must be positive" );
      }
    }

    // LoD: populate packing_information LoD fields only when LoD regions were actually created
    // (i.e. explicit packing mode; implicit mode uses a single non-LoD region set).
    if ( lodSplitActive ) {
      pin.setLodEnabledFlag( true );
      pin.setLodLevelCountMinus2( params.lodSplitRatios_.size() - 2 );
    }

    std::cout << "packedMapColumnsCount size:" << packedMapsColumnsCount.size()
              << " pin.getPackedMapCountMinus1(): " << pin.getPackedMapCountMinus1() + 1 << std::endl;

    if ( params.temporalPacking_ )
      for ( size_t i = 0; i < nextConstituentFrameIndex.size(); ++i )
        pin.setConstituentFrameCountMinus1( i, nextConstituentFrameIndex[i] - 1 );

    if ( params.implicitPacking_ && !params.automaticPackedMaps_ ) {
      vpe.setImplicitPackingMode( ImplicitPackingMode::implicit_mode );

      if ( params.temporalPacking_ ) {
        for ( uint8_t k = 0; k <= pin.getPackedMapCountMinus1(); ++k ) {
          // We are not using spatial multiplexing in this implementation
          pin.setPackedMapGridColumnsMinus1( k, 0 );
          pin.setPackedMapGridRowsMinus1( k, 0 );
        }
      } else {
        for ( uint8_t k = 0; k <= pin.getPackedMapCountMinus1(); ++k ) {
          for ( uint8_t j = 0; j <= pin.getConstituentFrameCountMinus1( k ); ++j ) {
            auto count = 0;

            for ( size_t i = 0; i <= pin.getRegionsCountMinus1(); ++i ) {
              const auto &region = pin.getRegion( i );
              if ( region.getPackedMapIndex() == k && region.getConstituentFrameIndex() == j ) { ++count; }
            }
            if ( params.patchTranspositionFlag_ ) {
              const auto rowsCount    = packedMapsColumnsCount[k];
              const auto columnsCount = ( count + rowsCount - 1 ) / rowsCount;
              pin.setPackedMapGridColumnsMinus1( k, columnsCount - 1 );
              pin.setPackedMapGridRowsMinus1( k, rowsCount - 1 );
            } else {
              const auto columnsCount = packedMapsColumnsCount[k];
              const auto rowsCount    = ( count + columnsCount - 1 ) / columnsCount;
              pin.setPackedMapGridColumnsMinus1( k, columnsCount - 1 );
              pin.setPackedMapGridRowsMinus1( k, rowsCount - 1 );
            }
          }
        }
      }
    }

    if ( !params.lodEnabled_ ) {
      if ( params.packGeometry_ || params.packAttributes_ ) layoutPackedMapsHls( hls, params );
    } else {
      // layoutPackedMapsHls() is called from PCCGSEncoder::encode() after fillPackingInfoForLoD()
      // so that LoD region sizes (widthMinus1/heightMinus1) are known before layout.
    }
  }
}

void PCCGSHlsBuilder::updateAsps( PCCHighLevelSyntax           &hls,
                                  size_t                        mapWidth,
                                  size_t                        mapHeight,
                                  const PCCGSEncoderParameters &params ) {
  auto  activeAfpsId = hls.getAtlasHighLevelSyntax( ATLAS_INDEX ).getActiveAFPS();
  auto &afps         = hls.getAtlasFrameParameterSetList()[activeAfpsId];
  auto &asps         = hls.getAtlasSequenceParameterSetList()[afps.getAtlasSequenceParameterSetId()];

  asps.setFrameWidth( mapWidth );
  asps.setFrameHeight( mapHeight );
}

void PCCGSHlsBuilder::layoutPackedMapsHls( PCCHighLevelSyntax &hls, const PCCGSEncoderParameters &params ) {
  auto      &vps    = hls.getVps();
  const auto width  = vps.getFrameWidth( ATLAS_INDEX );
  const auto height = vps.getFrameHeight( ATLAS_INDEX );
  auto      &pve    = vps.getVpsPackedVideoExtension();
  auto      &pin    = pve.getPackingInformation( ATLAS_INDEX );

  if ( params.automaticPackedMaps_ ) {
    if ( params.automaticPackedMapsCtcQpGroups_ && !params.packAttributes_ ) {
      throw std::invalid_argument( "CTC packed-map groups require attribute packing" );
    }
    if ( params.temporalPacking_ || params.maxPackedMapWidth_ <= 0 || params.maxPackedMapHeight_ <= 0 ) {
      throw std::invalid_argument( "Automatic packed maps require positive dimensions and spatial packing" );
    }
    constexpr size_t alignment    = 64;
    const size_t     maxWidth     = static_cast<size_t>( params.maxPackedMapWidth_ ) / alignment * alignment;
    const size_t     maxHeight    = static_cast<size_t>( params.maxPackedMapHeight_ ) / alignment * alignment;
    const size_t     regionCount  = pin.getRegionsCountMinus1() + 1;
    const bool useImplicitPacking = params.implicitPacking_ && atlasTiles_.size() <= 1 && !pin.getLodEnabledFlag();
    if ( regionCount > 256 || width == 0 || height == 0 || width > 65535 || height > 65535 || width % 2 != 0 ||
         height % 2 != 0 ) {
      throw std::invalid_argument( "Automatic packed maps exceed the supported region or atlas dimensions" );
    }
    std::vector<size_t> order( regionCount );
    for ( size_t i = 0; i < regionCount; ++i ) { order[i] = i; }
    auto &attributes = vps.getAttributeInformation( ATLAS_INDEX );
    std::stable_sort( order.begin(), order.end(), [&pin, &params, &attributes]( size_t a, size_t b ) {
      const auto &lhs      = pin.getRegion( a );
      const auto &rhs      = pin.getRegion( b );
      const auto  lhsGroup = getCtcPackedRegionGroup( lhs, attributes );
      const auto  rhsGroup = getCtcPackedRegionGroup( rhs, attributes );
      if ( lhsGroup != rhsGroup &&
           ( params.automaticPackedMapsCtcQpGroups_ || lhsGroup == CtcPackedMapGroup::geometry ||
             rhsGroup == CtcPackedMapGroup::geometry ) ) {
        return lhsGroup < rhsGroup;
      }
      return std::make_tuple( lhs.getTypeIdMinus2(), lhs.getAttrIndex(), lhs.getAttrPartitionIndex(),
                              lhs.getRegionLodMask() ) < std::make_tuple( rhs.getTypeIdMinus2(), rhs.getAttrIndex(),
                                                                          rhs.getAttrPartitionIndex(),
                                                                          rhs.getRegionLodMask() );
    } );

    struct MapLayout {
      size_t x{}, y{}, rowHeight{}, count{};
    };
    std::vector<MapLayout> maps( 1 );
    const size_t           columns       = useImplicitPacking ? std::min<size_t>( maxWidth / width, 256 ) : 0;
    const size_t           layoutWidth   = useImplicitPacking ? std::min( maxWidth, columns * width ) : maxWidth;
    bool                   firstRegion   = true;
    CtcPackedMapGroup      previousGroup = CtcPackedMapGroup::nonSh;
    for ( const auto index : order ) {
      auto &region = pin.getRegion( index );
      if ( params.automaticPackedMapsCtcQpGroups_ || params.packGeometry_ ) {
        const auto group = getCtcPackedRegionGroup( region, attributes );
        if ( !firstRegion && group != previousGroup &&
             ( params.automaticPackedMapsCtcQpGroups_ || group == CtcPackedMapGroup::geometry ||
               previousGroup == CtcPackedMapGroup::geometry ) ) {
          if ( maps.size() >= MAX_NUM_ATTR_PARTITIONS ) {
            throw std::invalid_argument( "Automatic packing exceeds the supported number of packed maps" );
          }
          maps.push_back( {} );
        }
        previousGroup = group;
        firstRegion   = false;
      }
      const size_t regionWidth =
          pin.getLodEnabledFlag() || atlasTiles_.size() > 1 ? size_t{ region.getWidthMinus1() } + 1 : width;
      const size_t regionHeight =
          pin.getLodEnabledFlag() || atlasTiles_.size() > 1 ? size_t{ region.getHeightMinus1() } + 1 : height;
      if ( regionWidth > maxWidth || regionHeight > maxHeight || regionWidth % 2 != 0 || regionHeight % 2 != 0 ||
           region.getUnpackTopLeftX() % 2 != 0 || region.getUnpackTopLeftY() % 2 != 0 ) {
        throw std::invalid_argument( "A packed region exceeds the dimensions or chroma alignment requirements" );
      }
      if ( !pin.getLodEnabledFlag() ) {
        region.setWidthMinus1( static_cast<uint16_t>( regionWidth - 1 ) );
        region.setHeightMinus1( static_cast<uint16_t>( regionHeight - 1 ) );
      }
      auto *map = &maps.back();
      if ( map->x + regionWidth > layoutWidth ) {
        map->x = 0;
        map->y += map->rowHeight;
        map->y += map->y % 2;
        map->rowHeight = 0;
      }
      if ( map->y + regionHeight > maxHeight || map->x > 65535 || map->y > 65535 ) {
        if ( maps.size() >= MAX_NUM_ATTR_PARTITIONS ) {
          throw std::invalid_argument( "Automatic packing exceeds the supported number of packed maps" );
        }
        maps.push_back( {} );
        map = &maps.back();
      }
      region.setPackedMapIndex( static_cast<uint8_t>( maps.size() - 1 ) );
      region.setTopLeftX( static_cast<uint16_t>( map->x ) );
      region.setTopLeftY( static_cast<uint16_t>( map->y ) );
      map->x += regionWidth;
      map->x += map->x % 2;
      map->rowHeight = std::max( map->rowHeight, regionHeight );
      ++map->count;
    }
    pin.setPackedMapCountMinus1( static_cast<uint8_t>( maps.size() - 1 ) );
    pve.setMultiplePackedMapsEnabledFlag( maps.size() > 1 );
    pve.setImplicitPackingMode( useImplicitPacking ? ImplicitPackingMode::implicit_mode
                                                   : ImplicitPackingMode::explicit_mode );
    if ( useImplicitPacking ) {
      for ( size_t k = 0; k < maps.size(); ++k ) {
        const size_t mapColumns = std::min( columns, maps[k].count );
        const size_t mapRows    = ( maps[k].count + mapColumns - 1 ) / mapColumns;
        if ( mapColumns > 256 || mapRows > 256 ) {
          throw std::invalid_argument( "Automatic packed map grid exceeds implementation limits" );
        }
        pin.setPackedMapGridColumnsMinus1( k, static_cast<uint8_t>( mapColumns - 1 ) );
        pin.setPackedMapGridRowsMinus1( k, static_cast<uint8_t>( mapRows - 1 ) );
      }
      pve.initializeBoundingBoxes( vps );
    }
    for ( size_t i = 0; i < regionCount; ++i ) {
      const auto &region = pin.getRegion( i );
      std::cout << "automatic region " << i << ": map=" << int( region.getPackedMapIndex() )
                << " position=" << region.getTopLeftX() << "," << region.getTopLeftY()
                << " size=" << size_t{ region.getWidthMinus1() } + 1 << "x" << size_t{ region.getHeightMinus1() } + 1
                << "\n";
    }
    return;
  }

  // Pad packedMapColumnsCount to cover all packed maps, defaulting to 1 column.
  std::vector<int> packedMapsColumnsCount = params.packedMapColumnsCount_;
  while ( static_cast<int>( packedMapsColumnsCount.size() ) <= pin.getPackedMapCountMinus1() )
    packedMapsColumnsCount.push_back( 1 );

  if ( pve.getImplicitPackingMode() == ImplicitPackingMode::explicit_mode ) {
    // Per packed map: track the next grid cell and the variable height of the current grid row.
    std::vector<int>      nextIndex( pin.getPackedMapCountMinus1() + 1, 0 );
    std::vector<uint16_t> nextLodY( pin.getPackedMapCountMinus1() + 1, 0 );
    std::vector<uint16_t> lodRowHeight( pin.getPackedMapCountMinus1() + 1, 0 );

    for ( size_t regionIdx = 0; regionIdx <= pin.getRegionsCountMinus1(); ++regionIdx ) {
      auto      &region       = pin.getRegion( regionIdx );
      const auto k            = region.getPackedMapIndex();
      const auto columnsCount = packedMapsColumnsCount[k];

      if ( region.getRegionLodMask() == 0 ) {
        // Non-LoD region: full atlas size, column-tiled layout.
        const auto index = nextIndex[k]++;
        region.setWidthMinus1( static_cast<uint16_t>( width - 1 ) );
        region.setHeightMinus1( static_cast<uint16_t>( height - 1 ) );
        region.setTopLeftX( static_cast<uint16_t>( ( index % columnsCount ) * width ) );
        region.setTopLeftY( static_cast<uint16_t>( ( index / columnsCount ) * height ) );
      } else {
        // LoD region: sizes already set by fillPackingInfoForLoD(); place in the next grid cell.
        const auto index  = nextIndex[k]++;
        const auto column = index % columnsCount;
        if ( column == 0 && index != 0 ) {
          nextLodY[k] = static_cast<uint16_t>( nextLodY[k] + lodRowHeight[k] );
          if ( nextLodY[k] % 2 == 1 ) { ++nextLodY[k]; }
          lodRowHeight[k] = 0;
        }
        region.setTopLeftX( static_cast<uint16_t>( column * width ) );
        region.setTopLeftY( nextLodY[k] );
        lodRowHeight[k] = std::max<uint16_t>( lodRowHeight[k], region.getHeightMinus1() + 1 );
      }
    }
  } else if ( pve.getImplicitPackingMode() == ImplicitPackingMode::implicit_mode ) {
    pve.initializeBoundingBoxes( vps );
  } else {
    std::cerr << "Unsupported implicit packing mode " << static_cast<unsigned>( pve.getImplicitPackingMode() ) << '\n';
    exit( -1 );
  }
}

void PCCGSHlsBuilder::createGsCameraModelInfoSei( AtlasTileLayerRbsp &atgl, std::string path ) {
  std::string cameras_bin = path + "/cameras.bin";
  std::string images_bin  = path + "/images.bin";

  std::string cameras_txt = path + "/cameras.txt";
  std::string images_txt  = path + "/images.txt";

  std::string cameras_file;
  std::string images_file;

  if ( exist( cameras_bin ) && exist( images_bin ) ) {
    cameras_file = cameras_bin;
    images_file  = images_bin;
  } else {
    if ( exist( cameras_txt ) && exist( images_txt ) ) {
      cameras_file = cameras_txt;
      images_file  = images_txt;
    } else {
      throw std::runtime_error( "COLMAP files do not exits in folder: " + path );
    }
  }

  CameraModelInfo cam;
  cam.readColmapData( cameras_file, images_file );
  size_t numCameras = cam.numCameras();

  size_t numImages = cam.numImages();
  bool   same      = cam.hasSameIntrinsics();

  const auto &cameras = cam.getIntrParams();
  const auto &images  = cam.getExtrParams();

  auto &sei = static_cast<SEIGsCameraModelInfo &>( atgl.getSEI().addSeiPrefix( GS_CAMERA_MODEL_INFO, false ) );

  sei.setCameraModelInfoId( 0 );
  sei.allocate( numCameras, numImages );

  sei.setSameIntrinsicsFlag( same );

  size_t i = 0;
  for ( const auto &kvPair : cameras ) {
    sei.setCamIdToIdx( kvPair.first, i );
    const auto &intr = kvPair.second;
    sei.setCameraId( i, intr.camera_id );
    sei.setModelId( i, static_cast<uint8_t>( intr.model ) );
    sei.setCancelFlag( i, false );
    if ( !sei.getCancelFlag( i ) ) {
      sei.setPersistenceFlag( i, false );
      if ( i == 0 || !sei.getSameIntrinsicsFlag() ) {
        sei.setImageWidth( i, static_cast<uint16_t>( intr.width ) );
        sei.setImageHeight( i, static_cast<uint16_t>( intr.height ) );
        sei.getIntrCamParams( i ).resize( intr.params.size() );
        for ( size_t j = 0; j < intr.params.size(); j++ ) sei.setIntrCamParams( i, j, intr.params[j] );
      }
    }
    i++;
  }
  size_t camIdx;
  for ( size_t i = 0; i < sei.getImageNum(); i++ ) {
    const auto &img = images[i];
    sei.setImageId(
        i, img.image_id );  // AJT: we also include imageId + corresponding cameraId according to new syntax structures!
    sei.setImageIdToCameraId( i, img.camera_id );
    auto it = sei.getCamIdToIdx().find( sei.getImageIdToCameraId( i ) );
    if ( it == sei.getCamIdToIdx().end() ) {
      std::cerr << "Camera Id is not Found" << std::endl;
      exit( -1 );
    }
    camIdx = it->second;
    if ( !sei.getCancelFlag( camIdx ) ) {
      sei.setQuaternion( i, 0, img.qw );
      sei.setQuaternion( i, 1, img.qx );
      sei.setQuaternion( i, 2, img.qy );
      sei.setQuaternion( i, 3, img.qz );

      sei.setTranslation( i, 0, img.tx );
      sei.setTranslation( i, 1, img.ty );
      sei.setTranslation( i, 2, img.tz );
    }
  }
}
