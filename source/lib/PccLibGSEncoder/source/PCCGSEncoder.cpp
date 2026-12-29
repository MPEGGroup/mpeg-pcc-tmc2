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

#include "PCCGSEncoder.h"
#include "PCCBitstreamWriter.h"
#include "PCCGSConformance.h"
#include <algorithm>
#include <iostream>
#include <limits>
#include <stdexcept>

using namespace pcc;

namespace {
constexpr uint64_t kGsFrameRate    = 30;
constexpr size_t   kGsWindowFrames = 30;

template <typename Video>
void addVideoMetrics( PCCGSFrameMetrics &metrics, Video &video ) {
  for ( const auto &image : video ) {
    const uint64_t pictureSize = static_cast<uint64_t>( image.getWidth() ) * image.getHeight();
    metrics.maxPictureSize     = std::max( metrics.maxPictureSize, pictureSize );
    metrics.lumaSampleCount += pictureSize;
  }
}

bool collectGsFrameMetrics( PCCHighLevelSyntax &hls, PCCGSVideoFrames &videoFrames, PCCGSFrameMetrics &metrics ) {
  if ( hls.getVpsList().empty() || hls.getAtlasTileLayerList().empty() ) { return false; }

  auto &vps              = hls.getVpsList().front();
  auto &attributeInfo    = vps.getAttributeInformation( 0 );
  metrics.mapCount       = vps.getMapCountMinus1( 0 ) + 1;
  metrics.attributeCount = attributeInfo.getAttributeCount();
  for ( size_t attributeIdx = 0; attributeIdx < metrics.attributeCount; ++attributeIdx ) {
    metrics.maxAttributeDimension = std::max<uint64_t>( metrics.maxAttributeDimension,
                                                        attributeInfo.getAttributeDimensionMinus1( attributeIdx ) + 1 );
  }

  for ( auto &atlasTileLayer : hls.getAtlasTileLayerList() ) {
    auto        &atlasHeader = atlasTileLayer.getHeader();
    auto        &dataUnit    = atlasTileLayer.getDataUnit();
    const size_t patchCount  = dataUnit.getPatchCount() > 0 ? dataUnit.getPatchCount() - 1 : 0;
    for ( size_t patchIdx = 0; patchIdx < patchCount; ++patchIdx ) {
      auto &patch = dataUnit.getPatchInformationData( patchIdx );
      if ( getPatchType( atlasHeader.getType(), patch.getPatchMode() ) == RAW_PATCH ) {
        metrics.gsPointCount += patch.getRawPatchDataUnit().getRawPointsMinus1() + 1;
        metrics.rawPatchCount++;
      }
    }
  }

  addVideoMetrics( metrics, videoFrames.geometryReconstructed );
  for ( auto &attribute : videoFrames.attributesReconstructed ) {
    for ( auto &partition : attribute ) { addVideoMetrics( metrics, partition ); }
  }
  for ( auto &packedMap : videoFrames.packedReconstructed ) { addVideoMetrics( metrics, packedMap ); }

  for ( size_t videoIdx = 0; videoIdx < hls.getVideoBitstreamCount(); ++videoIdx ) {
    metrics.videoBytes += hls.getVideoBitstream( videoIdx ).size();
  }
  return true;
}
}  // namespace

PCCGSEncoder::PCCGSEncoder() {}

PCCGSEncoder::~PCCGSEncoder() {}

int PCCGSEncoder::encode( const PCCPointSet3            &inputPointCloud,
                          const PCCGSEncoderParameters  &requestedParams,
                          const PCCAdaptationParameters &adaptationParams,
                          SampleStreamV3CUnit           &ssvu,
                          std::vector<uint8_t>          &lodAssignment,
                          PCCLogger                     &logger ) {
  // Per-frame copy: automatic packed maps may promote separately coded geometry into packed maps.
  PCCGSEncoderParameters params = requestedParams;
  if ( params.automaticPackedMapsCtcQpGroups_ && ( !params.automaticPackedMaps_ || !params.packAttributes_ ||
                                                   params.packQP_.empty() || params.packQP_.size() > 2 ) ) {
    std::cerr << "CTC packed-map groups require automatic attribute packing "
                 "and one or two packQP values."
              << std::endl;
    return -1;
  }
  if ( params.automaticPackedMaps_ ) {
    if ( params.temporalPacking_ || params.maxPackedMapWidth_ <= 0 || params.maxPackedMapHeight_ <= 0 ) {
      std::cerr << "Automatic packed maps require positive dimensions and spatial packing." << std::endl;
      return -1;
    }
    if ( ( params.packGeometry_ || params.packAttributes_ ) && params.packQP_.empty() ) {
      std::cerr << "Automatic packed maps require at least one packQP value." << std::endl;
      return -1;
    }
#ifdef USE_HMLIB_VIDEO_CODEC
    if ( ( params.packGeometry_ || params.packAttributes_ ) && params.videoCodecId_ != HMLIB ) {
      std::cerr << "Automatic packed maps currently support only the HM library video encoder." << std::endl;
      return -1;
    }
#else
    if ( params.packGeometry_ || params.packAttributes_ ) {
      std::cerr << "Automatic packed maps require the HM library video encoder." << std::endl;
      return -1;
    }
#endif
  }
  if ( params.decodedAtlasInformationHash_ > 3 ) {
    std::cerr << "Invalid decodedAtlasInformationHash: " << params.decodedAtlasInformationHash_
              << " (0: off, 1: MD5, 2: CRC, 3: checksum)" << std::endl;
    return -1;
  }
  if ( params.tierFlag_ < 0 || params.tierFlag_ > 2 ) {
    std::cerr << "Invalid GS tier_flag: " << params.tierFlag_ << std::endl;
    return -1;
  }
  if ( params.levelIdc_ > std::numeric_limits<uint8_t>::max() ||
       ( params.levelIdc_ != 0 &&
         !PCCGSConformance::isSupportedLevelIdc( static_cast<uint8_t>( params.levelIdc_ ) ) ) ) {
    std::cerr << "Unsupported GS level_idc: " << params.levelIdc_ << std::endl;
    return -1;
  }

  // 1. Initialize high-level syntax
  if ( !hlsBuilder_.isInitialized() ) {
    hlsBuilder_.initialize( hls_, bitstreamStat_, params, adaptationParams );
  } else {
    hls_.clearVideoBitstream();
    hlsBuilder_.replaceVpsHls( hls_, params, adaptationParams );
    hlsBuilder_.replaceAtlasAspsHls( hls_, params );
    hlsBuilder_.replaceAtlasAfpsHls( hls_, params );
    hlsBuilder_.replaceAtlasAapsHls( hls_, params, adaptationParams );
    hlsBuilder_.removeAtlasFrames( hls_ );
  }
  // 2. Generate patches (3D and 2D)
  PCCGSPatchResult patchResult;
  try {
    patchResult = patchGenerator_.generate( inputPointCloud, lodAssignment, params, adaptationParams );
    if ( params.automaticPackedMaps_ && !params.packGeometry_ &&
         ( patchResult.mapWidth > static_cast<size_t>( params.maxPackedMapWidth_ ) ||
           patchResult.mapHeight > static_cast<size_t>( params.maxPackedMapHeight_ ) ) ) {
      std::cout << "Automatic packed maps: the " << patchResult.mapWidth << "x" << patchResult.mapHeight
                << " geometry atlas exceeds the " << params.maxPackedMapWidth_ << "x" << params.maxPackedMapHeight_
                << " video limit; geometry is promoted to geometry-only packed maps using geometryQP and "
                   "geometryConfig."
                << std::endl;
      params.packGeometry_ = true;
      // Without packed attributes the first layout was not tiled.
      if ( !params.packAttributes_ ) {
        patchResult = patchGenerator_.generate( inputPointCloud, lodAssignment, params, adaptationParams );
      }
    }
    if ( params.automaticPackedMaps_ && !params.packAttributes_ &&
         ( patchResult.mapWidth > static_cast<size_t>( params.maxPackedMapWidth_ ) ||
           patchResult.mapHeight > static_cast<size_t>( params.maxPackedMapHeight_ ) ) ) {
      std::cout << "Warning: separately coded attribute videos use the " << patchResult.mapWidth << "x"
                << patchResult.mapHeight << " atlas size, above the " << params.maxPackedMapWidth_ << "x"
                << params.maxPackedMapHeight_ << " limit; enable packAttributes to bound them." << std::endl;
    }
  } catch ( const std::invalid_argument &error ) {
    std::cerr << "GS atlas layout error: " << error.what() << std::endl;
    return -1;
  }

  try {
    // 3. Add patch information to atlas HLS
    hlsBuilder_.addAtlasFrame( hls_, patchResult.patches, patchResult.mapWidth, patchResult.mapHeight, params );

    // 4. Update VPS and ASPS based on map dimensions and packing settings
    hlsBuilder_.updateVps( hls_, patchResult.mapWidth, patchResult.mapHeight, params );
    hlsBuilder_.updateAsps( hls_, patchResult.mapWidth, patchResult.mapHeight, params );
  } catch ( const std::invalid_argument &error ) {
    std::cerr << "GS HLS layout error: " << error.what() << std::endl;
    return -1;
  }

  std::cout << "Number of points: " << inputPointCloud.getPointCount() << std::endl;

  // LoD: fill packed-region bboxes from atlas packing results, then generate maps.
  // Must run after updateVps() (regions exist) and before mapGenerator_.generate() (reads lodSourceBBoxes_)
  if ( params.lodEnabled_ && ( params.packGeometry_ || params.packAttributes_ ) ) {
    try {
      fillPackingInfoForLoD( hls_, params );
    } catch ( const std::invalid_argument &error ) {
      std::cerr << "GS packed-map layout error: " << error.what() << std::endl;
      return -1;
    }
  }

  // The atlas syntax hashed below is final here; later steps only update VPS profile, tier and level.
  if ( params.decodedAtlasInformationHash_ > 0 &&
       !PCCGSConformance::addDecodedAtlasInformationHashSei(
           hls_, static_cast<uint8_t>( params.decodedAtlasInformationHash_ - 1 ) ) ) {
    return -1;
  }

#ifdef CONFORMANCE_TRACE
  PCCGSConformance::traceConformance( hls_, logger );
#endif

  // 5. Generate maps (geometry, attributes, packed)
  auto videoFrames = mapGenerator_.generate( inputPointCloud, params, patchResult.patches, hls_, patchResult.mapWidth,
                                             patchResult.mapHeight );

  // 6. Encode videos
  try {
    videoEncoder_.encode( videoFrames, hls_, params, logger );
  } catch ( const std::invalid_argument &error ) {
    std::cerr << "GS video encoding error: " << error.what() << std::endl;
    return -1;
  }
#ifdef CONFORMANCE_TRACE
  if ( !PCCGSConformance::traceConformancePointCloud( inputPointCloud, patchResult.patches, hls_, videoFrames,
                                                      logger ) ) {
    return -1;
  }
#endif

  PCCGSFrameMetrics frameMetrics;
  if ( !collectGsFrameMetrics( hls_, videoFrames, frameMetrics ) ) {
    std::cerr << "Cannot measure GS level limits: VPS or atlas frame is unavailable." << std::endl;
    return -1;
  }
  levelFrameWindow_.push_back( frameMetrics );
  if ( levelFrameWindow_.size() > kGsWindowFrames ) { levelFrameWindow_.pop_front(); }
  const std::vector<PCCGSFrameMetrics> windowFrames( levelFrameWindow_.begin(), levelFrameWindow_.end() );
  PCCGSLevelMetrics                    levelMetrics;
  if ( !PCCGSConformance::aggregateFrameMetrics( windowFrames, kGsFrameRate, levelMetrics ) ) {
    std::cerr << "Cannot measure GS level limits for the current one-second window." << std::endl;
    return -1;
  }

  uint8_t frameLevelIdc = 0;
  bool    frameTierFlag = false;
  bool    levelFits     = true;
  if ( params.levelIdc_ == 0 ) {
    levelFits = PCCGSConformance::selectLevelIdc( levelMetrics, params.tierFlag_, frameLevelIdc, frameTierFlag );
  } else {
    frameLevelIdc = static_cast<uint8_t>( params.levelIdc_ );
    if ( params.tierFlag_ == 2 ) {
      if ( PCCGSConformance::levelFits( levelMetrics, frameLevelIdc, false ) ) {
        frameTierFlag = false;
      } else if ( PCCGSConformance::levelFits( levelMetrics, frameLevelIdc, true ) ) {
        frameTierFlag = true;
      } else {
        levelFits = false;
      }
    } else {
      frameTierFlag = params.tierFlag_ == 1;
      levelFits     = PCCGSConformance::levelFits( levelMetrics, frameLevelIdc, frameTierFlag );
    }
  }

  if ( !levelFits ) {
    if ( requiredLevelIdc_ != 255 ) {
      std::cerr << "WARNING: No requested GS level/tier satisfies the measured one-second window"
                << " (splats/frame=" << levelMetrics.maxGSSize << ", splats/window=" << levelMetrics.maxGSPerSecond
                << ", raw patches/window=" << levelMetrics.maxRawPatchesPerSecond
                << ", max picture samples=" << levelMetrics.maxPictureSize
                << ", luma samples/window=" << levelMetrics.aggregateLumaSampleRate
                << ", video kbit/window=" << levelMetrics.aggregateBitrateKbps << ", maps=" << levelMetrics.mapCount
                << ", attributes=" << levelMetrics.attributeCount
                << ", max attribute dimensions=" << levelMetrics.maxAttributeDimension << ").\n"
                << "Continuing with level_idc=255 (level 8.5). This does not indicate GS profile conformance; "
                   "D20 permits level 8.5 only for GS Still."
                << std::endl;
    }
    frameLevelIdc = 255;
    frameTierFlag = params.tierFlag_ == 1;
  }

  requiredLevelIdc_ = std::max( requiredLevelIdc_, frameLevelIdc );
  requiredTierFlag_ = params.tierFlag_ == 2 ? requiredTierFlag_ || frameTierFlag : params.tierFlag_ == 1;
  auto &profile     = hls_.getVpsList().front().getProfileTierLevel();
  profile.setLevelIdc( requiredLevelIdc_ );
  profile.setTierFlag( requiredTierFlag_ );
  hls_.getVpsList().front().updateMaxDecodesIdc();

  // 7. Generate V3C units and finalize bitstream
  PCCBitstreamWriter bitstreamWriter;
  bitstreamWriter.setLogger( logger );
  bitstreamWriter.encode( hls_, ssvu );

  return 0;
}

// Post-packing: fill packing-information region bounding boxes from the per-LoD atlas coordinates
// that were accumulated per (tile, LoD mask) in lodRegionBBoxes_ during raw-patch layout.
void pcc::PCCGSEncoder::fillPackingInfoForLoD( PCCHighLevelSyntax &hls, const PCCGSEncoderParameters &params ) {
  static constexpr size_t atlasIdx = 0;

  auto &vps = hls.getVpsList().front();
  auto &pve = vps.getVpsPackedVideoExtension();

  if ( pve.isPresent() && pve.getPackedVideoPresentFlag( atlasIdx ) ) {
    auto &pin = pve.getPackingInformation( atlasIdx );
    if ( pin.getLodEnabledFlag() ) {
      const auto &bboxes = patchGenerator_.getLodRegionBBoxes();

      // Write pixel-space coordinates into the region of the matching tile and LoD mask.
      for ( size_t ri = 0; ri <= pin.getRegionsCountMinus1(); ++ri ) {
        auto   &region  = pin.getRegion( ri );
        uint8_t lodMask = region.getRegionLodMask();
        if ( lodMask == 0 ) { continue; }
        auto it = bboxes.find( { region.getTileId(), lodMask } );
        if ( it == bboxes.end() ) { continue; }
        const auto  &bb     = it->second;
        const size_t res    = params.occupancyResolution_;
        size_t       left   = bb[0] * res;
        size_t       top    = bb[1] * res;
        size_t       right  = bb[2] * res;
        size_t       bottom = bb[3] * res;
        if ( params.automaticPackedMaps_ ) {
          // 4:2:0 regions need even bounds; LoD bands start on even rows, so the rounding never overlaps them.
          left   = left / 2 * 2;
          top    = top / 2 * 2;
          right  = std::min<size_t>( ( right + 1 ) / 2 * 2, vps.getFrameWidth( atlasIdx ) );
          bottom = std::min<size_t>( ( bottom + 1 ) / 2 * 2, vps.getFrameHeight( atlasIdx ) );
        }
        const uint16_t widthM1  = static_cast<uint16_t>( right - left - 1 );
        const uint16_t heightM1 = static_cast<uint16_t>( bottom - top - 1 );
        // topLeftX/Y = packed-frame position, assigned by layoutPackedMapsHls() after this function.
        region.setWidthMinus1( widthM1 );
        region.setHeightMinus1( heightM1 );
        // unpackTopLeftX/Y = atlas destination when unpacking (atlas band origin).
        region.setUnpackTopLeftX( static_cast<uint16_t>( left ) );
        region.setUnpackTopLeftY( static_cast<uint16_t>( top ) );

        std::cout << "LoD region tileId=" << static_cast<int>( region.getTileId() )
                  << " lodMask=" << static_cast<int>( lodMask ) << " topLeft=(" << left << "," << top << ")"
                  << " size=(" << widthM1 + 1 << "x" << heightM1 + 1 << ")\n";
      }
    }
  }

  // Assign packed-region positions now that LoD region sizes are known.
  hlsBuilder_.layoutPackedMapsHls( hls_, params );
}
