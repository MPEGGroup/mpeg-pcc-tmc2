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

#include "PCCGSPatchGenerator.h"
#include "PCCGSEncoderConstant.h"
#include "PCCKdTree.h"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <map>
#include <stdexcept>
#include <string>
#include <tuple>

using namespace pcc;

namespace {

uint64_t mortonAddr( const int32_t x, const int32_t y, const int32_t z ) {
  uint64_t answer = g_kMortonCode256X[( x >> 16 ) & 0xFF] | g_kMortonCode256Y[( y >> 16 ) & 0xFF] |
                    g_kMortonCode256Z[( z >> 16 ) & 0xFF];
  answer          = answer << 24 | g_kMortonCode256X[( x >> 8 ) & 0xFF] | g_kMortonCode256Y[( y >> 8 ) & 0xFF] |
                    g_kMortonCode256Z[( z >> 8 ) & 0xFF];
  answer = answer << 24 | g_kMortonCode256X[x & 0xFF] | g_kMortonCode256Y[y & 0xFF] | g_kMortonCode256Z[z & 0xFF];
  return answer;
}

uint64_t mortonAddr( const PCCPoint3D &vec, int depth ) {
  int x = int( vec.x() ) >> depth;
  int y = int( vec.y() ) >> depth;
  int z = int( vec.z() ) >> depth;
  return mortonAddr( x, y, z );
}

}  // namespace

PCCGSPatchResult PCCGSPatchGenerator::generate( const PCCPointSet3            &source,
                                                std::vector<uint8_t>          &lodAssignment,
                                                const PCCGSEncoderParameters  &params,
                                                const PCCAdaptationParameters &adaptationParams ) {
  patches_.clear();
  lodRegionBBoxes_.clear();
  mapWidth_  = 0;
  mapHeight_ = 0;
  tiled_     = false;

  // Generate patches in 3D space
  generate3DPatches( source, lodAssignment, params, adaptationParams );

  // Generate 2D positions using CTC algorithm
  generate2DPatchesMorton( source, params );

  // Return result
  PCCGSPatchResult result;
  result.patches   = std::move( patches_ );
  result.mapWidth  = mapWidth_;
  if ( !tiled_ ) { mapHeight_ = std::max( mapHeight_, params.minimumImageHeight_ ); }
  result.mapHeight = mapHeight_;
  return result;
}

void PCCGSPatchGenerator::generate3DPatches( const PCCPointSet3            &source,
                                             std::vector<uint8_t>          &lodAssignment,
                                             const PCCGSEncoderParameters  &params,
                                             const PCCAdaptationParameters &adaptationParams ) {
  // 1) raw point segmentation by AABB grid, keyed by (lodMask, AABB) so that
  //    std::map iteration order naturally groups patches by LoD mask first.
  std::map<std::pair<uint8_t, PCCBox3D>, std::vector<size_t>> bbox2rawPoints;
  auto                                                        mpsBoxSize = double( 1 << params.geometryBitDepth2D_ );

  PCCBox3D inputBbox = source.computeBoundingBox();
  inputBbox.min_     = { 0, 0, 0 };
  std::cout << "input boundinBox::(min_x, min_y, min_z) = (" << inputBbox.min_.x() << ", " << inputBbox.min_.y() << ", "
            << inputBbox.min_.z() << ");" << std::endl;
  std::cout << "input boundinBox::(max_x, max_y, max_z) = (" << inputBbox.max_.x() << ", " << inputBbox.max_.y() << ", "
            << inputBbox.max_.z() << ");" << std::endl;

  // Map points to 3D bounding boxes
  for ( size_t i = 0; i < source.getPointCount(); ++i ) {
    const PCCPoint3D &pt = source[i];
    PCCBox3D          bboxRawPoints;
    for ( int j = 0; j < 3; j++ ) {
      bboxRawPoints.min_[j] = std::floor( ( pt[j] - inputBbox.min_[j] ) / mpsBoxSize ) * mpsBoxSize;
      bboxRawPoints.max_[j] = bboxRawPoints.min_[j] + ( mpsBoxSize - 1 );
    }
    // Look up the LoD mask for this source point (0 when LoD splitting is not active).
    const uint8_t lodMask = ( !lodAssignment.empty() ) ? lodAssignment[i] : uint8_t( 0 );
    bbox2rawPoints[{ lodMask, bboxRawPoints }].push_back( i );
  }

  // Initiate the raw patches from the 3D bounding boxes
  // 2) create raw patches — one per (lodMask, AABB) bucket.
  //    Because std::map orders by key, all patches for lodMask=0x01 come first,
  //    then 0x02, then 0x04, etc., giving naturally ordered LoD groups.
  for ( auto &ele : bbox2rawPoints ) {
    const uint8_t        patchLodMask  = ele.first.first;
    const PCCBox3D      &bboxRawPoints = ele.first.second;
    std::vector<size_t> &rawPointsBBox = ele.second;
    std::cout << "Box = ( " << bboxRawPoints.min_.x() << ", " << bboxRawPoints.min_.y() << ", "
              << bboxRawPoints.min_.z() << ") ~ (" << bboxRawPoints.max_.x() << ", " << bboxRawPoints.max_.y() << ", "
              << bboxRawPoints.max_.z() << ") " << "lodMask=" << static_cast<int>( patchLodMask ) << std::endl;

    patches_.push_back( createPatchInfo( bboxRawPoints, patchLodMask, rawPointsBBox ) );
  }

  // adaptive quantization
  if ( adaptationParams.enableAdaptiveShQuantization_ ) {
    patches_ = splitPatchesAdaptiveQuantization( source, patches_ );
    std::cout << "Raw patch count after split for adaptive quantization: " << patches_.size() << std::endl;
  }

  // merge patch: the merged origins are only representable with the explicit raw 3D offset bit count
  if ( params.raw3dOffsetBitCountExplicitModeFlag_ && params.raw3dOffsetAxisBitCountMinus1_ > 0 ) {
    std::cout << "Raw patch count before merging: " << patches_.size() << std::endl;
    uint32_t RawShift        = ( params.geometryBitDepth3D_ + 1 - 1 ) - ( params.raw3dOffsetAxisBitCountMinus1_ );
    uint32_t coordResolution = 1 << RawShift;
    bool     mergeSuccess    = false;
    if ( coordResolution < mpsBoxSize ) {
      mergeSuccess = mergePatchesByAABB( source, patches_, mpsBoxSize, coordResolution );
    }
    std::cout << "Raw patch count after merging: " << patches_.size() << std::endl;
  }

  // set local coordinate of points of patch after merge
  for ( auto &rawPatch : patches_ ) { setLocalCoordinates( source, rawPatch ); }
}

void PCCGSPatchGenerator::nnsort( const PCCPointSet3 &source ) {
  auto &positions = source.getPositions();
  for ( auto &patchInfo : patches_ ) {
    auto  &rawPointsPatch  = patchInfo.patch;
    auto  &rawPointsSrcIdx = patchInfo.pointsIndicesInPatch;
    size_t numRawPoints    = rawPointsPatch.getNumberOfRawPoints();
    if ( numRawPoints == 0u ) continue;

    // 좌표 추출 (구환경의 pts_X/Y/Z에 해당)
    PCCPointSet3 rawPointsSet;
    rawPointsSet.resize( numRawPoints );
    for ( size_t i = 0; i < numRawPoints; i++ ) {
      size_t      pointIndex = rawPointsSrcIdx[i];
      const auto &pos        = positions[pointIndex];
      rawPointsSet[i]        = PCCPoint3D( pos.x(), pos.y(), pos.z() );
    }

    // Start point: minimum Morton code
    size_t   startIdx  = 0;
    uint64_t minMorton = UINT64_MAX;
    for ( size_t i = 0; i < numRawPoints; ++i ) {
      uint64_t m = mortonAddr( rawPointsSet[i], 0 );
      if ( m < minMorton ) {
        minMorton = m;
        startIdx  = i;
      }
    }

    // KD-tree 기반 nearest-neighbor 순서 생성
    PCCKdTree           kdtree( rawPointsSet );
    std::vector<bool>   visited( numRawPoints, false );
    std::vector<size_t> globalOrder;
    globalOrder.reserve( numRawPoints );

    visited[startIdx] = true;
    globalOrder.push_back( startIdx );

    const size_t kMaxKdQuery = 128;
    for ( size_t step = 1; step < numRawPoints; ++step ) {
      size_t     cur   = globalOrder.back();
      PCCPoint3D curPt = rawPointsSet[cur];
      bool       found = false;

      for ( size_t k = 2; k <= kMaxKdQuery && !found; k *= 2 ) {
        size_t      kQuery = std::min( k, numRawPoints );
        PCCNNResult result;
        result.resize( kQuery );
        kdtree.search( curPt, kQuery, result );
        for ( size_t j = 0; j < result.size(); ++j ) {
          size_t idx = result.indices( j );
          if ( !visited[idx] ) {
            visited[idx] = true;
            globalOrder.push_back( idx );
            found = true;
            break;
          }
        }
      }

      // fallback: 전체 선형 탐색
      if ( !found ) {
        double cx       = static_cast<double>( curPt[0] );
        double cy       = static_cast<double>( curPt[1] );
        double cz       = static_cast<double>( curPt[2] );
        double bestDist = std::numeric_limits<double>::max();
        size_t bestIdx  = 0;
        for ( size_t j = 0; j < numRawPoints; ++j ) {
          if ( visited[j] ) continue;
          double dx = cx - static_cast<double>( rawPointsSet[j][0] );
          double dy = cy - static_cast<double>( rawPointsSet[j][1] );
          double dz = cz - static_cast<double>( rawPointsSet[j][2] );
          double d2 = dx * dx + dy * dy + dz * dz;
          if ( d2 < bestDist ) {
            bestDist = d2;
            bestIdx  = j;
          }
        }
        visited[bestIdx] = true;
        globalOrder.push_back( bestIdx );
      }
    }

    // globalOrder
    auto tmpRawPointsSrcIdx = rawPointsSrcIdx;
    for ( size_t p = 0; p < numRawPoints; ++p ) { tmpRawPointsSrcIdx[p] = rawPointsSrcIdx[globalOrder[p]]; }
    rawPointsSrcIdx = tmpRawPointsSrcIdx;
  }
}

void PCCGSPatchGenerator::generate2DPatchesMorton( const PCCPointSet3 &source, const PCCGSEncoderParameters &params ) {
  packRawPatches2DMorton( source, params );

  if ( params.patchTranspositionFlag_ ) {
    nnsort( source );
  } else {
    sortPointsInPatchMorton( source );
  }
  for ( auto &patchInfo : patches_ ) { computePointPositionsIn2DMorton( patchInfo, params ); }
}

namespace {

constexpr size_t kAtlasTileAlignment = 64;
constexpr size_t kMaxAtlasDimension  = 65535;
constexpr size_t kMaxAtlasTiles      = 256;

struct RawPatchShape {
  size_t sizeU0;
  size_t sizeV0;
};

// Sequential raw-patch layout: 3 samples per point, filled row by row in a strip of canvasU0 blocks.
RawPatchShape getRawPatchShape( const size_t numPoints, const size_t occupancyResolution, const size_t canvasU0 ) {
  const size_t blockSamples = occupancyResolution * occupancyResolution;
  const size_t rawBlocks    = ( numPoints * 3 + blockSamples - 1 ) / blockSamples;
  const size_t sizeV0       = std::max<size_t>( 1, ( rawBlocks + canvasU0 - 1 ) / canvasU0 );
  return { ( rawBlocks + sizeV0 - 1 ) / sizeV0, sizeV0 };
}

std::vector<bool> getRawPatchBlockOccupancy( const size_t        numPoints,
                                             const size_t        occupancyResolution,
                                             const RawPatchShape shape ) {
  std::vector<bool> occupancy( shape.sizeU0 * shape.sizeV0, false );
  const size_t      sizeU = shape.sizeU0 * occupancyResolution;
  for ( size_t sample = 0; sample < numPoints * 3; ++sample ) {
    const size_t u0                   = ( sample % sizeU ) / occupancyResolution;
    const size_t v0                   = ( sample / sizeU ) / occupancyResolution;
    occupancy[v0 * shape.sizeU0 + u0] = true;
  }
  return occupancy;
}

size_t alignUp64( const size_t value ) {
  return ( value + kAtlasTileAlignment - 1 ) / kAtlasTileAlignment * kAtlasTileAlignment;
}

size_t getAtlasTileLimit( const int maxPackedMapDimension ) {
  if ( maxPackedMapDimension <= 0 ) { return 0; }
  return std::min<size_t>( static_cast<size_t>( maxPackedMapDimension ), kMaxAtlasDimension ) / kAtlasTileAlignment *
         kAtlasTileAlignment;
}

bool usesAutomaticAtlasTiling( const PCCGSEncoderParameters &params ) {
  return params.automaticPackedMaps_ && ( params.packGeometry_ || params.packAttributes_ );
}

// Automatic packed regions must start and end on even (4:2:0 chroma) sample positions.
size_t getLodBandAlignment( const PCCGSEncoderParameters &params ) {
  return usesAutomaticAtlasTiling( params ) && params.occupancyResolution_ % 2 != 0 ? 2 : 1;
}

}  // namespace

void PCCGSPatchGenerator::setLocalCoordinates( const PCCPointSet3 &source, GSEncoderPatchInformation &rawPatch ) {
  const size_t numRawPointsBBox = rawPatch.patch.getNumberOfRawPoints();
  rawPatch.patch.resize( 3 * numRawPointsBBox );  // allocation of xyz coord array
  for ( size_t i = 0; i < numRawPointsBBox; ++i ) {
    const PCCPoint3D rawPoints                  = source[rawPatch.pointsIndicesInPatch[i]];
    rawPatch.patch.x_[i]                        = static_cast<uint16_t>( rawPoints.x() - rawPatch.patch.u1_ );
    rawPatch.patch.x_[numRawPointsBBox + i]     = static_cast<uint16_t>( rawPoints.y() - rawPatch.patch.v1_ );
    rawPatch.patch.x_[2 * numRawPointsBBox + i] = static_cast<uint16_t>( rawPoints.z() - rawPatch.patch.d1_ );
  }
}

void PCCGSPatchGenerator::sortRawPatchesForPacking( std::vector<size_t> &order,
                                                    const size_t         occupancyResolution,
                                                    const size_t         canvasU0 ) const {
  // Adaptive SH groups first, then larger patches (width, height, point count) first.
  std::stable_sort( order.begin(), order.end(), [&]( const size_t lhsIndex, const size_t rhsIndex ) {
    const auto &lhs = patches_[lhsIndex].patch;
    const auto &rhs = patches_[rhsIndex].patch;
    if ( lhs.shBitdepthDelta_ != rhs.shBitdepthDelta_ ) { return lhs.shBitdepthDelta_ < rhs.shBitdepthDelta_; }
    const auto lhsShape = getRawPatchShape( lhs.getNumberOfRawPoints(), occupancyResolution, canvasU0 );
    const auto rhsShape = getRawPatchShape( rhs.getNumberOfRawPoints(), occupancyResolution, canvasU0 );
    if ( lhsShape.sizeU0 != rhsShape.sizeU0 ) { return lhsShape.sizeU0 > rhsShape.sizeU0; }
    if ( lhsShape.sizeV0 != rhsShape.sizeV0 ) { return lhsShape.sizeV0 > rhsShape.sizeV0; }
    return lhs.getNumberOfRawPoints() > rhs.getNumberOfRawPoints();
  } );
}

void PCCGSPatchGenerator::groupRawPatchesByLod( std::vector<size_t> &order ) const {
  std::stable_sort( order.begin(), order.end(), [this]( const size_t lhs, const size_t rhs ) {
    return patches_[lhs].patch.getLodMask() < patches_[rhs].patch.getLodMask();
  } );
}

bool PCCGSPatchGenerator::placeRawPatches( const std::vector<size_t>          &order,
                                           const size_t                        occupancyResolution,
                                           const size_t                        canvasU0,
                                           const size_t                        maxRows,
                                           const bool                          lowDelayEncoding,
                                           const size_t                        lodBandAlignment,
                                           std::vector<std::array<size_t, 2>> &positions,
                                           size_t                             &usedRows ) const {
  const int         safeguard       = 0;
  size_t            occupancySizeV  = maxRows != 0 ? maxRows : 64;
  int               maxOccupancyRow = 0;
  std::vector<bool> occupancyMap( canvasU0 * occupancySizeV, false );
  std::vector<int>  uStart( occupancySizeV, 0 );
  positions.assign( order.size(), { 0, 0 } );
  usedRows = 0;

  // LoD: each distinct LoD mask group starts on a fresh block row, so their bounding boxes are separate bands.
  uint8_t prevLodMask = std::numeric_limits<uint8_t>::max();
  int     currentRow  = maxOccupancyRow;

  for ( size_t k = 0; k < order.size(); ++k ) {
    const auto  &rawPointsPatch = patches_[order[k]].patch;
    const size_t numPoints      = rawPointsPatch.getNumberOfRawPoints();
    const auto   shape          = getRawPatchShape( numPoints, occupancyResolution, canvasU0 );
    if ( shape.sizeU0 > canvasU0 || ( maxRows != 0 && shape.sizeV0 > maxRows ) ) { return false; }

    if ( rawPointsPatch.getLodMask() != prevLodMask && prevLodMask != std::numeric_limits<uint8_t>::max() ) {
      maxOccupancyRow = static_cast<int>( ( currentRow + lodBandAlignment - 1 ) / lodBandAlignment * lodBandAlignment );
    }
    prevLodMask = rawPointsPatch.getLodMask();

    const auto blockOccupancy = getRawPatchBlockOccupancy( numPoints, occupancyResolution, shape );
    PCCPatch   patch;
    patch.setSizeU0( shape.sizeU0 );
    patch.setSizeV0( shape.sizeV0 );
    patch.setSizeU( shape.sizeU0 * occupancyResolution );
    patch.setSizeV( shape.sizeV0 * occupancyResolution );
    patch.allocOccupancy( shape.sizeU0 * shape.sizeV0, false );
    for ( size_t p0 = 0; p0 < blockOccupancy.size(); ++p0 ) {
      if ( blockOccupancy[p0] ) { patch.setOccupancy( p0, true ); }
    }

    bool locationFound = false;
    while ( !locationFound ) {
      patch.setPatchOrientation( PATCH_ORIENTATION_DEFAULT );
      for ( int v = maxOccupancyRow; v <= ( (int64_t)occupancySizeV - (int64_t)shape.sizeV0 ) && !locationFound; ++v ) {
        for ( int u = uStart[v]; u <= ( (int64_t)canvasU0 - (int64_t)shape.sizeU0 ) && !locationFound; ++u ) {
          patch.setU0( u );
          patch.setV0( v );
          if ( patch.checkFitPatchCanvas( occupancyMap, canvasU0, occupancySizeV, lowDelayEncoding, safeguard ) ) {
            locationFound = true;
          }
        }
      }
      if ( !locationFound ) {
        if ( maxRows != 0 ) { return false; }
        occupancySizeV *= 2;
        occupancyMap.resize( canvasU0 * occupancySizeV );
        uStart.resize( occupancySizeV );
      }
    }

    const size_t patchU0 = patch.getU0();
    const size_t patchV0 = patch.getV0();
    for ( size_t v0 = 0; v0 < shape.sizeV0; ++v0 ) {
      const size_t v = patchV0 + v0;
      for ( size_t u0 = 0; u0 < shape.sizeU0; ++u0 ) {
        const size_t u = patchU0 + u0;
        if ( lowDelayEncoding ) {
          occupancyMap[v * canvasU0 + u] = true;
        } else {
          occupancyMap[v * canvasU0 + u] = occupancyMap[v * canvasU0 + u] || blockOccupancy[v0 * shape.sizeU0 + u0];
        }
      }
    }
    usedRows   = std::max( usedRows, patchV0 + shape.sizeV0 );
    currentRow = static_cast<int>( std::max( static_cast<size_t>( currentRow ), patchV0 + shape.sizeV0 ) );

    for ( int vv = patchV0; vv < static_cast<int>( patchV0 + shape.sizeV0 ); vv++ ) {
      for ( int uu = 0; uu < static_cast<int>( patchU0 + shape.sizeU0 ); uu++ ) {
        if ( !occupancyMap[vv * canvasU0 + uu] ) {
          uStart[vv] = uu;
          break;
        }
        if ( uu == static_cast<int>( patchU0 + shape.sizeU0 ) - 1 ) {
          if ( uStart[vv] < uu ) uStart[vv] = uu;
        }
      }
    }
    positions[k] = { patchU0, patchV0 };
  }
  return true;
}

void PCCGSPatchGenerator::finalizeRawPatchLayout( const std::vector<size_t>                &order,
                                                  const std::vector<std::array<size_t, 2>> &positions,
                                                  const std::vector<size_t>                &tileIndices,
                                                  const size_t                              canvasU0,
                                                  const PCCGSEncoderParameters             &params ) {
  std::vector<GSEncoderPatchInformation> orderedPatches;
  orderedPatches.reserve( order.size() );
  for ( const auto index : order ) { orderedPatches.push_back( std::move( patches_[index] ) ); }
  patches_ = std::move( orderedPatches );

  const size_t  oR            = params.occupancyResolution_;
  const int16_t infiniteValue = ( std::numeric_limits<int16_t>::max )();
  for ( size_t k = 0; k < patches_.size(); ++k ) {
    auto        &rawPointsPatch = patches_[k].patch;
    const size_t numPoints      = rawPointsPatch.getNumberOfRawPoints();
    const auto   shape          = getRawPatchShape( numPoints, oR, canvasU0 );
    rawPointsPatch.sizeU0_      = shape.sizeU0;
    rawPointsPatch.sizeV0_      = shape.sizeV0;
    rawPointsPatch.sizeU_       = shape.sizeU0 * oR;
    rawPointsPatch.sizeV_       = shape.sizeV0 * oR;
    rawPointsPatch.u0_          = positions[k][0];
    rawPointsPatch.v0_          = positions[k][1];
    rawPointsPatch.tileIndex_   = tileIndices.empty() ? 0 : tileIndices[k];
    rawPointsPatch.resize( rawPointsPatch.sizeU_ * rawPointsPatch.sizeV_, infiniteValue );
    rawPointsPatch.occupancy_ = getRawPatchBlockOccupancy( numPoints, oR, shape );

    // Accumulate/expand the atlas bounding box for this tile and LoD mask (used later to fill region coords).
    if ( rawPointsPatch.getLodMask() != 0 ) {
      auto &bb = lodRegionBBoxes_[{ rawPointsPatch.tileIndex_, rawPointsPatch.getLodMask() }];
      if ( bb[2] == 0 && bb[3] == 0 ) {  // first insert: initialise
        bb = { rawPointsPatch.u0_, rawPointsPatch.v0_, rawPointsPatch.u0_ + rawPointsPatch.sizeU0_,
               rawPointsPatch.v0_ + rawPointsPatch.sizeV0_ };
      } else {
        bb[0] = std::min( bb[0], rawPointsPatch.u0_ );
        bb[1] = std::min( bb[1], rawPointsPatch.v0_ );
        bb[2] = std::max( bb[2], rawPointsPatch.u0_ + rawPointsPatch.sizeU0_ );
        bb[3] = std::max( bb[3], rawPointsPatch.v0_ + rawPointsPatch.sizeV0_ );
      }
    }

    printf( "packRawPointsPatch M: posU0V0 %zu,%zu sizeU0V0(%zux%zu) #ofpixels %zu\n", rawPointsPatch.u0_,
            rawPointsPatch.v0_, rawPointsPatch.sizeU0_, rawPointsPatch.sizeV0_,
            rawPointsPatch.getNumberOfRawPoints() * 3 );
  }

  if ( params.patchTranspositionFlag_ ) {
    for ( auto &patchInfo : patches_ ) {
      auto &p = patchInfo.patch;

      const size_t oldSizeU0 = p.sizeU0_;
      const size_t oldSizeV0 = p.sizeV0_;
      const size_t oldSizeU  = p.sizeU_;
      const size_t oldSizeV  = p.sizeV_;

      // occupancy map
      std::vector<bool> transposedOccupancy( oldSizeU0 * oldSizeV0, false );
      for ( size_t v0 = 0; v0 < oldSizeV0; ++v0 ) {
        for ( size_t u0 = 0; u0 < oldSizeU0; ++u0 ) {
          transposedOccupancy[u0 * oldSizeV0 + v0] = p.occupancy_[v0 * oldSizeU0 + u0];
        }
      }
      p.occupancy_ = std::move( transposedOccupancy );

      // x,y,z
      std::vector<uint16_t> transposedX( oldSizeU * oldSizeV );
      std::vector<uint16_t> transposedY( oldSizeU * oldSizeV );
      std::vector<uint16_t> transposedZ( oldSizeU * oldSizeV );

      for ( size_t v = 0; v < oldSizeV; ++v ) {
        const size_t rowBase = v * oldSizeU;
        for ( size_t u = 0; u < oldSizeU; ++u ) {
          const size_t oldIdx = rowBase + u;
          const size_t newIdx = u * oldSizeV + v;
          transposedX[newIdx] = p.x_[oldIdx];
          transposedY[newIdx] = p.y_[oldIdx];
          transposedZ[newIdx] = p.z_[oldIdx];
        }
      }

      p.x_ = std::move( transposedX );
      p.y_ = std::move( transposedY );
      p.z_ = std::move( transposedZ );

      // patch, occupancy resolution
      std::swap( p.sizeU_, p.sizeV_ );
      std::swap( p.sizeU0_, p.sizeV0_ );
      std::swap( p.u0_, p.v0_ );

      // 2D
      for ( size_t comp = 0; comp < 3; ++comp ) {
        for ( size_t k = 0; k < patchInfo.pointsPositionsIn2D[comp].size(); ++k ) {
          std::swap( patchInfo.pointsPositionsIn2D[comp][k].x, patchInfo.pointsPositionsIn2D[comp][k].y );
        }
      }
    }

    // Every patch is transposed, so every LoD bounding box is transposed too.
    for ( auto &kv : lodRegionBBoxes_ ) {
      auto &bb = kv.second;
      bb       = { bb[1], bb[0], bb[3], bb[2] };
    }
  }
}

void PCCGSPatchGenerator::packRawPatches2DMorton( const PCCPointSet3 &source, const PCCGSEncoderParameters &params ) {
  const size_t        oR               = params.occupancyResolution_;
  const bool          lowDelayEncoding = params.patchTranspositionFlag_;
  const size_t        canvasU0         = params.minimumImageWidth_ / oR;
  std::vector<size_t> order( patches_.size() );
  for ( size_t i = 0; i < order.size(); ++i ) { order[i] = i; }
  if ( lowDelayEncoding ) {
    sortRawPatchesForPacking( order, oR, canvasU0 );
    // LoD regions are bounding boxes, so each LoD needs its own band; this is a no-op without LoD.
    groupRawPatchesByLod( order );
  }

  std::vector<std::array<size_t, 2>> positions;
  size_t                             usedRows = 0;
  placeRawPatches( order, oR, canvasU0, 0, lowDelayEncoding, getLodBandAlignment( params ), positions, usedRows );
  const size_t paddedLength = alignUp64( std::max<size_t>( 64, usedRows * oR ) );
  const size_t width        = lowDelayEncoding ? paddedLength : params.minimumImageWidth_;
  const size_t height       = lowDelayEncoding ? params.minimumImageWidth_ : paddedLength;

  if ( usesAutomaticAtlasTiling( params ) ) {
    const size_t tileWidth  = getAtlasTileLimit( params.maxPackedMapWidth_ );
    const size_t tileHeight = getAtlasTileLimit( params.maxPackedMapHeight_ );
    if ( width > tileWidth || std::max( height, params.minimumImageHeight_ ) > tileHeight ) {
      packRawPatches2DTiled( source, params );
      return;
    }
  }

  finalizeRawPatchLayout( order, positions, {}, canvasU0, params );
  mapWidth_  = width;
  mapHeight_ = height;
}

void PCCGSPatchGenerator::splitOversizedPatches( const PCCPointSet3 &source, const size_t maxPoints ) {
  std::vector<GSEncoderPatchInformation> splitPatches;
  splitPatches.reserve( patches_.size() );
  for ( auto &patchInfo : patches_ ) {
    const size_t numPoints = patchInfo.patch.getNumberOfRawPoints();
    if ( numPoints <= maxPoints ) {
      splitPatches.push_back( std::move( patchInfo ) );
      continue;
    }
    // Morton order keeps each child spatially compact; the source index breaks ties between coincident points.
    std::vector<std::pair<uint64_t, size_t>> orderedPoints( numPoints );
    for ( size_t i = 0; i < numPoints; ++i ) {
      const size_t pointIndex = patchInfo.pointsIndicesInPatch[i];
      orderedPoints[i]        = { mortonAddr( source[pointIndex], 0 ), pointIndex };
    }
    std::sort( orderedPoints.begin(), orderedPoints.end() );
    std::vector<size_t>().swap( patchInfo.pointsIndicesInPatch );
    patchInfo.patch.resize( 0 );

    const size_t parts  = ( numPoints + maxPoints - 1 ) / maxPoints;
    size_t       offset = 0;
    for ( size_t part = 0; part < parts; ++part ) {
      const size_t              count = numPoints / parts + ( part < numPoints % parts ? 1 : 0 );
      GSEncoderPatchInformation child;
      child.patch = patchInfo.patch;
      child.patch.setNumberOfRawPoints( count );
      child.pointsIndicesInPatch.reserve( count );
      for ( size_t i = offset; i < offset + count; ++i ) {
        child.pointsIndicesInPatch.push_back( orderedPoints[i].second );
      }
      setLocalCoordinates( source, child );
      splitPatches.push_back( std::move( child ) );
      offset += count;
    }
  }
  patches_ = std::move( splitPatches );
}

void PCCGSPatchGenerator::packRawPatches2DTiled( const PCCPointSet3 &source, const PCCGSEncoderParameters &params ) {
  const size_t oR               = params.occupancyResolution_;
  const bool   lowDelayEncoding = params.patchTranspositionFlag_;
  const size_t tileWidth        = getAtlasTileLimit( params.maxPackedMapWidth_ );
  const size_t tileHeight       = getAtlasTileLimit( params.maxPackedMapHeight_ );
  if ( tileWidth == 0 || tileHeight == 0 ) {
    throw std::invalid_argument( "Automatic atlas tiling requires limits of at least 64 samples" );
  }
  // With transposition, the packing strip runs along the atlas height and grows along the atlas width.
  const size_t packedU = lowDelayEncoding ? tileHeight : tileWidth;
  const size_t packedV = lowDelayEncoding ? tileWidth : tileHeight;
  if ( oR == 0 || packedU % oR != 0 || packedV % oR != 0 ) {
    throw std::invalid_argument( "The occupancy resolution must divide the 64-aligned atlas tile dimensions" );
  }
  const size_t canvasU0   = packedU / oR;
  const size_t canvasV0   = packedV / oR;
  const size_t tileBlocks = canvasU0 * canvasV0;
  const size_t maxPoints  = tileBlocks * oR * oR / 3;
  if ( maxPoints == 0 ) { throw std::invalid_argument( "An automatic atlas tile cannot hold one raw point" ); }

  const size_t initialPatchCount = patches_.size();
  splitOversizedPatches( source, maxPoints );

  // Spatial order of the raw-patch origins defines which 3D region each atlas tile covers.
  std::vector<std::pair<std::tuple<uint8_t, uint64_t, uint8_t>, size_t>> spatialKeys( patches_.size() );
  for ( size_t i = 0; i < patches_.size(); ++i ) {
    const auto &patch = patches_[i].patch;
    spatialKeys[i]    = { { patch.getLodMask(),
                            mortonAddr( static_cast<int32_t>( patch.u1_ ), static_cast<int32_t>( patch.v1_ ),
                                        static_cast<int32_t>( patch.d1_ ) ),
                            patch.shBitdepthDelta_ },
                          i };
  }
  std::stable_sort( spatialKeys.begin(), spatialKeys.end(),
                    []( const auto &lhs, const auto &rhs ) { return lhs.first < rhs.first; } );

  std::vector<std::vector<size_t>>                tileOrders;
  std::vector<std::vector<std::array<size_t, 2>>> tilePositions;
  std::vector<size_t>                             tileUsedRows;
  for ( size_t start = 0; start < spatialKeys.size(); ) {
    size_t end    = start;
    size_t blocks = 0;
    while ( end < spatialKeys.size() ) {
      const auto shape =
          getRawPatchShape( patches_[spatialKeys[end].second].patch.getNumberOfRawPoints(), oR, canvasU0 );
      if ( blocks + shape.sizeU0 * shape.sizeV0 > tileBlocks ) { break; }
      blocks += shape.sizeU0 * shape.sizeV0;
      ++end;
    }
    std::vector<size_t>                tileOrder;
    std::vector<std::array<size_t, 2>> positions;
    size_t                             usedRows = 0;
    while ( true ) {
      if ( end == start ) {
        throw std::invalid_argument( "A raw patch cannot be packed into an automatic atlas tile" );
      }
      tileOrder.clear();
      for ( size_t i = start; i < end; ++i ) { tileOrder.push_back( spatialKeys[i].second ); }
      if ( lowDelayEncoding ) {
        sortRawPatchesForPacking( tileOrder, oR, canvasU0 );
        groupRawPatchesByLod( tileOrder );
      }
      if ( placeRawPatches( tileOrder, oR, canvasU0, canvasV0, lowDelayEncoding, getLodBandAlignment( params ),
                            positions, usedRows ) ) {
        break;
      }
      end -= std::max<size_t>( 1, ( end - start ) / 32 );
    }
    if ( tileOrders.size() == kMaxAtlasTiles ) {
      throw std::invalid_argument( "Automatic atlas tiling requires more than " + std::to_string( kMaxAtlasTiles ) +
                                   " tiles of " + std::to_string( tileWidth ) + "x" + std::to_string( tileHeight ) );
    }
    tileOrders.push_back( std::move( tileOrder ) );
    tilePositions.push_back( std::move( positions ) );
    tileUsedRows.push_back( usedRows );
    start = end;
  }

  const size_t tileCount = tileOrders.size();
  const size_t columns   = std::min( tileCount, std::max<size_t>( 1, kMaxAtlasDimension / tileWidth ) );
  const size_t rows      = ( tileCount + columns - 1 ) / columns;
  if ( rows > kMaxAtlasDimension / tileHeight ) {
    throw std::invalid_argument( "Automatic atlas tiling requires " + std::to_string( tileCount ) + " tiles of " +
                                 std::to_string( tileWidth ) + "x" + std::to_string( tileHeight ) +
                                 ", exceeding the 65535-sample atlas dimension limit" );
  }

  std::vector<size_t>                order;
  std::vector<std::array<size_t, 2>> positions;
  std::vector<size_t>                tileIndices;
  for ( size_t tile = 0; tile < tileCount; ++tile ) {
    const size_t tileX   = ( tile % columns ) * tileWidth;
    const size_t tileY   = ( tile / columns ) * tileHeight;
    const size_t offsetU = ( lowDelayEncoding ? tileY : tileX ) / oR;
    const size_t offsetV = ( lowDelayEncoding ? tileX : tileY ) / oR;
    for ( size_t k = 0; k < tileOrders[tile].size(); ++k ) {
      order.push_back( tileOrders[tile][k] );
      positions.push_back( { tilePositions[tile][k][0] + offsetU, tilePositions[tile][k][1] + offsetV } );
      tileIndices.push_back( tile );
    }
  }
  finalizeRawPatchLayout( order, positions, tileIndices, canvasU0, params );

  if ( tileCount == 1 ) {
    const size_t usedLength = alignUp64( std::max<size_t>( 64, tileUsedRows.front() * oR ) );
    mapWidth_               = lowDelayEncoding ? usedLength : tileWidth;
    mapHeight_              = lowDelayEncoding ? tileHeight : usedLength;
  } else {
    mapWidth_  = columns * tileWidth;
    mapHeight_ = rows * tileHeight;
  }
  tiled_ = true;
  std::cout << "Automatic atlas tiling packs " << patches_.size() << " raw patches ("
            << patches_.size() - initialPatchCount << " added by splitting) into " << tileCount
            << " spatial tile(s) of at most " << tileWidth << "x" << tileHeight << "; atlas " << mapWidth_ << "x"
            << mapHeight_ << std::endl;
}

void PCCGSPatchGenerator::packRawPatches2DSimple( const PCCGSEncoderParameters &params ) {
  size_t posX             = 0;
  size_t posY             = 0;
  size_t currentRowHeight = 0;

  for ( auto &patchInfo : patches_ ) {
    auto rawPointsPatchBlocks = patchInfo.patch.numberOfRawPoints_ * 3;
    auto rawPointsPatchBlocksV0 =
        static_cast<size_t>( ceil( double( rawPointsPatchBlocks ) / params.minimumImageWidth_ ) );
    auto rawPointsPatchBlocksU0 =
        static_cast<size_t>( ceil( double( rawPointsPatchBlocks ) / rawPointsPatchBlocksV0 ) );
    patchInfo.patch.sizeU0_ = rawPointsPatchBlocksU0;
    patchInfo.patch.sizeU_  = patchInfo.patch.sizeU0_;
    patchInfo.patch.sizeV0_ = rawPointsPatchBlocksV0;
    patchInfo.patch.sizeV_  = patchInfo.patch.sizeV0_;

    if ( posX + patchInfo.patch.sizeU0_ > params.minimumImageWidth_ ) {
      posX = 0;
      posY += currentRowHeight;
      currentRowHeight = 0;
    }

    patchInfo.patch.u0_ = posX;
    patchInfo.patch.v0_ = posY;

    posX += patchInfo.patch.sizeU0_;
    currentRowHeight = std::max( currentRowHeight, patchInfo.patch.sizeV0_ );

    if ( posX >= params.minimumImageWidth_ ) {
      posX = 0;
      posY += currentRowHeight;
      currentRowHeight = 0;
    }

    std::cout << "Patch packing info: u0=" << patchInfo.patch.u0_ << ", v0=" << patchInfo.patch.v0_
              << ", sizeU=" << patchInfo.patch.sizeU_ << ", sizeV=" << patchInfo.patch.sizeV_
              << ", numberOfRawPoints=" << patchInfo.patch.numberOfRawPoints_ << std::endl;
  }

  mapWidth_  = params.minimumImageWidth_;
  mapHeight_ = ( posY / 64 + 1 ) * 64;
}

void PCCGSPatchGenerator::sortPointsInPatchMorton( const PCCPointSet3 &source ) {
  auto &positions = source.getPositions();

  for ( auto &patchInfo : patches_ ) {
    auto  &rawPointsPatch  = patchInfo.patch;
    auto  &rawPointsSrcIdx = patchInfo.pointsIndicesInPatch;
    size_t numRawPoints    = rawPointsPatch.getNumberOfRawPoints();

    if ( numRawPoints != 0u ) {
      PCCPointSet3 rawPointsSet;
      rawPointsSet.resize( numRawPoints );
      for ( size_t i = 0; i < numRawPoints; i++ ) {
        size_t      pointIndex = patchInfo.pointsIndicesInPatch[i];
        const auto &pos        = positions[pointIndex];
        rawPointsSet[i]        = PCCPoint3D( pos.x(), pos.y(), pos.z() );
      }

      // Calculate Morton codes
      std::vector<std::pair<uint64_t, uint64_t>> mortonPoint;
      mortonPoint.resize( numRawPoints );
      for ( size_t i = 0; i < numRawPoints; ++i ) {
        mortonPoint[i].first  = mortonAddr( rawPointsSet[i], 0 );
        mortonPoint[i].second = i;
      }

      // Sort by Morton codes
      std::sort( mortonPoint.begin(), mortonPoint.end() );

      // Re-order indices
      auto tmpRawPointsSrcIdx = rawPointsSrcIdx;
      for ( size_t i = 0; i < numRawPoints; ++i ) {
        uint64_t idx          = mortonPoint[i].second;
        tmpRawPointsSrcIdx[i] = rawPointsSrcIdx[idx];
      }
      rawPointsSrcIdx = tmpRawPointsSrcIdx;
    }
  }
}

void PCCGSPatchGenerator::computePointPositionsIn2DMorton( GSEncoderPatchInformation    &patchInfo,
                                                           const PCCGSEncoderParameters &params ) {
  // sequential layout (arrangementMethod=0): X pixels, then Y pixels, then Z pixels
  size_t numberOfRawPoints = patchInfo.patch.getNumberOfRawPoints();
  for ( int comp = 0; comp < 3; comp++ ) { patchInfo.pointsPositionsIn2D[comp].resize( numberOfRawPoints ); }
  for ( size_t p = 0; p < numberOfRawPoints; ++p ) {
    for ( int comp = 0; comp < 3; comp++ ) {
      size_t offset                          = comp * numberOfRawPoints;
      size_t u                               = ( p + offset ) % patchInfo.patch.sizeU0_ + patchInfo.patch.u0_;
      size_t v                               = ( p + offset ) / patchInfo.patch.sizeU0_ + patchInfo.patch.v0_;
      patchInfo.pointsPositionsIn2D[comp][p] = { u, v };
    }
  }
}

GSEncoderPatchInformation PCCGSPatchGenerator::createPatchInfo( const PCCBox3D            &bbox,
                                                                const uint8_t              lodMask,
                                                                const std::vector<size_t> &pointIndices ) {
  GSEncoderPatchInformation patchInfo;
  patchInfo.patch.frameIndex_          = 0;
  patchInfo.patch.tileIndex_           = 0;
  patchInfo.patch.occupancyResolution_ = 1;
  patchInfo.patch.isPatchInAuxVideo_   = 0;
  patchInfo.patch.sizeU_               = 0;
  patchInfo.patch.sizeV_               = 0;
  patchInfo.patch.u0_                  = 0;
  patchInfo.patch.v0_                  = 0;
  patchInfo.patch.sizeV0_              = 0;
  patchInfo.patch.sizeU0_              = 0;
  patchInfo.patch.u1_                  = size_t( bbox.min_.x() );
  patchInfo.patch.v1_                  = size_t( bbox.min_.y() );
  patchInfo.patch.d1_                  = size_t( bbox.min_.z() );
  patchInfo.patch.occupancy_.resize( 0 );
  patchInfo.patch.setNumberOfRawPoints( pointIndices.size() );
  patchInfo.patch.setLodMask( lodMask );
  patchInfo.pointsIndicesInPatch   = pointIndices;
  patchInfo.patch.shBitdepthDelta_ = 0;
  return patchInfo;
}

static void findMinMaxInPatch( const PCCPointSet3 &source, GSEncoderPatchInformation &rawPatch ) {
  uint32_t min_x = std::numeric_limits<uint32_t>::max();
  uint32_t max_x = 0;
  uint32_t min_y = std::numeric_limits<uint32_t>::max();
  uint32_t max_y = 0;
  uint32_t min_z = std::numeric_limits<uint32_t>::max();
  uint32_t max_z = 0;

  auto update_min_max = [&]( uint32_t x, uint32_t y, uint32_t z ) {
    min_x = std::min( min_x, x );
    max_x = std::max( max_x, x );
    min_y = std::min( min_y, y );
    max_y = std::max( max_y, y );
    min_z = std::min( min_z, z );
    max_z = std::max( max_z, z );
  };

  for ( uint32_t i = 0; i < rawPatch.patch.getNumberOfRawPoints(); i++ ) {
    const PCCPoint3D &rawPoint = source[rawPatch.pointsIndicesInPatch[i]];
    update_min_max( rawPoint.x(), rawPoint.y(), rawPoint.z() );
  }
  rawPatch.m_mins[0] = min_x;
  rawPatch.m_mins[1] = min_y;
  rawPatch.m_mins[2] = min_z;
  rawPatch.m_maxs[0] = max_x;
  rawPatch.m_maxs[1] = max_y;
  rawPatch.m_maxs[2] = max_z;
}

static void findMinMaxIn2Patches( GSEncoderPatchInformation       &newPatch,
                                  const GSEncoderPatchInformation &rawPatch1,
                                  const GSEncoderPatchInformation &rawPatch2 ) {
  uint32_t min_x = ( rawPatch1.m_mins[0] < rawPatch2.m_mins[0] ) ? rawPatch1.m_mins[0] : rawPatch2.m_mins[0];
  uint32_t min_y = ( rawPatch1.m_mins[1] < rawPatch2.m_mins[1] ) ? rawPatch1.m_mins[1] : rawPatch2.m_mins[1];
  uint32_t min_z = ( rawPatch1.m_mins[2] < rawPatch2.m_mins[2] ) ? rawPatch1.m_mins[2] : rawPatch2.m_mins[2];

  uint32_t max_x = ( rawPatch1.m_maxs[0] > rawPatch2.m_maxs[0] ) ? rawPatch1.m_maxs[0] : rawPatch2.m_maxs[0];
  uint32_t max_y = ( rawPatch1.m_maxs[1] > rawPatch2.m_maxs[1] ) ? rawPatch1.m_maxs[1] : rawPatch2.m_maxs[1];
  uint32_t max_z = ( rawPatch1.m_maxs[2] > rawPatch2.m_maxs[2] ) ? rawPatch1.m_maxs[2] : rawPatch2.m_maxs[2];

  newPatch.m_mins[0] = min_x;
  newPatch.m_mins[1] = min_y;
  newPatch.m_mins[2] = min_z;
  newPatch.m_maxs[0] = max_x;
  newPatch.m_maxs[1] = max_y;
  newPatch.m_maxs[2] = max_z;
}

static bool isMergeFeasible( const GSEncoderPatchInformation &rawPatch1,
                             const GSEncoderPatchInformation &rawPatch2,
                             uint32_t                         boxSize,
                             uint32_t                         coordResolution,
                             PCCPoint3D                      &boxCoord /*[out]*/ ) {
  uint32_t min_x = ( rawPatch1.m_mins[0] < rawPatch2.m_mins[0] ) ? rawPatch1.m_mins[0] : rawPatch2.m_mins[0];
  uint32_t min_y = ( rawPatch1.m_mins[1] < rawPatch2.m_mins[1] ) ? rawPatch1.m_mins[1] : rawPatch2.m_mins[1];
  uint32_t min_z = ( rawPatch1.m_mins[2] < rawPatch2.m_mins[2] ) ? rawPatch1.m_mins[2] : rawPatch2.m_mins[2];

  uint32_t max_x = ( rawPatch1.m_maxs[0] > rawPatch2.m_maxs[0] ) ? rawPatch1.m_maxs[0] : rawPatch2.m_maxs[0];
  uint32_t max_y = ( rawPatch1.m_maxs[1] > rawPatch2.m_maxs[1] ) ? rawPatch1.m_maxs[1] : rawPatch2.m_maxs[1];
  uint32_t max_z = ( rawPatch1.m_maxs[2] > rawPatch2.m_maxs[2] ) ? rawPatch1.m_maxs[2] : rawPatch2.m_maxs[2];

  // shift min_x/y/z by 'coordPrecision' units
  const uint32_t coordResolutionM1 = coordResolution - 1;
  min_x                            = ( min_x & coordResolutionM1 ) ? ( min_x - ( min_x & coordResolutionM1 ) ) : min_x;
  min_y                            = ( min_y & coordResolutionM1 ) ? ( min_y - ( min_y & coordResolutionM1 ) ) : min_y;
  min_z                            = ( min_z & coordResolutionM1 ) ? ( min_z - ( min_z & coordResolutionM1 ) ) : min_z;

  boxCoord.x() = min_x;
  boxCoord.y() = min_y;
  boxCoord.z() = min_z;

  // Calculate the width, height, and depth of AABB
  size_t width  = (size_t)max_x - (size_t)min_x;
  size_t height = (size_t)max_y - (size_t)min_y;
  size_t depth  = (size_t)max_z - (size_t)min_z;

  // All dimensions of the AABB must be less than or equal to L(boxSize).
  return ( width < boxSize ) && ( height < boxSize ) && ( depth < boxSize ) &&
         rawPatch1.patch.getLodMask() == rawPatch2.patch.getLodMask();
}

static void mergeTwoPatches( const GSEncoderPatchInformation &p1,
                             const GSEncoderPatchInformation &p2,
                             uint32_t                         boxSize,
                             PCCPoint3D                      &newBoxCoord,
                             GSEncoderPatchInformation       &mergedPatch /*[out]*/ ) {
  mergedPatch.patch.frameIndex_          = p1.patch.frameIndex_;
  mergedPatch.patch.occupancyResolution_ = p1.patch.occupancyResolution_;
  mergedPatch.patch.isPatchInAuxVideo_   = p1.patch.isPatchInAuxVideo_;
  mergedPatch.patch.sizeU_               = 0;
  mergedPatch.patch.sizeV_               = 0;
  mergedPatch.patch.u0_                  = 0;
  mergedPatch.patch.v0_                  = 0;
  mergedPatch.patch.sizeV0_              = 0;
  mergedPatch.patch.sizeU0_              = 0;

  // 1) merge point indices
  mergedPatch.pointsIndicesInPatch.reserve( p1.patch.numberOfRawPoints_ + p2.patch.numberOfRawPoints_ );

  mergedPatch.pointsIndicesInPatch.insert( mergedPatch.pointsIndicesInPatch.end(), p1.pointsIndicesInPatch.begin(),
                                           p1.pointsIndicesInPatch.end() );
  mergedPatch.pointsIndicesInPatch.insert( mergedPatch.pointsIndicesInPatch.end(), p2.pointsIndicesInPatch.begin(),
                                           p2.pointsIndicesInPatch.end() );

  // 2) set AABB coordinates from merged patch
  mergedPatch.patch.u1_ = size_t( newBoxCoord.x() );
  mergedPatch.patch.v1_ = size_t( newBoxCoord.y() );
  mergedPatch.patch.d1_ = size_t( newBoxCoord.z() );
  mergedPatch.patch.occupancy_.resize( 0 );
  mergedPatch.patch.setNumberOfRawPoints( mergedPatch.pointsIndicesInPatch.size() );
  mergedPatch.patch.shBitdepthDelta_ = p1.patch.shBitdepthDelta_;

  mergedPatch.patch.setLodMask( p1.patch.getLodMask() );

  // 3) find new min/max
  findMinMaxIn2Patches( mergedPatch, p1, p2 );
}

uint32_t PCCGSPatchGenerator::mergePatchesByAABB( const PCCPointSet3                     &source,
                                                  std::vector<GSEncoderPatchInformation> &RawPatches,
                                                  uint32_t                                patchSize,
                                                  uint32_t                                coordResolution ) {
  bool     wasMerged             = true;
  int      mergePass             = 0;
  uint32_t numMergedPatches      = 0;
  uint32_t totalNumMergedPatches = 0;

  // 1) find min/max position of each patch
  for ( auto &rawPatch : RawPatches ) { findMinMaxInPatch( source, rawPatch ); }

  std::vector<GSEncoderPatchInformation> currPatches = RawPatches;
  std::vector<bool>                      mergedFlags( currPatches.size(), false );

  std::vector<GSEncoderPatchInformation> nextPatches;

  // 2) Iteration until merge is not possible
  while ( wasMerged && ( mergePass < 2 ) ) {
    wasMerged = false;
    mergePass++;
    mergedFlags.clear();
    mergedFlags.resize( currPatches.size(), false );
    nextPatches.clear();
    nextPatches.reserve( currPatches.size() );

    uint32_t numMergedPatches = 0;
    std::cout << "--- Merge trial begin " << mergePass << " ---" << std::endl;

    for ( size_t i = 0; i < currPatches.size(); ++i ) {
      if ( mergedFlags[i] ) continue;

      GSEncoderPatchInformation &P_A    = currPatches[i];
      size_t                     best_j = (size_t)-1;
      PCCPoint3D                 newBoxCoord;

      for ( size_t j = i + 1; j < currPatches.size(); ++j ) {
        if ( mergedFlags[j] ) continue;

        const GSEncoderPatchInformation &P_B = currPatches[j];
        if ( P_A.patch.shBitdepthDelta_ != P_B.patch.shBitdepthDelta_ ) continue;

        // Integration Probability Check
        if ( isMergeFeasible( P_A, P_B, patchSize, coordResolution, newBoxCoord /*[out]*/ ) ) {
          // P_B can be integrated with P_A.
          best_j = j;
          break;  // find the first integrable patch, merge immediately
        }
      }

      if ( best_j != (size_t)-1 ) {  // merge success
        numMergedPatches++;
        const GSEncoderPatchInformation &P_B = currPatches[best_j];
        GSEncoderPatchInformation        P_New;
        mergeTwoPatches( P_A, P_B, patchSize, newBoxCoord, P_New /*[out]*/ );
        nextPatches.push_back( P_New );
        mergedFlags[i]      = true;
        mergedFlags[best_j] = true;
        wasMerged           = true;

      } else {
        // No integrable patches found. Keep the current patch intact.
        nextPatches.push_back( P_A );
      }
    }
    if ( numMergedPatches ) {
      currPatches = std::move( nextPatches );
      totalNumMergedPatches += numMergedPatches;
    }
    std::cout << "--- Merge trial end : " << mergePass << ": " << numMergedPatches << " ---" << std::endl;
  }

  if ( totalNumMergedPatches ) { RawPatches = std::move( currPatches ); }
  std::cout << "--- Total num of merged patches : " << totalNumMergedPatches << " ---" << std::endl;

  return totalNumMergedPatches;
}

std::vector<GSEncoderPatchInformation> PCCGSPatchGenerator::splitPatchesAdaptiveQuantization(
    const PCCPointSet3                           &source,
    const std::vector<GSEncoderPatchInformation> &patches ) {
  size_t maxQuantizationGroupId = source.getMaxQuantizationGroupId();
  if ( !source.hasQuantizationGroupIds() || maxQuantizationGroupId == 0 ) { return patches; }

  const auto &quantizationGroupIds = source.getQuantizationGroupIds();

  // for each group, store list of patches
  std::vector<std::vector<std::vector<size_t>>> perGroupPointsIndicesInPatch( maxQuantizationGroupId + 1 );
  std::vector<std::vector<PCCVector3<size_t>>>  perGroupPatchUVDs( maxQuantizationGroupId + 1 );
  std::vector<std::vector<uint8_t>>             perGroupLodMasks( maxQuantizationGroupId + 1 );

  std::cout << "Split patches with adaptive quantization." << std::endl;
  for ( const auto &patchInfo : patches ) {
    PCCVector3<size_t> rawPatchUVD( patchInfo.patch.u1_, patchInfo.patch.v1_, patchInfo.patch.d1_ );
    const auto        &rawPointsBBox = patchInfo.pointsIndicesInPatch;
    for ( size_t g = 0; g <= maxQuantizationGroupId; ++g ) {
      perGroupPointsIndicesInPatch[g].emplace_back();
      auto &pointsIndicesInPatch = perGroupPointsIndicesInPatch[g].back();
      // Count points relevant for this group and save their indices
      for ( auto rawPointIndex : rawPointsBBox ) {
        auto quantizationGroupId = quantizationGroupIds[rawPointIndex];
        if ( quantizationGroupId == g ) { pointsIndicesInPatch.push_back( rawPointIndex ); }
      }
      if ( pointsIndicesInPatch.size() == 0 ) {
        perGroupPointsIndicesInPatch[g].pop_back();
        continue;  // Don't create empty patch
      }
      perGroupPatchUVDs[g].push_back( rawPatchUVD );
      perGroupLodMasks[g].push_back( patchInfo.patch.getLodMask() );
    }
  }
  std::vector<GSEncoderPatchInformation> splitPatches;
  splitPatches.reserve( patches.size() * ( maxQuantizationGroupId + 1 ) );
  // now we have per group: a list of patches with the point indices corresponding to them
  for ( size_t g = 0; g <= maxQuantizationGroupId; ++g ) {
    auto &perPatchSrcIdx = perGroupPointsIndicesInPatch[g];
    // iterate over patches (within group)
    for ( size_t p = 0; p < perPatchSrcIdx.size(); ++p ) {
      PCCVector3<size_t> &rawPatchUVD = perGroupPatchUVDs[g][p];
      PCCBox3D            bbox;
      for ( int j = 0; j < 3; j++ ) {
        bbox.min_[j] = rawPatchUVD[j];  // NOTE: bbox.max is unused
      }
      const auto               &rawPointsBBox = perPatchSrcIdx[p];
      GSEncoderPatchInformation patchInfo     = createPatchInfo( bbox, perGroupLodMasks[g][p], rawPointsBBox );
      patchInfo.patch.shBitdepthDelta_        = source.getQuantizationGroupBitDepthDelta( g );
      splitPatches.push_back( patchInfo );
    }
  }
  // Keep the patches of each LoD level contiguous, as the input patches are.
  std::stable_sort( splitPatches.begin(), splitPatches.end(),
                    []( const GSEncoderPatchInformation &lhs, const GSEncoderPatchInformation &rhs ) {
                      return lhs.patch.getLodMask() < rhs.patch.getLodMask();
                    } );
  return splitPatches;
}
