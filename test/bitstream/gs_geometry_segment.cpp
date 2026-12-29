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
#include "PCCContext.h"
#include "PCCCodec.h"
#include "PCCBitstream.h"
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

#define private public
#include "PCCGSMapGenerator.h"
#include "PCCBitstreamReader.h"
#include "PCCBitstreamWriter.h"
#undef private

using namespace pcc;

static bool check( bool condition, const char *message ) {
  if ( !condition ) std::cerr << message << std::endl;
  return condition;
}

static bool testBuilder( uint64_t size, bool enabled ) {
  PCCHighLevelSyntax hls;
  hls.allocateAtlasHLS( 1 );
  PCCGSEncoderParameters  params;
  PCCAdaptationParameters adaptation;
  adaptation.enableGeometryPrediction_     = enabled;
  adaptation.geometryPredictionSegmentVal_ = size;
  PCCGSHlsBuilder builder;
  builder.replaceAtlasAapsHls( hls, params, adaptation );
  auto &gsgp = hls.getAtlasAdaptationParameterSet( 1 ).getAapsVpccGsExtension().getGsGeometryPrediction();
  if ( !check( gsgp.getGeometryPredictionEnableFlag() == enabled &&
                   gsgp.getGeometryPredictionSegmentVal() == ( enabled ? size - 1 : 0 ),
               "Builder signalled the wrong segment size" ) )
    return false;
  PCCBitstream bits;
  PCCBitstreamWriter::gsGeometryPrediction( bits, gsgp );
  bits.write( 22, 5 );
  bits.beginning();
  GsGeometryPrediction decoded;
  PCCBitstreamReader::gsGeometryPrediction( bits, decoded );
  return check( decoded.getGeometryPredictionEnableFlag() == enabled &&
                    decoded.getGeometryPredictionSegmentVal() == ( enabled ? size - 1 : 0 ) && bits.read( 5 ) == 22,
                "Segment syntax round trip failed" );
}

static bool testInvalidSize() {
  PCCHighLevelSyntax hls;
  hls.allocateAtlasHLS( 1 );
  PCCGSEncoderParameters  params;
  PCCAdaptationParameters adaptation;
  adaptation.enableGeometryPrediction_ = true;
  PCCGSHlsBuilder builder;
  for ( uint64_t size : { uint64_t( 0 ), uint64_t( std::numeric_limits<uint32_t>::max() ) + 1 } ) {
    adaptation.geometryPredictionSegmentVal_ = size;
    try {
      builder.replaceAtlasAapsHls( hls, params, adaptation );
      return check( false, "Invalid builder segment size was accepted" );
    } catch ( const std::invalid_argument & ) {}
  }
  PCCGSMapGenerator                      generator;
  PCCPointSet3                           source;
  std::vector<GSEncoderPatchInformation> patches;
  PCCVideoFrame                          image;
  params.enableGeometryPrediction_     = true;
  params.geometryPredictionSegmentVal_ = 0;
  try {
    generator.generateGeometryMap( source, patches, image, params );
    return check( false, "Zero segment size was accepted by map generator" );
  } catch ( const std::invalid_argument & ) {}
  return true;
}

static bool testZeroShTransformGuard() {
  for ( bool quantization : { false, true } ) {
    PCCHighLevelSyntax hls;
    hls.allocateAtlasHLS( 1 );
    PCCGSEncoderParameters  params;
    PCCAdaptationParameters adaptation;
    adaptation.gsdTransform2dPresentFlag_ = true;
    adaptation.enableShQuantization_      = quantization;
    adaptation.shCoefficientCount_        = 0;
    PCCGSHlsBuilder builder;
    try {
      builder.replaceAtlasAapsHls( hls, params, adaptation );
      return check( false, "SH transform with zero signaled coefficients was accepted" );
    } catch ( const std::invalid_argument &error ) {
      if ( !check( std::string( error.what() )
                           .find( "gsdTransform2dPresentFlag requires a nonzero signaled SH coefficient count" ) !=
                       std::string::npos,
                   "SH transform rejection did not describe the invalid setting" ) )
        return false;
    }
  }

  for ( bool transform : { false, true } ) {
    PCCHighLevelSyntax hls;
    hls.allocateAtlasHLS( 1 );
    PCCGSEncoderParameters  params;
    PCCAdaptationParameters adaptation;
    adaptation.gsdTransform2dPresentFlag_ = transform;
    adaptation.enableShQuantization_      = transform;
    adaptation.shCoefficientCount_        = 1;
    adaptation.shTrTypeCol_.assign( kMaxShCoefficientCount, 0 );
    PCCGSHlsBuilder builder;
    builder.replaceAtlasAapsHls( hls, params, adaptation );
    auto &ext = hls.getAtlasAdaptationParameterSet( 1 ).getAapsVpccGsExtension();
    if ( !check( ext.getTransform2DPresentFlag() == transform && ext.getGsDequantization().getShNumLvl() == 1u,
                 "Valid SH transform or coefficient count changed" ) )
      return false;
  }
  return true;
}

static bool testShBands() {
  for ( size_t count : { 0u, 1u, 2u, 4u, 5u, 9u, 10u, 15u, 16u } ) {
    for ( int mode : { 0, 1, 2 } ) {
      const bool         quantization = mode != 0;
      PCCHighLevelSyntax hls;
      hls.allocateAtlasHLS( 1 );
      PCCGSEncoderParameters  params;
      PCCAdaptationParameters adaptation;
      adaptation.shCoefficientCount_             = count;
      adaptation.enableShQuantization_           = quantization;
      adaptation.enableShNonUniformQuantization_ = mode == 2 && count != 0;
      for ( size_t i = 0; i < count; ++i ) {
        for ( size_t c = 0; c < 3; ++c ) {
          adaptation.computedShMin_[i][c] = -static_cast<double>( 3 * i + c + 1 );
          adaptation.computedShMax_[i][c] = static_cast<double>( 3 * i + c + 1 );
          if ( mode == 2 ) {
            adaptation.shNumRegionsMinus1_.push_back( 1 );
            adaptation.shTransitionPoints_.push_back( 3 * i + c + 1 );
            adaptation.shStepSizes_.push_back( 3 * i + c + 0.5 );
            adaptation.shStepSizes_.push_back( -1 );
          }
        }
      }
      PCCGSHlsBuilder builder;
      builder.replaceAtlasAapsHls( hls, params, adaptation );
      auto        &source = hls.getAtlasAdaptationParameterSet( 1 ).getAapsVpccGsExtension();
      PCCBitstream bits;
      PCCBitstreamWriter::aapsVpccGsExtension( bits, source );
      bits.write( 22, 5 );
      bits.beginning();
      AapsVpccGsExtension decoded;
      PCCBitstreamReader::aapsVpccGsExtension( bits, decoded, true );
      auto  &bands     = decoded.getGsDequantization();
      size_t remaining = count;
      size_t component = 0;
      size_t band      = 0;
      while ( remaining != 0 ) {
        const size_t coeffs = std::min( remaining, 2 * band + 1 );
        if ( !check( band < bands.getShNumLvl() && bands.getShNumChan( band ) == 3 * coeffs,
                     "Incorrect SH band count or channel count" ) )
          return false;
        for ( size_t c = 0; c < 3 * coeffs; ++c, ++component ) {
          if ( quantization && !check( bands.getMinSh( band, c ) == -static_cast<float>( component + 1 ) &&
                                           bands.getMaxSh( band, c ) == static_cast<float>( component + 1 ),
                                       "SH band parameters lost component order" ) )
            return false;
          if ( mode == 2 && !check( bands.getNumQuantRegionsMinus1( band, c ) == 1 &&
                                        bands.getQuantRegionTransitionPoint( band, c, 0 ) == component + 1 &&
                                        bands.getRegionStepSize( band, c, 0 ) == component + 0.5f,
                                    "SH nonuniform quantization parameters lost component order" ) )
            return false;
        }
        remaining -= coeffs;
        ++band;
      }
      if ( !check( bands.getShNumLvl() == band && bits.read( 5 ) == 22, "SH band syntax round trip failed" ) )
        return false;
    }
  }
  return true;
}

static bool testKltSignaling() {
  PCCPointSetGS cloud;
  cloud.addSphericalHarmonics();
  cloud.resize( 8 );
  cloud.setSphericalHarmonicsCount( 2 );
  for ( size_t p = 0; p < cloud.getPointCount(); ++p ) {
    for ( size_t c = 0; c < 3; ++c ) {
      cloud.getSphericalHarmonic( p )[1][c] = static_cast<float>( std::sin( ( p + 1 ) * ( c + 1 ) ) + 0.1 * p * c );
    }
  }
  const PCCPointSetGS     original = cloud;
  PCCAdaptationParameters adaptationParams;
  adaptationParams.gsdTransform2dPresentFlag_ = true;
  adaptationParams.shCoefficientCount_        = 2;
  adaptationParams.shTrGrpRow_                = { { 1 } };
  adaptationParams.shKltFlag_                 = { 1 };
  adaptationParams.shTrTypeRow_               = { 0 };
  adaptationParams.shTrTypeCol_.assign( kMaxShCoefficientCount, 0 );
  PCCAdaptation adaptation;
  if ( !check( adaptation.sphericalHarmonicsTransform2D( cloud, adaptationParams ), "Forward KLT failed" ) )
    return false;

  PCCHighLevelSyntax hls;
  hls.allocateAtlasHLS( 1 );
  PCCGSEncoderParameters encoderParams;
  PCCGSHlsBuilder        builder;
  builder.replaceAtlasAapsHls( hls, encoderParams, adaptationParams );
  auto        &ext       = hls.getAtlasAdaptationParameterSet( 1 ).getAapsVpccGsExtension();
  auto        &transform = ext.getGs2DTransform();
  PCCBitstream bits;
  PCCBitstreamWriter::gs2DTransform( bits, transform, ext.getGsShProperty(), 2 );
  bits.write( 22, 5 );
  bits.beginning();
  if ( !check( bits.read( 2 ) == 1 && bits.read( 1 ) == 0 && bits.read( 4 ) == 0 && bits.read( 4 ) == 1 &&
                   bits.read( 1 ) == 1,
               "KLT syntax header mismatch" ) )
    return false;
  float matrix[3][3];
  for ( int y = 0; y < 3; ++y ) {
    for ( int x = 0; x < 3; ++x ) {
      matrix[y][x] = bits.readFloat();
      if ( !check( matrix[y][x] == static_cast<float>( adaptationParams.shKltParams_[0].eigvec[x][y] ),
                   "Builder signaled the wrong inverse KLT coefficient" ) )
        return false;
    }
  }
  float sigma[3], mean[3];
  for ( int y = 0; y < 3; ++y ) {
    sigma[y] = bits.readFloat();
    mean[y]  = bits.readFloat();
  }
  if ( !check( bits.read( 3 ) == 0 && bits.read( 5 ) == 22, "KLT syntax alignment mismatch" ) ) return false;
  for ( size_t p = 0; p < cloud.getPointCount(); ++p ) {
    for ( size_t y = 0; y < 3; ++y ) {
      double reconstructed = 0;
      for ( size_t x = 0; x < 3; ++x ) { reconstructed += matrix[y][x] * cloud.getSphericalHarmonic( p )[1][x]; }
      reconstructed = reconstructed * sigma[y] + mean[y];
      if ( !check( std::fabs( reconstructed - original.getSphericalHarmonic( p )[1][y] ) < 0.00001,
                   "Signaled KLT does not reconstruct according to FDIS" ) )
        return false;
    }
  }
  return true;
}

static bool testAdaptivePcaGrouping() {
  for ( size_t count : { 4u, 5u, 16u } ) {
    for ( bool dc : { false, true } ) {
      for ( int mode : { 0, 1, 2, 3 } ) {
        PCCPointSetGS cloud;
        cloud.addSphericalHarmonics();
        cloud.resize( 64 );
        cloud.setSphericalHarmonicsCount( count );
        for ( size_t p = 0; p < cloud.getPointCount(); ++p ) {
          for ( size_t l = 0; l < count; ++l ) {
            for ( size_t c = 0; c < 3; ++c ) {
              size_t bits   = p & ( mode == 1 ? 1 : 3 * l + ( c == 1 ? 0 : c ) + 1 );
              int    parity = 0;
              while ( bits ) {
                parity ^= bits & 1;
                bits >>= 1;
              }
              cloud.getSphericalHarmonic( p )[l][c] =
                  ( parity ? -1.0f : 1.0f ) * ( mode == 2 ? 0.01f : 0.25f + 0.001f * ( 3 * l + c ) );
            }
          }
        }
        const PCCPointSetGS     original = cloud;
        PCCAdaptationParameters params;
        params.gsdTransform2dPresentFlag_      = true;
        params.dataAdaptiveShTransformEnabled_ = true;
        params.adaptivePcaEnabled_             = mode != 3;
        params.gsdPcaDcFlag_                   = dc;
        params.shCoefficientCount_             = count;
        params.enableShQuantization_           = false;
        params.shExplicitMappingFlag_          = false;
        PCCAdaptation adaptation;
        adaptation.initializeShTransformParams( params );
        if ( mode == 0 && !check( adaptation.computeGroupCorr( cloud ) < 0.5, "PCA fixture is not low-correlation" ) )
          return false;
        if ( count == 16 && mode == 1 &&
             !check( adaptation.computeGroupCorr( cloud ) >= 0.5, "PCA fixture is not high-correlation" ) )
          return false;
        auto expectedGroups = params.shTrGrpRow_;
        if ( mode == 2 ) {
          expectedGroups = dc ? std::vector<std::vector<int>>{ { 0 } } : std::vector<std::vector<int>>{};
        } else if ( count == 4 && mode != 3 ) {
          expectedGroups = { { 1, 2, 3 } };
          if ( dc ) expectedGroups.push_back( { 0 } );
        }
        if ( !check( adaptation.sphericalHarmonicsTransform( cloud, params ), "Adaptive PCA transform failed" ) ||
             !check( params.shTrGrpRow_ == expectedGroups, "Adaptive PCA selected the wrong groups" ) )
          return false;

        PCCHighLevelSyntax hls;
        hls.allocateAtlasHLS( 1 );
        PCCGSEncoderParameters encoderParams;
        PCCGSHlsBuilder        builder;
        builder.replaceAtlasAapsHls( hls, encoderParams, params );
        auto        &source = hls.getAtlasAdaptationParameterSet( 1 ).getAapsVpccGsExtension();
        PCCBitstream bits;
        PCCBitstreamWriter::aapsVpccGsExtension( bits, source );
        bits.write( 22, 5 );
        bits.beginning();
        AapsVpccGsExtension decoded;
        PCCBitstreamReader::aapsVpccGsExtension( bits, decoded, true );
        auto &tr = decoded.getGs2DTransform();
        if ( !check( tr.getTrRowNumGroups() == expectedGroups.size(), "Wrong number of signaled PCA groups" ) )
          return false;
        for ( size_t g = 0; g < expectedGroups.size(); ++g ) {
          if ( !check( tr.getRowTrSizeMinus1( g ) + 1 == expectedGroups[g].size() &&
                           tr.getRowTrSizeMinus1( g ) < kMaxGsShTransformGroupSize,
                       "Nonconforming signaled PCA group size" ) )
            return false;
          for ( size_t j = 0; j < expectedGroups[g].size(); ++j ) {
            if ( !check( tr.getTrRowGroupIdx( g, j ) == expectedGroups[g][j], "Incorrect signaled PCA group" ) )
              return false;
          }
        }
        if ( mode == 0 && count > 4 ) {
          for ( bool explicitMapping : { false, true } ) {
            PCCAdaptationParameters reduced     = params;
            reduced.enableShDimensionReduction_ = true;
            reduced.shExplicitMappingFlag_      = explicitMapping;
            adaptation.computeDimensionReductionParams( cloud, reduced );
            const auto retained                = adaptation.buildRetainedMap( reduced );
            reduced.shTotalRetainedComponents_ = retained.size();
            for ( size_t i = 0; i < retained.size(); ++i ) {
              reduced.shMappingTable_[i] = 3 * retained[i].first + retained[i].second;
            }
            if ( !check( retained.size() < 3 * count, "PCA fixture did not reduce any dimensions" ) ) return false;
            PCCHighLevelSyntax reducedHls;
            reducedHls.allocateAtlasHLS( 1 );
            PCCGSHlsBuilder reducedBuilder;
            reducedBuilder.replaceAtlasAapsHls( reducedHls, encoderParams, reduced );
            auto        &reducedSource = reducedHls.getAtlasAdaptationParameterSet( 1 ).getAapsVpccGsExtension();
            PCCBitstream reducedBits;
            PCCBitstreamWriter::aapsVpccGsExtension( reducedBits, reducedSource );
            reducedBits.write( 22, 5 );
            reducedBits.beginning();
            AapsVpccGsExtension reducedDecoded;
            PCCBitstreamReader::aapsVpccGsExtension( reducedBits, reducedDecoded, true );
            auto &reducedTr  = reducedDecoded.getGs2DTransform();
            auto &shProperty = reducedDecoded.getGsShProperty();
            if ( !check( reducedTr.getDimensionReductionEnableFlag() &&
                             reducedTr.getTrRowNumGroups() == expectedGroups.size() &&
                             shProperty.getShExplicitMappingFlag() == explicitMapping,
                         "Reduced PCA group signaling failed" ) )
              return false;
            if ( explicitMapping ) {
              if ( !check( shProperty.getTotalCodedComponentsMinus1() + 1 == retained.size(),
                           "Reduced PCA mapping size changed in the bitstream" ) )
                return false;
              for ( size_t i = 0; i < retained.size(); ++i ) {
                if ( !check( shProperty.getShMappingTable( i ) == reduced.shMappingTable_[i],
                             "Reduced PCA mapping changed in the bitstream" ) )
                  return false;
              }
            }
            for ( size_t g = 0; g < expectedGroups.size(); ++g ) {
              if ( !check( reducedTr.getRowTrSizeMinus1( g ) + 1 == expectedGroups[g].size() &&
                               reducedTr.getNumOfRetainComponentsMinus1( g ) + 1 == reduced.shNumRetainComponents_[g],
                           "Reduced PCA group dimensions changed in the bitstream" ) )
                return false;
            }
            if ( !check( reducedBits.read( 5 ) == 22, "Reduced PCA syntax alignment mismatch" ) ) return false;
          }
        }
        if ( !check( bits.read( 5 ) == 22, "Adaptive PCA syntax alignment mismatch" ) ||
             !check( adaptation.sphericalHarmonicsInvTransform( cloud, params ), "Inverse adaptive PCA failed" ) )
          return false;
        for ( size_t p = 0; p < cloud.getPointCount(); ++p ) {
          for ( size_t l = 0; l < count; ++l ) {
            for ( size_t c = 0; c < 3; ++c ) {
              if ( !check( std::fabs( cloud.getSphericalHarmonic( p )[l][c] -
                                      original.getSphericalHarmonic( p )[l][c] ) < 0.0001,
                           "Adaptive PCA round trip failed" ) )
                return false;
            }
          }
        }
      }
    }
  }
  return true;
}

static bool testInvalidShTransformGroup() {
  for ( const auto &group : std::vector<std::vector<int>>{ {}, { 1, 2, 3, 4 } } ) {
    PCCHighLevelSyntax hls;
    hls.allocateAtlasHLS( 1 );
    PCCGSEncoderParameters  params;
    PCCAdaptationParameters adaptation;
    adaptation.gsdTransform2dPresentFlag_ = true;
    adaptation.shCoefficientCount_        = 5;
    adaptation.shTrGrpRow_                = { group };
    PCCGSHlsBuilder builder;
    try {
      builder.replaceAtlasAapsHls( hls, params, adaptation );
      return check( false, "Invalid SH transform group was accepted" );
    } catch ( const std::invalid_argument &error ) {
      if ( !check( std::string( error.what() ).find( "1 to 3 coefficients" ) != std::string::npos,
                   "Invalid SH transform group diagnostic missing" ) )
        return false;
    }
  }
  return true;
}

static bool testEncoderMap( uint16_t size ) {
  const size_t count = 257;
  PCCPointSet3 source;
  source.resize( count );
  std::vector<GSEncoderPatchInformation> patches( 1 );
  auto                                  &patch = patches[0];
  patch.patch.u1_ = patch.patch.v1_ = patch.patch.d1_ = 0;
  patch.patch.setNumberOfRawPoints( count );
  for ( size_t p = 0; p < count; ++p ) {
    source[p] = PCCPoint3D( ( 10 + p % size ) % 256, ( 11 + p % size ) % 256, ( 12 + p % size ) % 256 );
    patch.pointsIndicesInPatch.push_back( p );
    for ( size_t k = 0; k < 3; ++k ) patch.pointsPositionsIn2D[k].push_back( { p, k } );
  }
  PCCVideoFrame image;
  image.resize( count, 3, PCCCOLORFORMAT::YUV444 );
  PCCGSEncoderParameters params;
  params.geometryBitDepth2D_           = 8;
  params.enableGeometryPrediction_     = true;
  params.geometryPredictionSegmentVal_ = size;
  PCCGSMapGenerator generator;
  generator.generateGeometryMap( source, patches, image, params );
  for ( size_t p = 0; p < count; ++p ) {
    for ( size_t k = 0; k < 3; ++k ) {
      if ( !check( image.getValue( 0, p, k ) == ( p % size == 0 ? 10 + k : 129 ),
                   "Encoder map prediction used the wrong segment size" ) )
        return false;
    }
  }
  return true;
}

static bool testReconstruction( uint32_t codedSize, uint32_t method, size_t count ) {
  const uint64_t size = uint64_t( codedSize ) + 1;
  PCCContext     context;
  context.resizeAtlas( 1 );
  context.setAtlasIndex( 0 );
  context.allocateAtlasHLS( 1 );
  context.addAtlasSequenceParameterSet( 0 ).setGeometry2dBitdepthMinus1( 7 );
  context.addAtlasFrameParameterSet( 0 ).setAtlasSequenceParameterSetId( 0 );
  auto &ext = context.addAtlasAdaptationParameterSet( 0 ).getAapsVpccGsExtension();
  ext.setRawPatchDataArrangementMethod( method );
  ext.getGsGeometryPrediction().setGeometryPredictionEnableFlag( true );
  ext.getGsGeometryPrediction().setGeometryPredictionSegmentVal( codedSize );
  auto &header = context.addAtlasTileLayer( 0, 0 ).getHeader();
  header.setAtlasAdaptationParameterSetId( 0 );
  header.setAtlasFrameParameterSetId( 0 );

  context.getVideoGeometryMultiple().resize( 1 );
  auto &video = context.getVideoGeometryMultiple( 0 );
  video.resize( 1 );
  auto &image = video.getFrame( 0 );
  image.resize( count, 3, PCCCOLORFORMAT::YUV444 );
  for ( size_t p = 0; p < count; ++p ) {
    for ( size_t k = 0; k < 3; ++k ) {
      image.setValue( 0, p, k, p % size == 0 ? uint16_t( 10 + k ) : uint16_t( 129 ) );
    }
  }

  PCCFrameContext tile;
  tile.setLeftTopXInFrame( 0 );
  tile.setLeftTopYInFrame( 0 );
  tile.setNumberOfRawPointsPatches( 1 );
  tile.getRawPointsPatches().resize( 1 );
  auto &patch = tile.getRawPointsPatch( 0 );
  patch.u0_ = patch.v0_ = patch.u1_ = patch.v1_ = patch.d1_ = 0;
  patch.occupancyResolution_                                = 1;
  patch.sizeU0_                                             = count;
  patch.sizeV0_                                             = 3;
  patch.setNumberOfRawPoints( count );

  PCCPointSet3 points;
  PCCCodec     codec;
  codec.generateRawPointsGeometryfromVideoRecGS( context, tile, 0, points );
  context.getVideoGeometryMultiple().clear();
  if ( !check( points.getPointCount() == count, "Wrong reconstructed point count" ) ) return false;
  for ( size_t p = 0; p < count; ++p ) {
    for ( size_t k = 0; k < 3; ++k ) {
      if ( !check( points[p][k] == ( 10 + k + p % size ) % 256, "Wrong segment boundary reconstruction" ) )
        return false;
    }
  }
  return true;
}

int main() {
  if ( !testBuilder( 1, true ) || !testBuilder( 256, true ) || !testBuilder( 65536, true ) ||
       !testBuilder( 65537, true ) || !testBuilder( 0, false ) || !testInvalidSize() || !testZeroShTransformGuard() ||
       !testShBands() || !testKltSignaling() || !testAdaptivePcaGrouping() || !testInvalidShTransformGroup() ||
       !testEncoderMap( 1 ) || !testEncoderMap( 256 ) )
    return 1;
  for ( uint32_t method : { 0u, 1u } ) {
    if ( !testReconstruction( 0, method, 3 ) || !testReconstruction( 1, method, 5 ) ||
         !testReconstruction( 255, method, 257 ) || !testReconstruction( 65535, method, 65537 ) ||
         !testReconstruction( 65536, method, 65538 ) )
      return 1;
  }
  return 0;
}
