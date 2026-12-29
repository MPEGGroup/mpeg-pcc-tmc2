/* The copyright in this software is being made available under the BSD
 * License, included below. This software may be subject to other third party
 * and contributor rights, including patent rights, and no such rights are
 * granted under this license.
 *
 * Copyright (c) 2010-2025, ISO/IEC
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
#include "PCCAdaptation.h"
#include "PCCHighLevelSyntax.h"
#include "PCCDecoderParameters.h"
#include "PCCCodec.h"
#include "PCCContext.h"
#include "PCCGroupOfFrames.h"
#include "PCCPatch.h"

#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>

#define private public
#include "PCCDecoder.h"
#undef private

using namespace pcc;

static bool check( bool condition, const char *message ) {
  if ( !condition ) std::cerr << message << std::endl;
  return condition;
}

static bool testPointSet( size_t count, bool ascii ) {
  const std::string path = "gs_sh_point_set_test.ply";
  PCCPointSet3      source;
  source.addSphericalHarmonics();
  source.resize( 1 );
  source.setSphericalHarmonicsCount( count );
  for ( size_t i = 0; i < count * 3; ++i ) source.getSphericalHarmonic( 0 )[i / 3][i % 3] = i + 1;
  bool         ok = source.write( path, ascii );
  PCCPointSet3 decoded;
  ok = ok && decoded.read( path ) && decoded.getSphericalHarmonicsCount() == count;
  if ( ok ) {
    for ( size_t i = 0; i < count * 3; ++i ) { ok = ok && decoded.getSphericalHarmonic( 0 )[i / 3][i % 3] == i + 1; }
  }
  PCCPointSetGS decodedGs;
  ok = ok && decodedGs.read( path ) && decodedGs.getSphericalHarmonicsCount() == count;
  std::remove( path.c_str() );
  return check( ok, "Variable-count SH point-set round trip failed" );
}

static bool testInvalidPointSet( size_t components ) {
  const std::string path = "gs_sh_point_set_invalid.ply";
  {
    std::ofstream out( path );
    out << "ply\nformat ascii 1.0\nelement vertex 1\nproperty float x\nproperty float y\nproperty float z\n";
    for ( size_t i = 0; i < components; ++i ) {
      if ( i < 3 )
        out << "property uint16 f_dc_" << i << '\n';
      else
        out << "property uint16 f_rest_" << i - 3 << '\n';
    }
    out << "end_header\n0 0 0";
    for ( size_t i = 0; i < components; ++i ) out << " 0";
    out << '\n';
  }
  PCCPointSet3  integerCloud;
  PCCPointSetGS floatCloud;
  bool          ok = !integerCloud.read( path ) && !floatCloud.read( path );
  std::remove( path.c_str() );
  return check( ok, "Invalid SH component count was not rejected" );
}

static bool testAdaptation() {
  PCCPointSetGS input;
  input.addSphericalHarmonics();
  input.resize( 1 );
  input.setSphericalHarmonicsCount( 1 );
  input.getSphericalHarmonic( 0 )[0][0] = 1.0f;
  input.getSphericalHarmonic( 0 )[1][0] = 2.0f;

  PCCAdaptationParameters params;
  params.shCoefficientCount_ = 1;
  params.shTrTypeCol_.assign( 1, 0 );
  PCCAdaptation adaptation;
  if ( !check(
           adaptation.sphericalHarmonicsTransform2D( input, params ) && input.getSphericalHarmonic( 0 )[1][0] == 2.0f,
           "SH transform accessed absent coefficients" ) )
    return false;

  PCCAdaptationParameters groups;
  groups.gsdTransform2dPresentFlag_ = true;
  groups.shCoefficientCount_        = 4;
  adaptation.initializeShTransformParams( groups );
  if ( !check( groups.shTrGrpRow_.empty(), "Partial SH created an invalid singleton row transform group" ) )
    return false;

  params.enableShNonUniformQuantization_ = true;
  params.enableAdaptiveShQuantization_   = false;
  params.shNumRegionsMinus1_.assign( 3, 0 );
  params.shStepSizes_.assign( 3, 0.0 );
  PCCPointSet3 quantized;
  quantized.addSphericalHarmonics();
  quantized.resize( 1 );
  return check(
      adaptation.quantizeSphericalHarmonics( input, quantized, params ) && quantized.getSphericalHarmonicsCount() == 1,
      "SH quantization did not preserve the count" );
}

static bool testAdaptiveNonuniformShQuantization( bool adaptive ) {
  const float    values[]       = { -100.0f, 0.0f, 100.0f, 1022.0f, 1023.0f, 4096.0f };
  const uint16_t expected[4][6] = {
      { 0, 0, 100, 1022, 1023, 1023 }, { 0, 0, 50, 511, 511, 511 }, { 0, 0, 25, 255, 255, 255 }, { 0, 0, 0, 0, 0, 0 } };
  PCCPointSetGS input;
  input.addSphericalHarmonics();
  input.resize( 24 );
  input.setSphericalHarmonicsCount( 1 );
  input.getQuantizationGroupIds().resize( 24 );
  input.getQuantizationGroupBitDepthDeltas() = { 0, 1, 2, 10 };
  for ( size_t group = 0; group < 4; ++group ) {
    for ( size_t sample = 0; sample < 6; ++sample ) {
      const size_t point                     = group * 6 + sample;
      input.getQuantizationGroupIds()[point] = group;
      for ( size_t channel = 0; channel < 3; ++channel ) {
        input.getSphericalHarmonic( point )[0][channel] = values[sample];
      }
    }
  }

  PCCAdaptationParameters params;
  params.shBitDepth_                     = 10;
  params.enableAdaptiveShQuantization_   = adaptive;
  params.enableShNonUniformQuantization_ = true;
  params.shLimitMin_[0].fill( 0.0 );
  params.shLimitMax_[0].fill( 1023.0 );
  params.shNumRegionsMinus1_.assign( 3, 1 );
  params.shTransitionPoints_.assign( 3, 512 );
  params.shStepSizes_.assign( 6, 1.0 );
  PCCPointSet3 quantized;
  quantized.addSphericalHarmonics();
  quantized.resize( input.getPointCount() );
  PCCAdaptation adaptation;
  if ( !check( adaptation.quantizeSphericalHarmonics( input, quantized, params ),
               "Nonuniform SH quantization failed" ) )
    return false;
  for ( size_t group = 0; group < 4; ++group ) {
    for ( size_t sample = 0; sample < 6; ++sample ) {
      for ( size_t channel = 0; channel < 3; ++channel ) {
        if ( !check( quantized.getSphericalHarmonic( group * 6 + sample )[0][channel] ==
                         expected[adaptive ? group : 0][sample],
                     "Nonuniform SH quantization did not saturate to the point bit depth" ) )
          return false;
      }
    }
  }
  return true;
}

static bool testLogModeRetainedBitshift( const char *scores, std::vector<int> bitshifts, int expectedDelta ) {
  const std::string path = "gs_adaptive_pruning_log_scores.txt";
  {
    std::ofstream out( path );
    out << scores;
  }
  PCCPointSetGS input;
  input.addSphericalHarmonics();
  input.resize( 2 );
  input.setSphericalHarmonicsCount( 1 );
  PCCAdaptationParameters params;
  params.enableAdaptiveShQuantization_ = true;
  params.disableAdaptiveShPruning_     = true;
  params.adaptiveQuantizationMode_     = 0;
  params.adaptiveShBitshifts_          = bitshifts;
  params.shBitDepth_                   = 10;
  params.importanceScoresPath_         = path;
  PCCAdaptation adaptation;
  PCCPointSetGS kept;
  const bool    ok = adaptation.pruneAndGroupAdaptiveQuantization( input, kept, params, 0 );
  std::remove( path.c_str() );
  return check( ok && kept.getPointCount() == 2 &&
                    kept.getQuantizationGroupBitDepthDeltas() == std::vector<int>( { expectedDelta } ),
                "Disabled pruning did not assign the expected bit depth delta to prunable Gaussians" );
}

static bool testAdaptiveShPruning() {
  // Largest non-prunable delta (3) is reused; with no non-prunable group fall back to one SH bit.
  if ( !testLogModeRetainedBitshift( "1\n0.0001\n", { 3, 10 }, 3 ) ||
       !testLogModeRetainedBitshift( "1\n1\n", { 10 }, 9 ) )
    return false;
  const std::string path = "gs_adaptive_pruning_scores.txt";
  {
    std::ofstream out( path );
    out << "1\n0\n";
  }
  PCCPointSetGS input;
  input.addSphericalHarmonics();
  input.resize( 2 );
  input.setSphericalHarmonicsCount( 1 );
  for ( size_t p = 0; p < 2; ++p ) {
    for ( size_t c = 0; c < 3; ++c ) input.getSphericalHarmonic( p )[0][c] = 0.5f;
  }
  PCCAdaptationParameters params;
  params.enableAdaptiveShQuantization_ = true;
  params.shBitDepth_                   = 10;
  params.importanceScoresPath_         = path;
  PCCAdaptation adaptation;
  PCCPointSetGS pruned, kept;
  bool          ok                 = adaptation.pruneAndGroupAdaptiveQuantization( input, pruned, params, 0 );
  params.disableAdaptiveShPruning_ = true;
  ok                               = ok && adaptation.pruneAndGroupAdaptiveQuantization( input, kept, params, 0 );
  std::remove( path.c_str() );
  if ( !check( ok && pruned.getPointCount() == 1 && kept.getPointCount() == 2,
               "Adaptive SH pruning or disabled-pruning retention failed" ) )
    return false;
  const auto group       = kept.getQuantizationGroupIds()[1];
  const auto prunedDelta = pruned.getQuantizationGroupBitDepthDeltas()[pruned.getQuantizationGroupIds()[0]];
  if ( !check( group == kept.getQuantizationGroupIds()[0] && kept.getQuantizationGroupBitDepthDeltas().size() == 1 &&
                   kept.getQuantizationGroupBitDepthDeltas()[group] == prunedDelta && prunedDelta < 10,
               "Retained zero-importance Gaussian did not reuse the largest non-prunable bit depth delta" ) )
    return false;
  PCCPointSet3 quantized;
  quantized.addSphericalHarmonics();
  quantized.resize( 2 );
  if ( !check( adaptation.quantizeSphericalHarmonics( kept, quantized, params ), "Adaptive SH quantization failed" ) )
    return false;
  quantized.getQuantizationGroupIds()            = kept.getQuantizationGroupIds();
  quantized.getQuantizationGroupBitDepthDeltas() = kept.getQuantizationGroupBitDepthDeltas();
  PCCPointSetGS decoded;
  decoded.addSphericalHarmonics();
  decoded.resize( 2 );
  if ( !check( adaptation.dequantizeSphericalHarmonics( quantized, decoded, params ) &&
                   std::isfinite( decoded.getSphericalHarmonic( 1 )[0][0] ),
               "Retained Gaussian produced a non-finite SH value" ) )
    return false;
  quantized.getQuantizationGroupBitDepthDeltas()[group] = 10;
  return check( !adaptation.dequantizeSphericalHarmonics( quantized, decoded, params ),
                "Undefined zero-bit uniform SH dequantization was not rejected" );
}

static bool testShDequantization() {
  GsDequantization dequant;
  dequant.setShNumLvl( 2 );
  dequant.setShNumChan( 0, 2 );
  dequant.setShNumChan( 1, 4 );
  for ( int i = 0, component = 0; i < 2; ++i ) {
    for ( int j = 0; j < dequant.getShNumChan( i ); ++j, ++component ) {
      dequant.setMinSh( i, j, static_cast<float>( component ) );
      dequant.setMaxSh( i, j, static_cast<float>( component + 100 ) );
    }
  }
  dequant.setNumQuantRegionsMinus1( 0, 0, 1 );
  dequant.setQuantRegionTransitionPoint( 0, 0, 0, 10 );
  dequant.setRegionStepSize( 0, 0, 0, 2.5f );
  dequant.setNumQuantRegionsMinus1( 1, 3, 1 );
  dequant.setQuantRegionTransitionPoint( 1, 3, 0, 20 );
  dequant.setRegionStepSize( 1, 3, 0, 3.5f );

  PCCAdaptationParameters params;
  params.shCoefficientCount_           = 2;
  params.enableAdaptiveShQuantization_ = false;
  PCCDecoder::loadShDequantizationParameters( dequant, params );
  if ( !check( params.computedShMin_[0][2] == 2 && params.computedShMin_[1][2] == 5 &&
                   params.shNumRegionsMinus1_ == std::vector<int>( { 1, 0, 0, 0, 0, 1 } ) &&
                   params.shStepSizes_ == std::vector<double>( { 2.5, -1, -1, -1, -1, -1, 3.5, -1 } ),
               "SH channel parameters were not flattened correctly" ) )
    return false;

  PCCPointSet3 quantized;
  quantized.addSphericalHarmonics();
  quantized.resize( 1 );
  for ( size_t i = 0; i < 6; ++i ) quantized.getSphericalHarmonic( 0 )[i / 3][i % 3] = 4;
  PCCPointSetGS decoded;
  decoded.addSphericalHarmonics();
  decoded.resize( 1 );
  PCCAdaptation adaptation;
  return check( adaptation.dequantizeSphericalHarmonics( quantized, decoded, params ) &&
                    decoded.getSphericalHarmonic( 0 )[0][0] == 10.0f &&
                    decoded.getSphericalHarmonic( 0 )[1][2] == 19.0f,
                "SH dequantization used the wrong channel parameters" );
}

static bool testConformanceDequantizationParameters() {
  AtlasAdaptationParameterSetRbsp aaps;
  AtlasSequenceParameterSetRbsp   asps;
  AttributeInformation            attributes;
  auto                           &ext = aaps.getAapsVpccGsExtension();
  ext.setDequantizationPresentFlag( true );
  ext.setLinearOpacityFlag( true );
  auto &dequant = ext.getGsDequantization();
  dequant.setDequantizationType( 0 );
  dequant.setShPresentFlag( true );
  dequant.setShNumLvl( 2 );
  dequant.setShNumChan( 0, 3 );
  dequant.setShNumChan( 1, 9 );
  dequant.setShSameMinMaxFlag( false );
  dequant.setShMultipleRegionsEnableFlag( true );
  dequant.setShSameNumRegionMius1Flag( false );
  dequant.setScalePresentFlag( true );
  dequant.setScaleMultipleRegionsEnableFlag( true );
  for ( int channel = 0; channel < 3; ++channel ) {
    dequant.setMinSh( 0, channel, 0 );
    dequant.setMaxSh( 0, channel, 100 );
    dequant.setNumQuantRegionsMinus1( 0, channel, 1 );
    dequant.setQuantRegionTransitionPoint( 0, channel, 0, 10 );
    dequant.setRegionStepSize( 0, channel, 0, 2.5f );
    dequant.setScaleNumQuantRegionsMinus1( channel, 1 );
    dequant.setScaleQuantRegionTransitionPoint( channel, 0, 20 );
    dequant.setScaleRegionStepSize( channel, 0, 0.5f );
  }
  for ( int channel = 0; channel < 9; ++channel ) {
    dequant.setMinSh( 1, channel, channel + 10 );
    dequant.setMaxSh( 1, channel, channel + 110 );
    dequant.setNumQuantRegionsMinus1( 1, channel, 1 );
    dequant.setQuantRegionTransitionPoint( 1, channel, 0, channel + 20 );
    dequant.setRegionStepSize( 1, channel, 0, channel + 3.0f );
  }
  const auto params = PCCAdaptation::deriveParameters( aaps, asps, attributes );
  ext.setDequantizationPresentFlag( false );
  const auto withoutDequantization = PCCAdaptation::deriveParameters( aaps, asps, attributes );
  return check( withoutDequantization.shCoefficientCount_ == 4 && params.encodeLinearOpacity_ &&
                    params.shCoefficientCount_ == 4 && params.computedShMin_[3][2] == 18 &&
                    params.shStepSizes_ == std::vector<double>( { 2.5, -1, 2.5, -1, 2.5, -1, 3,  -1, 4,  -1, 5, -1, 6,
                                                                  -1,  7,  -1,  8,  -1,  9,  -1, 10, -1, 11, -1 } ) &&
                    params.scaleStepSizes_ == std::vector<double>( { 0.5, -1, 0.5, -1, 0.5, -1 } ),
                "Conformance adaptation read unsignalled final-region steps or omitted linear opacity" );
}

static bool testPartialPrediction() {
  PCCPointSetGS cloud;
  cloud.addSphericalHarmonics();
  cloud.resize( 8 );
  cloud.setSphericalHarmonicsCount( 12 );
  for ( size_t p = 0; p < cloud.getPointCount(); ++p ) {
    float value                            = static_cast<float>( p ) - 3.0f;
    cloud.getSphericalHarmonic( p )[1][0]  = 100.0f * value;
    cloud.getSphericalHarmonic( p )[9][0]  = value;
    cloud.getSphericalHarmonic( p )[11][0] = value;
  }
  PCCAdaptationParameters params;
  PCCAdaptation           adaptation;
  return check( adaptation.sphericalHarmonicsLinearPrediction( cloud, params ) &&
                    params.shPredictionEntries_.size() == 36 && params.shPredictionEntries_[27].usePrediction,
                "SH prediction did not support a partial coefficient count" );
}

static bool testRejectedPredictionKeepsOriginal() {
  PCCPointSetGS cloud;
  cloud.addSphericalHarmonics();
  cloud.resize( 64 );
  cloud.setSphericalHarmonicsCount( 16 );
  for ( size_t p = 0; p < cloud.getPointCount(); ++p ) {
    float ramp  = static_cast<float>( p ) - 31.5f;
    float noise = ( p % 2 ) ? 1.0f : -1.0f;
    auto &sh    = cloud.getSphericalHarmonic( p );
    sh[1][0]    = 100.0f * ramp;
    sh[9][0]    = ramp;                   // fully predictable
    sh[10][0]   = noise + 0.005f * ramp;  // weakly correlated, below the 5 % reduction threshold
    sh[11][0]   = 0.01f * noise;
  }
  const PCCPointSetGS     original = cloud;
  PCCAdaptationParameters params;
  PCCAdaptation           adaptation;
  if ( !check( adaptation.sphericalHarmonicsLinearPrediction( cloud, params ) &&
                   params.shPredictionEntries_.size() == 48 && params.shPredictionEntries_[27].usePrediction &&
                   !params.shPredictionEntries_[30].usePrediction && !params.shPredictionEntries_[33].usePrediction,
               "SH prediction test data did not produce both accepted and rejected targets" ) )
    return false;
  for ( size_t p = 0; p < cloud.getPointCount(); ++p ) {
    for ( size_t c = 0; c < 48; ++c ) {
      if ( params.shPredictionEntries_[c].usePrediction ) continue;
      if ( !check( cloud.getSphericalHarmonic( p )[c / 3][c % 3] == original.getSphericalHarmonic( p )[c / 3][c % 3],
                   "SH prediction modified a component that is not signalled as predicted" ) )
        return false;
    }
  }
  adaptation.sphericalHarmonicsInvLinearPrediction( cloud, params );
  for ( size_t p = 0; p < cloud.getPointCount(); ++p ) {
    for ( size_t c = 0; c < 48; ++c ) {
      if ( !check( std::abs( cloud.getSphericalHarmonic( p )[c / 3][c % 3] -
                             original.getSphericalHarmonic( p )[c / 3][c % 3] ) < 1e-3f,
                   "SH prediction round trip did not restore the original components" ) )
        return false;
    }
  }
  return true;
}

static bool testInverseShFlags( bool dequantize, bool mapping, bool predict, bool transform ) {
  PCCPointSet3 input;
  input.addSphericalHarmonics();
  input.resize( 1 );
  input.setSphericalHarmonicsCount( 2 );
  for ( size_t i = 0; i < 6; ++i ) input.getSphericalHarmonic( 0 )[i / 3][i % 3] = i + 2;

  PCCAdaptationParameters params;
  params.enablePositionQuantization_   = false;
  params.enableShQuantization_         = dequantize;
  params.enableAdaptiveShQuantization_ = false;
  params.shCoefficientCount_           = 2;
  params.shBitDepth_                   = 8;
  params.shExplicitMappingFlag_        = mapping;
  params.shTotalRetainedComponents_    = 6;
  params.shMappingTable_.fill( 0 );
  for ( int i = 0; i < 6; ++i ) params.shMappingTable_[i] = i;
  std::swap( params.shMappingTable_[3], params.shMappingTable_[4] );
  for ( size_t i = 0; i < 2; ++i ) {
    params.computedShMin_[i].fill( 0 );
    params.computedShMax_[i].fill( 255 );
  }
  params.shConvertToYUV_            = false;
  params.gsdTransform2dPresentFlag_ = transform;
  params.shTrTypeCol_               = { 4, 0 };
  params.shPredictionEnabled_       = predict;
  params.shPredictionEntries_.resize( 6 );
  params.shPredictionEntries_[1].usePrediction = true;
  params.shPredictionEntries_[1].predSrcIdx    = { 0 };
  params.shPredictionEntries_[1].predCoeff     = { 2.0 };

  PCCPointSetGS output;
  PCCAdaptation adaptation;
  if ( !check( adaptation.inverseAdapt( input, output, params ) && output.getSphericalHarmonicsCount() == 2,
               "Inverse SH adaptation failed" ) )
    return false;
  float expected[6] = { 2, predict ? 7.0f : 3.0f, 4, mapping ? 6.0f : 5.0f, mapping ? 5.0f : 6.0f, 7 };
  if ( transform ) {
    float y = expected[0], u = expected[1], v = expected[2];
    expected[0] = y + u - v;
    expected[1] = y + v;
    expected[2] = y - u - v;
  }
  for ( size_t i = 0; i < 6; ++i ) {
    if ( !check( std::fabs( output.getSphericalHarmonic( 0 )[i / 3][i % 3] - expected[i] ) < 0.0001f,
                 "Inverse SH flag combination produced the wrong value" ) )
      return false;
  }
  return true;
}

static bool testUngroupedDimensionReduction() {
  PCCAdaptationParameters params;
  params.shCoefficientCount_                      = 4;
  params.shTrGrpRow_                              = { { 1 }, { 3 } };
  params.shKltFlag_                               = { 1, 0 };
  params.shNumRetainComponents_                   = { 2, 3 };
  const std::vector<std::pair<int, int>> expected = { { 1, 0 }, { 1, 1 }, { 3, 0 }, { 3, 1 }, { 3, 2 }, { 0, 0 },
                                                      { 0, 1 }, { 0, 2 }, { 2, 0 }, { 2, 1 }, { 2, 2 } };
  PCCAdaptation                          adaptation;
  if ( !check( adaptation.buildRetainedMap( params ) == expected,
               "Reduced SH mapping omitted or reordered ungrouped coefficients" ) )
    return false;
  PCCPointSet3 cloud;
  cloud.addSphericalHarmonics();
  cloud.resize( 1 );
  cloud.setSphericalHarmonicsCount( 4 );
  for ( int i = 0; i < 12; ++i ) cloud.getSphericalHarmonic( 0 )[i / 3][i % 3] = i + 1;
  adaptation.applyDimensionReductionQuantized( cloud, params );
  adaptation.removeDimensionReductionQuantized( cloud, params );
  for ( int i = 0; i < 12; ++i ) {
    const int value = i == 5 ? 0 : i + 1;
    if ( !check( cloud.getSphericalHarmonic( 0 )[i / 3][i % 3] == value,
                 "Reduced SH round trip lost an ungrouped component" ) )
      return false;
  }
  return true;
}

static bool testReductionDcRoundTrip( bool explicitMapping ) {
  PCCPointSetGS input;
  input.addSphericalHarmonics();
  input.addRotations();
  input.addScales();
  input.resize( 64 );
  input.setSphericalHarmonicsCount( 16 );
  for ( size_t p = 0; p < input.getPointCount(); ++p ) {
    for ( size_t l = 0; l < 16; ++l ) {
      for ( size_t c = 0; c < 3; ++c ) {
        input.getSphericalHarmonic( p )[l][c] = static_cast<float>(
            l == 0 ? 0.2 * ( c + 1 ) + 0.01 * p : 0.2 * std::sin( ( p + 1 ) * ( l + 1 ) * ( c + 1 ) ) );
      }
    }
  }
  PCCAdaptationParameters params;
  params.enablePositionQuantization_     = false;
  params.enableRotationQuantization_     = false;
  params.enableScaleQuantization_        = false;
  params.enableAdaptiveShQuantization_   = false;
  params.gsdTransform2dPresentFlag_      = true;
  params.dataAdaptiveShTransformEnabled_ = true;
  params.gsdPcaDcFlag_                   = false;
  params.enableShDimensionReduction_     = true;
  params.shExplicitMappingFlag_          = explicitMapping;
  PCCAdaptation adaptation;
  PCCPointSet3  quantized;
  PCCPointSetGS reconstructed;
  if ( !check(
           adaptation.adapt( input, quantized, params ) && adaptation.inverseAdapt( quantized, reconstructed, params ),
           "SH reduction adaptation round trip failed" ) )
    return false;
  for ( size_t p = 0; p < input.getPointCount(); ++p ) {
    for ( size_t c = 0; c < 3; ++c ) {
      if ( !check( std::fabs( input.getSphericalHarmonic( p )[0][c] - reconstructed.getSphericalHarmonic( p )[0][c] ) <
                       0.05,
                   "SH reduction lost DC values without DC PCA" ) )
        return false;
    }
  }
  return true;
}

static bool testInverseDimensionReduction( bool dequantize ) {
  PCCPointSet3 input;
  input.addSphericalHarmonics();
  input.resize( 1 );
  input.setSphericalHarmonicsCount( 1 );
  input.getSphericalHarmonic( 0 )[0][0] = 2;
  input.getSphericalHarmonic( 0 )[0][1] = 3;
  input.getSphericalHarmonic( 0 )[0][2] = 200;

  PCCAdaptationParameters params;
  params.enablePositionQuantization_   = false;
  params.enableShQuantization_         = dequantize;
  params.enableAdaptiveShQuantization_ = false;
  params.shBitDepth_                   = 8;
  params.shCoefficientCount_           = 1;
  params.computedShMin_[0].fill( 0 );
  params.computedShMax_[0].fill( 255 );
  params.shExplicitMappingFlag_      = false;
  params.gsdTransform2dPresentFlag_  = true;
  params.enableShDimensionReduction_ = true;
  params.shTrGrpRow_                 = { { 0 } };
  params.shKltFlag_                  = { 1 };
  params.shTrTypeRow_                = { 0 };
  params.shTrTypeCol_                = { 0 };
  params.shNumRetainComponents_      = { 2 };
  PCCAdaptationParameters::PCCKltParameters klt;
  klt.eigvec          = { { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 } };
  klt.mean            = { 0, 0, 0 };
  klt.sigma           = { 1, 1, 1 };
  params.shKltParams_ = { klt };

  PCCPointSetGS output;
  PCCAdaptation adaptation;
  return check( adaptation.inverseAdapt( input, output, params ) &&
                    std::fabs( output.getSphericalHarmonic( 0 )[0][0] - 2 ) < 0.0001f &&
                    std::fabs( output.getSphericalHarmonic( 0 )[0][1] - 3 ) < 0.0001f &&
                    output.getSphericalHarmonic( 0 )[0][2] == 0,
                "Dimension-reduced SH reconstruction depended on dequantization" );
}

static bool testInverseKlt( bool reduced, bool dc ) {
  PCCPointSetGS cloud;
  cloud.addSphericalHarmonics();
  cloud.resize( 1 );
  cloud.setSphericalHarmonicsCount( 2 );
  const size_t band                        = dc ? 0 : 1;
  cloud.getSphericalHarmonic( 0 )[band][0] = 2;
  cloud.getSphericalHarmonic( 0 )[band][1] = 3;
  cloud.getSphericalHarmonic( 0 )[band][2] = 4;

  PCCAdaptationParameters params;
  params.shCoefficientCount_         = 2;
  params.shTrGrpRow_                 = { { static_cast<int>( band ) } };
  params.shKltFlag_                  = { 1 };
  params.shTrTypeRow_                = { 0 };
  params.shTrTypeCol_                = { 0, 0 };
  params.enableShDimensionReduction_ = reduced;
  params.shNumRetainComponents_      = { 2 };
  PCCAdaptationParameters::PCCKltParameters klt;
  klt.eigvec          = { { 1, -1, 0.5 }, { 2, 0, -2 }, { 3, 4, 1 } };
  klt.mean            = { 1, -2, 3 };
  klt.sigma           = { 2, 0.5, 3 };
  params.shKltParams_ = { klt };
  PCCAdaptation adaptation;
  if ( !check( adaptation.sphericalHarmonicsInvTransform2D( cloud, params ), "Inverse KLT failed" ) ) return false;
  const float expected[3] = { dc ? 21.0f : ( reduced ? 17.0f : 41.0f ), dc ? 12.0f : ( reduced ? -3.0f : 5.0f ),
                              dc ? 2.0f : ( reduced ? -12.0f : 0.0f ) };
  for ( size_t c = 0; c < 3; ++c ) {
    if ( !check( std::fabs( cloud.getSphericalHarmonic( 0 )[band][c] - expected[c] ) < 0.0001f,
                 "Inverse KLT disagrees with FDIS matrix multiplication" ) )
      return false;
  }
  return true;
}

static bool testForwardKltScaling() {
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
  PCCAdaptationParameters params;
  params.shCoefficientCount_ = 2;
  params.shTrGrpRow_         = { { 1 } };
  params.shKltFlag_          = { 1 };
  params.shTrTypeRow_        = { 0 };
  params.shTrTypeCol_        = { 0, 0 };
  PCCAdaptationParameters::PCCKltParameters unscaled;
  PCCAdaptation                             adaptation;
  if ( !check( adaptation.computeShKlt( original, { 1 }, unscaled ) &&
                   adaptation.sphericalHarmonicsTransform2D( cloud, params ) && params.shKltParams_.size() == 1,
               "Forward KLT failed" ) )
    return false;
  for ( size_t x = 0; x < 3; ++x ) {
    for ( size_t y = 0; y < 3; ++y ) {
      if ( !check( std::fabs( params.shKltParams_[0].eigvec[x][y] - 17.5 * unscaled.eigvec[x][y] ) < 0.000001,
                   "Forward KLT did not absorb its scale into the inverse matrix" ) )
        return false;
    }
  }
  if ( !check( adaptation.sphericalHarmonicsInvTransform2D( cloud, params ), "Forward KLT inverse failed" ) )
    return false;
  for ( size_t p = 0; p < cloud.getPointCount(); ++p ) {
    for ( size_t c = 0; c < 3; ++c ) {
      if ( !check(
               std::fabs( cloud.getSphericalHarmonic( p )[1][c] - original.getSphericalHarmonic( p )[1][c] ) < 0.00001f,
               "Forward KLT scaling changed the reconstruction" ) )
        return false;
    }
  }
  return true;
}

static bool testInverseScalePowerTransformOrder() {
  PCCPointSetGS cloud;
  cloud.resize( 1 );
  cloud.addScales();
  cloud.getScales()[0] = GSScale( 0.25f, 0.5f, 0.81f );

  PCCAdaptationParameters params;
  params.computedScaleMin_           = { -2.0, 0.0, 2.0 };
  params.computedScaleMax_           = { 2.0, 4.0, 6.0 };
  params.computedScalePower_         = { 2.0, 2.0, 2.0 };
  params.computedScaleScalingFactor_ = { 0.8, 0.9, 0.9 };

  PCCAdaptation adaptation;
  if ( !check( adaptation.scalePowerInvTransform( cloud, params ), "Inverse scale power transform failed" ) )
    return false;
  const float expected[3] = { 0.5f, 4.0f * static_cast<float>( std::sqrt( 0.5 ) / 0.9 ), 6.0f };
  for ( size_t k = 0; k < 3; ++k ) {
    if ( !check( std::fabs( cloud.getScales()[0][k] - expected[k] ) < 0.00001f,
                 "Inverse scale transform did not apply power before scaling" ) )
      return false;
  }
  return true;
}

static bool testDefaultMappingWithoutDequantization() {
  PCCPointSet3 input;
  input.addSphericalHarmonics();
  input.resize( 1 );
  input.setSphericalHarmonicsCount( 2 );
  for ( size_t i = 0; i < 6; ++i ) input.getSphericalHarmonic( 0 )[i / 3][i % 3] = i + 1;
  PCCAdaptationParameters params;
  params.enablePositionQuantization_   = false;
  params.enableShQuantization_         = false;
  params.enableAdaptiveShQuantization_ = false;
  params.shConvertToYUV_               = false;
  params.shCoefficientCount_           = 2;
  PCCPointSetGS output;
  PCCAdaptation adaptation;
  if ( !check( adaptation.inverseAdapt( input, output, params ), "Default SH mapping failed" ) ) return false;
  for ( size_t i = 0; i < 6; ++i ) {
    if ( !check( output.getSphericalHarmonic( 0 )[i / 3][i % 3] == i + 1, "Default SH mapping was not identity" ) )
      return false;
  }
  return true;
}

static bool testDefaultShTransform() {
  const float   forward[3][3] = { { 0.212600f, -0.114572f, 0.500000f },
                                  { 0.715200f, -0.385428f, -0.454153f },
                                  { 0.072200f, 0.500000f, -0.045847f } };
  PCCPointSetGS cloud;
  cloud.addSphericalHarmonics();
  cloud.resize( 3 );
  cloud.setSphericalHarmonicsCount( 1 );
  for ( size_t p = 0; p < 3; ++p ) {
    for ( size_t c = 0; c < 3; ++c ) cloud.getSphericalHarmonic( p )[0][c] = p == c ? 1.0f : 0.0f;
  }
  PCCAdaptationParameters params;
  params.shCoefficientCount_ = 1;
  PCCAdaptation adaptation;
  if ( !check( adaptation.sphericalHarmonicsTransform( cloud, params ), "Default forward SH transform failed" ) )
    return false;
  for ( size_t p = 0; p < 3; ++p ) {
    for ( size_t c = 0; c < 3; ++c ) {
      if ( !check( std::fabs( cloud.getSphericalHarmonic( p )[0][c] - forward[p][c] ) < 0.000001f,
                   "Default forward SH transform is not BT.709" ) )
        return false;
    }
  }
  if ( !check( adaptation.sphericalHarmonicsInvTransform( cloud, params ), "Default inverse SH transform failed" ) )
    return false;
  for ( size_t p = 0; p < 3; ++p ) {
    for ( size_t c = 0; c < 3; ++c ) {
      if ( !check( std::fabs( cloud.getSphericalHarmonic( p )[0][c] - ( p == c ? 1.0f : 0.0f ) ) < 0.00002f,
                   "Default SH transform round trip failed" ) )
        return false;
    }
  }

  for ( int type : { -1, 1, 3 } ) {
    cloud.getSphericalHarmonic( 0 )[0][0] = 2;
    cloud.getSphericalHarmonic( 0 )[0][1] = 3;
    cloud.getSphericalHarmonic( 0 )[0][2] = 4;
    params.gsdTransform2dPresentFlag_     = type != -1;
    params.shTrTypeCol_                   = { type };
    if ( !check( adaptation.sphericalHarmonicsInvTransform( cloud, params ), "Inverse SH transform failed" ) )
      return false;
    const float expected[3] = { type == 1 ? 7.608f : 8.2992f, type == 1 ? -1.876f : -0.43451f,
                                type == 1 ? 7.316f : 7.56689f };
    for ( size_t c = 0; c < 3; ++c ) {
      if ( !check( std::fabs( cloud.getSphericalHarmonic( 0 )[0][c] - expected[c] ) < 0.00001f,
                   "Inverse SH transform did not use the expected matrix" ) )
        return false;
    }
  }
  return true;
}

static bool testDecoderShFlags( bool mappingPresent, bool dequantPresent, bool shDequantPresent, bool transform ) {
  PCCContext context;
  context.resizeAtlas( 1 );
  context.setAtlasIndex( 0 );
  context.getAtlas( 0 ).resize( 1 );
  context.getFrame( 0 ).setNumTilesInAtlasFrame( 0 );
  context.allocateAtlasHLS( 1 );
  auto &vps = context.addV3CParameterSet( 0 );
  context.setActiveVpsId( 0 );
  vps.allocateAtlas();
  vps.getAttributeInformation( 0 ).setAttributeCount( 0 );
  auto &asps = context.addAtlasSequenceParameterSet( 0 );
  asps.setRawPatchEnabledFlag( true );
  asps.setGeometry3dBitdepthMinus1( 9 );
  context.addAtlasFrameParameterSet( 0 ).setAtlasSequenceParameterSetId( 0 );
  auto &ext = context.addAtlasAdaptationParameterSet( 0 ).getAapsVpccGsExtension();
  ext.setShPropertyPresentFlag( mappingPresent );
  if ( mappingPresent ) {
    auto &property = ext.getGsShProperty();
    property.setShExplicitMappingFlag( true );
    property.setTotalCodedComponentsMinus1( 2 );
    property.resizeShMappingTable( 3 );
    for ( int i = 0; i < 3; ++i ) property.setShMappingTable( i, i );
  }
  ext.setDequantizationPresentFlag( dequantPresent );
  auto &dequant = ext.getGsDequantization();
  dequant.setShNumLvl( 1 );
  dequant.setShNumChan( 0, 3 );
  dequant.setDequantizationType( 0 );
  dequant.setShPresentFlag( shDequantPresent );
  for ( int i = 0; i < 3; ++i ) {
    dequant.setMinSh( 0, i, 0 );
    dequant.setMaxSh( 0, i, 1023 );
  }
  ext.setTransform2DPresentFlag( transform );
  ext.getGs2DTransform().setTrColType( 0, 4 );
  ext.setPredEnableFlag( true );
  auto &prediction = ext.getGsPrediction();
  prediction.setShNumComponents( 3 );
  prediction.setUsePredictionFlag( 1, true );
  prediction.setNumPredSrcMinus1( 1, 0 );
  prediction.setPredSrcIdx( 1, 0, 0 );
  prediction.setPredCoeff( 1, 0, 2.0f );
  auto &header = context.addAtlasTileLayer( 0, 0 ).getHeader();
  header.setAtlasAdaptationParameterSetId( 0 );
  header.setAtlasFrameParameterSetId( 0 );

  PCCDecoder decoder;
#ifdef CONFORMANCE_TRACE
  PCCLogger logger;
  for ( int type = 0; type < LOG_ERROR; ++type ) { logger.disable( static_cast<PCCLoggerType>( type ) ); }
  decoder.setLogger( logger );
#endif
  PCCGroupOfFrames frames;
  if ( !check( decoder.ReconstructIdc3( context, frames, 0 ) == 0, "GS decoder setup failed" ) ) return false;
  const auto &params = decoder.getAdaptationParams( 0 );
  if ( !check( params.shExplicitMappingFlag_ == mappingPresent &&
                   params.enableShQuantization_ == ( dequantPresent && shDequantPresent ) &&
                   params.gsdTransform2dPresentFlag_ == transform && ( !transform || params.shTrTypeCol_[0] == 4 ) &&
                   params.shPredictionEnabled_ && params.shPredictionEntries_[1].predCoeff[0] == 2.0,
               "Decoder did not load independent SH flags" ) )
    return false;
  PCCPointSet3 input;
  input.addSphericalHarmonics();
  input.resize( 1 );
  input.setSphericalHarmonicsCount( 1 );
  for ( size_t c = 0; c < 3; ++c ) input.getSphericalHarmonic( 0 )[0][c] = c + 2;
  PCCPointSetGS output;
  PCCAdaptation adaptation;
  if ( !check( adaptation.inverseAdapt( input, output, params ), "Decoder SH adaptation failed" ) ) return false;
  const float expected[3] = { transform ? 5.0f : 8.2992f, transform ? 6.0f : -1.18383f, transform ? -9.0f : 14.98941f };
  for ( size_t c = 0; c < 3; ++c ) {
    if ( !check( std::fabs( output.getSphericalHarmonic( 0 )[0][c] - expected[c] ) < 0.0001f,
                 "Decoder SH adaptation produced the wrong value" ) )
      return false;
  }
  return true;
}

static bool testDecoderZeroShBands() {
  PCCContext context;
  context.resizeAtlas( 1 );
  context.setAtlasIndex( 0 );
  context.getAtlas( 0 ).resize( 1 );
  context.getFrame( 0 ).setNumTilesInAtlasFrame( 0 );
  context.allocateAtlasHLS( 1 );
  auto &vps = context.addV3CParameterSet( 0 );
  context.setActiveVpsId( 0 );
  vps.allocateAtlas();
  vps.getAttributeInformation( 0 ).setAttributeCount( 0 );
  auto &asps = context.addAtlasSequenceParameterSet( 0 );
  asps.setRawPatchEnabledFlag( true );
  context.addAtlasFrameParameterSet( 0 ).setAtlasSequenceParameterSetId( 0 );
  auto &ext = context.addAtlasAdaptationParameterSet( 0 ).getAapsVpccGsExtension();
  ext.setDequantizationPresentFlag( true );
  ext.getGsDequantization().setShPresentFlag( true );
  auto &header = context.addAtlasTileLayer( 0, 0 ).getHeader();
  header.setAtlasAdaptationParameterSetId( 0 );
  header.setAtlasFrameParameterSetId( 0 );
  PCCDecoder decoder;
#ifdef CONFORMANCE_TRACE
  PCCLogger logger;
  for ( int type = 0; type < LOG_ERROR; ++type ) { logger.disable( static_cast<PCCLoggerType>( type ) ); }
  decoder.setLogger( logger );
#endif
  PCCGroupOfFrames frames;
  return check( decoder.ReconstructIdc3( context, frames, 0 ) == 0 &&
                    decoder.getAdaptationParams( 0 ).shCoefficientCount_ == 0 && !frames[0].hasSphericalHarmonics(),
                "Zero SH bands produced spherical harmonics components" );
}

static bool testPackedRegionExpansion() {
  PCCDecoder     decoder;
  PCCVideoPacked first;
  first.resize( 4 );
  for ( size_t i = 0; i < 4; ++i ) {
    first.getFrame( i ).resize( 4, 4, YUV420 );
    first.getFrame( i ).set( static_cast<uint16_t>( 10 + i ) );
  }
  PCCVideoPacked second;
  second.resize( 2 );
  for ( size_t i = 0; i < 2; ++i ) {
    second.getFrame( i ).resize( 4, 4, YUV420 );
    second.getFrame( i ).set( static_cast<uint16_t>( 20 + i ) );
  }
  PackedRegion left;
  left.setWidthMinus1( 3 );
  left.setHeightMinus1( 3 );
  left.setConstituentFrameIndex( 1 );
  PackedRegion right;
  right.setWidthMinus1( 3 );
  right.setHeightMinus1( 3 );
  right.setUnpackTopLeftX( 4 );
  right.setUnpackTopLeftY( 2 );
  PCCVideo<uint16_t, 3> output;
  decoder.unpackRegion( first, output, left, 2, 2 );
  decoder.unpackRegion( second, output, right, 2, 1 );
  for ( size_t i = 0; i < 2; ++i ) {
    auto &frame = output.getFrame( i );
    if ( !check( frame.getWidth() == 8 && frame.getHeight() == 6 && frame.getValue( 0, 0, 0 ) == 11 + i * 2 &&
                     frame.getValue( 0, 4, 2 ) == 20 + i && frame.getValue( 1, 0, 0 ) == 11 + i * 2 &&
                     frame.getValue( 1, 2, 1 ) == 20 + i && frame.getValue( 2, 3, 2 ) == 20 + i,
                 "Packed-region expansion lost samples or used the wrong constituent frame" ) )
      return false;
  }
  PCCVideo<uint16_t, 3> fullAtlas;
  decoder.unpackRegion( first, fullAtlas, left, 1, 2, 12, 10 );
  return check( fullAtlas.getWidth() == 12 && fullAtlas.getHeight() == 10 &&
                    fullAtlas.getFrame( 0 ).getValue( 0, 0, 0 ) == 11 &&
                    fullAtlas.getFrame( 0 ).getValue( 0, 11, 9 ) == 0,
                "Unpacked region did not allocate and initialize the full atlas" );
}

int main( int argc, char *argv[] ) {
  if ( argc == 2 && std::string( argv[1] ) == "adaptive-sh-pruning" ) { return testAdaptiveShPruning() ? 0 : 1; }
  if ( argc == 2 && std::string( argv[1] ) == "reduction-ungrouped" ) {
    return testUngroupedDimensionReduction() && testReductionDcRoundTrip( false ) && testReductionDcRoundTrip( true )
               ? 0
               : 1;
  }
  if ( argc == 2 && std::string( argv[1] ) == "packed-regions" ) { return testPackedRegionExpansion() ? 0 : 1; }
  if ( argc == 2 && std::string( argv[1] ) == "adaptive-nonuniform-sh" ) {
    return testAdaptiveNonuniformShQuantization( false ) && testAdaptiveNonuniformShQuantization( true ) ? 0 : 1;
  }
  if ( argc == 2 && std::string( argv[1] ) == "conformance-dequantization" ) {
    return testConformanceDequantizationParameters() ? 0 : 1;
  }
  if ( argc == 2 && std::string( argv[1] ) == "prediction-residual" ) {
    return testRejectedPredictionKeepsOriginal() ? 0 : 1;
  }
  for ( size_t count : { 1u, 4u, 16u } ) {
    if ( !testPointSet( count, true ) || !testPointSet( count, false ) ) return 1;
  }
  if ( !testInvalidPointSet( 4 ) || !testInvalidPointSet( 51 ) || !testAdaptation() || !testShDequantization() ||
       !testAdaptiveNonuniformShQuantization( false ) || !testAdaptiveNonuniformShQuantization( true ) ||
       !testAdaptiveShPruning() || !testConformanceDequantizationParameters() || !testPartialPrediction() ||
       !testRejectedPredictionKeepsOriginal() || !testInverseScalePowerTransformOrder() )
    return 1;
  for ( bool dequant : { false, true } )
    for ( bool mapping : { false, true } )
      for ( bool prediction : { false, true } )
        for ( bool transform : { false, true } )
          if ( !testInverseShFlags( dequant, mapping, prediction, transform ) ) return 1;
  if ( !testDecoderZeroShBands() || !testUngroupedDimensionReduction() || !testReductionDcRoundTrip( false ) ||
       !testReductionDcRoundTrip( true ) || !testInverseDimensionReduction( false ) ||
       !testInverseDimensionReduction( true ) || !testInverseKlt( false, false ) || !testInverseKlt( true, false ) ||
       !testInverseKlt( false, true ) || !testForwardKltScaling() || !testDefaultMappingWithoutDequantization() ||
       !testDefaultShTransform() )
    return 1;
  for ( bool mapping : { false, true } )
    for ( bool transform : { false, true } )
      for ( bool shDequant : { false, true } )
        if ( !testDecoderShFlags( mapping, true, shDequant, transform ) ||
             !testDecoderShFlags( mapping, false, shDequant, transform ) )
          return 1;
  return 0;
}
