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
#include "PCCPatch.h"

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
  PCCPointSet3 source;
  source.addSphericalHarmonics();
  source.resize( 1 );
  source.setSphericalHarmonicsCount( count );
  for ( size_t i = 0; i < count * 3; ++i ) source.getSphericalHarmonic( 0 )[i / 3][i % 3] = i + 1;
  bool ok = source.write( path, ascii );
  PCCPointSet3 decoded;
  ok = ok && decoded.read( path ) && decoded.getSphericalHarmonicsCount() == count;
  if ( ok ) {
    for ( size_t i = 0; i < count * 3; ++i ) {
      ok = ok && decoded.getSphericalHarmonic( 0 )[i / 3][i % 3] == i + 1;
    }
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
      if ( i < 3 ) out << "property uint16 f_dc_" << i << '\n';
      else out << "property uint16 f_rest_" << i - 3 << '\n';
    }
    out << "end_header\n0 0 0";
    for ( size_t i = 0; i < components; ++i ) out << " 0";
    out << '\n';
  }
  PCCPointSet3 integerCloud;
  PCCPointSetGS floatCloud;
  bool ok = !integerCloud.read( path ) && !floatCloud.read( path );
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
  if ( !check( adaptation.sphericalHarmonicsTransform2D( input, params ) &&
                   input.getSphericalHarmonic( 0 )[1][0] == 2.0f,
               "SH transform accessed absent coefficients" ) )
    return false;

  PCCAdaptationParameters groups;
  groups.gsdTransform2dPresentFlag_ = true;
  groups.shCoefficientCount_ = 4;
  adaptation.initializeShTransformParams( groups );
  if ( !check( groups.shTrGrpRow_.empty(), "Partial SH created an invalid singleton row transform group" ) )
    return false;

  params.enableShNonUniformQuantization_ = true;
  params.enableAdaptiveShQuantization_ = false;
  params.shNumRegionsMinus1_.assign( 3, 0 );
  params.shStepSizes_.assign( 3, 0.0 );
  PCCPointSet3 quantized;
  quantized.addSphericalHarmonics();
  quantized.resize( 1 );
  return check( adaptation.quantizeSphericalHarmonics( input, quantized, params ) &&
                    quantized.getSphericalHarmonicsCount() == 1,
                "SH quantization did not preserve the count" );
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
  params.shCoefficientCount_ = 2;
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

static bool testPartialPrediction() {
  PCCPointSetGS cloud;
  cloud.addSphericalHarmonics();
  cloud.resize( 8 );
  cloud.setSphericalHarmonicsCount( 12 );
  for ( size_t p = 0; p < cloud.getPointCount(); ++p ) {
    float value = static_cast<float>( p ) - 3.0f;
    cloud.getSphericalHarmonic( p )[1][0]  = 100.0f * value;
    cloud.getSphericalHarmonic( p )[9][0]  = value;
    cloud.getSphericalHarmonic( p )[11][0] = value;
  }
  PCCAdaptationParameters params;
  PCCAdaptation adaptation;
  return check( adaptation.sphericalHarmonicsLinearPrediction( cloud, params ) &&
                    params.shPredictionEntries_.size() == 36 && params.shPredictionEntries_[27].usePrediction,
                "SH prediction did not support a partial coefficient count" );
}

int main() {
  for ( size_t count : { 1u, 4u, 16u } ) {
    if ( !testPointSet( count, true ) || !testPointSet( count, false ) ) return 1;
  }
  return testInvalidPointSet( 4 ) && testInvalidPointSet( 51 ) && testAdaptation() && testShDequantization() &&
                 testPartialPrediction()
             ? 0
             : 1;
}
