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
#include "PCCBitstreamCommon.h"
#include "PCCBitstream.h"
#include "PCCPackedVideoExtension.h"
#include "PCCVpccExtension.h"
#include "PCCAtlasAdaptationParameterSetRbsp.h"
#include <map>
#include <iostream>
#include <string>
#include <vector>

// Exercise the syntax methods without adding a public production API.
#define private public
#include "PCCBitstreamReader.h"
#include "PCCBitstreamWriter.h"
#undef private

using namespace pcc;

struct TestCase {
  uint32_t              components;
  std::vector<uint32_t> mapping;
  std::string           expectedBits;
};

static bool check( bool condition, const std::string &message ) {
  if ( !condition ) { std::cerr << message << std::endl; }
  return condition;
}

static void appendBits( PCCBitstream &bitstream, const std::string &bits ) {
  for ( char bit : bits ) { bitstream.write( bit == '1', 1 ); }
}

static bool testCase( const TestCase &test ) {
  const std::string            sentinel = "10110";
  GsSphericalHarmonicsProperty source;
  source.setShExplicitMappingFlag( true );
  source.setTotalCodedComponentsMinus1( static_cast<uint32_t>( test.mapping.size() - 1 ) );
  source.resizeShMappingTable( test.mapping.size() );
  for ( size_t i = 0; i < test.mapping.size(); ++i ) { source.setShMappingTable( i, test.mapping[i] ); }

  PCCBitstream written;
  PCCBitstreamWriter::gsShProperty( written, source, test.components );
  appendBits( written, sentinel );
  written.beginning();
  for ( char bit : test.expectedBits + sentinel ) {
    if ( !check( written.read( 1 ) == static_cast<uint32_t>( bit == '1' ),
                 "Writer bit mismatch for " + std::to_string( test.components ) + " components" ) ) {
      return false;
    }
  }

  PCCBitstream encoded;
  appendBits( encoded, test.expectedBits + sentinel );
  encoded.beginning();
  GsSphericalHarmonicsProperty decoded;
  PCCBitstreamReader::gsShProperty( encoded, decoded, test.components );
  if ( !check( decoded == source, "Reader mapping mismatch for " + std::to_string( test.components ) + " components" ) )
    return false;
  for ( char bit : sentinel ) {
    if ( !check( encoded.read( 1 ) == static_cast<uint32_t>( bit == '1' ),
                 "Reader alignment mismatch for " + std::to_string( test.components ) + " components" ) ) {
      return false;
    }
  }
  return true;
}

static bool testImplicitMapping() {
  GsSphericalHarmonicsProperty source;
  PCCBitstream                 written;
  PCCBitstreamWriter::gsShProperty( written, source, 0 );
  appendBits( written, "10110" );
  written.beginning();
  if ( !check( written.read( 1 ) == 0 && written.read( 5 ) == 22, "Implicit mapping writer mismatch" ) ) return false;

  PCCBitstream encoded;
  appendBits( encoded, "010110" );
  encoded.beginning();
  GsSphericalHarmonicsProperty decoded;
  PCCBitstreamReader::gsShProperty( encoded, decoded, 0 );
  return check( !decoded.getShExplicitMappingFlag() && encoded.read( 5 ) == 22, "Implicit mapping reader mismatch" );
}

static bool testSharedShTransitionDeltas() {
  PCCBitstream encoded;
  encoded.writeUvlc( 0 );
  for ( int i = 0; i < 3; ++i ) {
    encoded.writeFloat( 0.0f );
    encoded.writeFloat( 1.0f );
  }
  encoded.write( 0, 1 );  // Rotation absent.
  encoded.write( 0, 1 );  // Scale absent.
  encoded.write( 0, 1 );  // Opacity absent.
  encoded.write( 1, 1 );  // SH present.
  encoded.write( 1, 1 );  // Multiple regions enabled.
  encoded.write( 1, 1 );  // Same number of regions.
  encoded.write( 1, 1 );  // Same transition points.
  encoded.write( 1, 1 );  // Same step sizes.
  encoded.write( 1, 1 );  // Same min/max.
  encoded.writeFloat( -1.0f );
  encoded.writeFloat( 1.0f );
  encoded.writeUvlc( 2 );  // Two transition points.
  encoded.writeUvlc( 3 );
  encoded.writeUvlc( 7 );
  encoded.writeFloat( 0.5f );
  encoded.writeFloat( 1.5f );
  encoded.write( 22, 5 );
  encoded.beginning();

  GsDequantization decoded;
  decoded.setShNumLvl( 2 );
  decoded.setShNumChan( 0, 2 );
  decoded.setShNumChan( 1, 2 );
  PCCBitstreamReader::gsDequantization( encoded, decoded );

  for ( int i = 0; i < 2; ++i ) {
    for ( int c = 0; c < 2; ++c ) {
      if ( !check( decoded.getNumQuantRegionsMinus1( i, c ) == 2, "Shared SH region count mismatch" ) ) return false;
      const uint16_t expectedDelta[2] = { 3, 7 };
      const uint16_t expectedPoint[2] = { 3, 10 };
      for ( int m = 0; m < 2; ++m ) {
        if ( !check( decoded.getQuantRegionTransitionPointDelta( i, c, m ) == expectedDelta[m] &&
                         decoded.getQuantRegionTransitionPoint( i, c, m ) == expectedPoint[m],
                     "Shared SH transition delta or absolute point was not inferred" ) )
          return false;
      }
    }
  }
  return check( encoded.read( 5 ) == 22, "Shared SH transition parsing lost following syntax alignment" );
}

static bool testKltMatrixOrder( bool reduced, bool explicitMapping ) {
  const float                  matrix[3][3] = { { 1, -2, 3 }, { 4, 5, -6 }, { 7, -8, 9 } };
  const int                    retained     = reduced ? 2 : 3;
  GsSphericalHarmonicsProperty property;
  property.setShExplicitMappingFlag( explicitMapping );
  Gs2DTransform source;
  source.setTrRowNumGroups( 1 );
  source.setDimensionReductionEnableFlag( reduced );
  source.setRowTrSizeMinus1( 0, 0 );
  source.setTrRowGroupIdx( 0, 0, 1 );
  source.setKltFlag( 0, 1 );
  source.setNumOfRetainComponentsMinus1( 0, retained - 1 );
  source.setTrColType( 0, 4 );
  for ( int y = 0; y < 3; ++y ) {
    for ( int x = 0; x < retained; ++x ) { source.setKltCoeff( 0, x, y, matrix[y][x] ); }
    source.setKltStdDev( 0, y, y + 2.0f );
    source.setKltMean( 0, y, y - 3.0f );
  }

  PCCBitstream expected;
  expected.write( 1, 2 );  // One group; NumShCoeffs is 2.
  expected.write( reduced, 1 );
  expected.write( 0, 4 );
  expected.write( 1, 4 );
  expected.write( 1, 1 );
  if ( reduced ) expected.write( retained - 1, 2 );
  for ( int y = 0; y < 3; ++y ) {
    for ( int x = 0; x < retained; ++x ) { expected.writeFloat( matrix[y][x] ); }
  }
  for ( int y = 0; y < 3; ++y ) {
    expected.writeFloat( y + 2.0f );
    expected.writeFloat( y - 3.0f );
  }
  expected.write( 4, 3 );
  expected.write( 22, 5 );
  const auto   position = expected.getPosition();
  const size_t numBits  = position.bytes_ * 8 + position.bits_;

  PCCBitstream written;
  PCCBitstreamWriter::gs2DTransform( written, source, property, 2 );
  written.write( 22, 5 );
  const auto writtenPosition = written.getPosition();
  bool writerOk = check( writtenPosition.bytes_ * 8 + writtenPosition.bits_ == numBits, "KLT writer length mismatch" );
  written.beginning();
  expected.beginning();
  for ( size_t bit = 0; writerOk && bit < numBits; ++bit ) {
    writerOk = check( written.read( 1 ) == expected.read( 1 ), "KLT writer matrix order mismatch" );
  }

  expected.beginning();
  Gs2DTransform decoded;
  PCCBitstreamReader::gs2DTransform( expected, decoded, property, 2 );
  for ( int y = 0; y < 3; ++y ) {
    for ( int x = 0; x < retained; ++x ) {
      if ( !check( decoded.getKltCoeff( 0, x, y ) == matrix[y][x], "KLT reader matrix order mismatch" ) ) return false;
    }
    if ( !check( decoded.getKltStdDev( 0, y ) == y + 2.0f && decoded.getKltMean( 0, y ) == y - 3.0f,
                 "KLT reader parameters mismatch" ) )
      return false;
  }
  const bool readerOk = check( ( !reduced || decoded.getNumOfRetainComponentsMinus1( 0 ) == retained - 1 ) &&
                                   decoded.getTrColType( 0 ) == 4 && expected.read( 5 ) == 22,
                               "KLT reader retained count or alignment mismatch" );
  return writerOk && readerOk;
}

static bool testReducedKltGroups( bool explicitMapping ) {
  GsSphericalHarmonicsProperty property;
  property.setShExplicitMappingFlag( explicitMapping );
  Gs2DTransform source;
  source.setTrRowNumGroups( 2 );
  source.setDimensionReductionEnableFlag( true );
  for ( int group = 0; group < 2; ++group ) {
    source.setRowTrSizeMinus1( group, 0 );
    source.setTrRowGroupIdx( group, 0, group );
    source.setKltFlag( group, 1 );
    source.setNumOfRetainComponentsMinus1( group, 1 - group );
    for ( int y = 0; y < 3; ++y ) {
      for ( int x = 0; x < 2 - group; ++x ) { source.setKltCoeff( group, x, y, 10 * group + 3 * y + x + 1 ); }
      source.setKltStdDev( group, y, y + 2.0f );
      source.setKltMean( group, y, y + group + 0.5f );
    }
  }
  source.setTrColType( 2, 3 );

  PCCBitstream expected;
  expected.write( 2, 2 );
  expected.write( 1, 1 );
  for ( int group = 0; group < 2; ++group ) {
    expected.write( 0, 4 );
    expected.write( group, 4 );
    expected.write( 1, 1 );
    expected.write( 1 - group, 2 );
    for ( int y = 0; y < 3; ++y ) {
      for ( int x = 0; x < 2 - group; ++x ) { expected.writeFloat( 10 * group + 3 * y + x + 1 ); }
    }
    for ( int y = 0; y < 3; ++y ) {
      if ( group != 0 ) expected.writeFloat( y + 2.0f );
      expected.writeFloat( y + group + 0.5f );
    }
  }
  expected.write( 3, 3 );
  expected.write( 22, 5 );
  const auto   position = expected.getPosition();
  const size_t numBits  = position.bytes_ * 8 + position.bits_;

  PCCBitstream written;
  PCCBitstreamWriter::gs2DTransform( written, source, property, 3 );
  written.write( 22, 5 );
  const auto writtenPosition = written.getPosition();
  if ( !check( writtenPosition.bytes_ * 8 + writtenPosition.bits_ == numBits,
               "Reduced KLT writer inserted an extra retained count" ) )
    return false;
  written.beginning();
  expected.beginning();
  for ( size_t bit = 0; bit < numBits; ++bit ) {
    if ( !check( written.read( 1 ) == expected.read( 1 ), "Reduced KLT writer bitstream mismatch" ) ) return false;
  }

  expected.beginning();
  Gs2DTransform decoded;
  PCCBitstreamReader::gs2DTransform( expected, decoded, property, 3 );
  for ( int group = 0; group < 2; ++group ) {
    if ( !check( decoded.getTrRowGroupIdx( group, 0 ) == group && decoded.getKltFlag( group ) == 1 &&
                     decoded.getNumOfRetainComponentsMinus1( group ) == 1 - group,
                 "Reduced KLT reader corrupted the following group or retained count" ) )
      return false;
    for ( int y = 0; y < 3; ++y ) {
      for ( int x = 0; x < 2 - group; ++x ) {
        if ( !check( decoded.getKltCoeff( group, x, y ) == 10 * group + 3 * y + x + 1,
                     "Reduced KLT reader matrix mismatch" ) )
          return false;
      }
      if ( !check( decoded.getKltMean( group, y ) == y + group + 0.5f &&
                       decoded.getKltStdDev( group, y ) == ( group == 0 ? 1.0f : y + 2.0f ),
                   "Reduced KLT reader mean or standard deviation mismatch" ) )
        return false;
    }
  }
  return check( decoded.getTrColType( 2 ) == 3 && expected.read( 5 ) == 22,
                "Reduced KLT reader corrupted following syntax" );
}

static bool testPrediction( uint32_t components, uint32_t sourceIndex, const std::string &indexBits ) {
  const std::string sentinel = "10110";
  const std::string expected =
      "1"
      "0000" +
      indexBits + "00111111100000000000000000000000" + std::string( components - 1, '0' );
  GsPrediction source;
  source.setShNumComponents( components );
  source.setUsePredictionFlag( 0, true );
  source.setNumPredSrcMinus1( 0, 0 );
  source.setPredSrcIdx( 0, 0, sourceIndex );
  source.setPredCoeff( 0, 0, 1.0f );

  PCCBitstream written;
  PCCBitstreamWriter::gsPrediction( written, source, components );
  appendBits( written, sentinel );
  written.beginning();
  for ( char bit : expected + sentinel ) {
    if ( !check( written.read( 1 ) == static_cast<uint32_t>( bit == '1' ), "Prediction writer bit mismatch" ) )
      return false;
  }

  PCCBitstream encoded;
  appendBits( encoded, expected + sentinel );
  encoded.beginning();
  GsPrediction decoded;
  PCCBitstreamReader::gsPrediction( encoded, decoded, components );
  return check(
      decoded.getPredSrcIdx( 0, 0 ) == sourceIndex && decoded.getPredCoeff( 0, 0 ) == 1.0f && encoded.read( 5 ) == 22,
      "Prediction reader value or alignment mismatch" );
}

static bool testAaps() {
  AapsVpccGsExtension source;
  source.setDequantizationPresentFlag( true );
  source.setShPropertyPresentFlag( true );
  auto &dequant = source.getGsDequantization();
  dequant.setShNumLvl( 2 );
  dequant.setShNumChan( 0, 3 );
  dequant.setShNumChan( 1, 3 );
  dequant.setShPresentFlag( true );
  auto &property = source.getGsShProperty();
  property.setShExplicitMappingFlag( true );
  property.setTotalCodedComponentsMinus1( 1 );
  property.resizeShMappingTable( 2 );
  property.setShMappingTable( 0, 5 );
  property.setShMappingTable( 1, 0 );

  PCCBitstream bitstream;
  PCCBitstreamWriter::aapsVpccGsExtension( bitstream, source );
  bitstream.beginning();
  AapsVpccGsExtension decoded;
  PCCBitstreamReader::aapsVpccGsExtension( bitstream, decoded );
  return check( decoded.getGsDequantization().getShNumLvl() == 2 &&
                    decoded.getGsDequantization().getShNumChan( 0 ) == 3 &&
                    decoded.getGsDequantization().getShNumChan( 1 ) == 3 && decoded.getGsShProperty() == property,
                "AAPS component count or mapping mismatch" );
}

static bool testAapsWithoutDequantization() {
  AapsVpccGsExtension source;
  source.setShPropertyPresentFlag( true );
  source.setPredEnableFlag( true );
  auto &dequant = source.getGsDequantization();
  dequant.setShNumLvl( 1 );
  dequant.setShNumChan( 0, 3 );
  auto &prediction = source.getGsPrediction();
  prediction.setShNumComponents( 3 );
  prediction.setUsePredictionFlag( 0, true );
  prediction.setNumPredSrcMinus1( 0, 0 );
  prediction.setPredSrcIdx( 0, 0, 2 );
  prediction.setPredCoeff( 0, 0, 1.0f );

  PCCBitstream bitstream;
  PCCBitstreamWriter::aapsVpccGsExtension( bitstream, source );
  appendBits( bitstream, "10110" );
  bitstream.beginning();
  AapsVpccGsExtension decoded;
  PCCBitstreamReader::aapsVpccGsExtension( bitstream, decoded );
  auto &decodedDequant = decoded.getGsDequantization();
  return check( !decoded.getDequantizationPresentFlag() && decodedDequant.getShNumLvl() == 1 &&
                    decodedDequant.getShNumChan( 0 ) == 3 && decoded.getGsPrediction().getShNumComponents() == 3 &&
                    decoded.getGsPrediction().getPredSrcIdx( 0, 0 ) == 2 && bitstream.read( 5 ) == 22,
                "AAPS SH counts or following prediction syntax were incorrect without dequantization" );
}

static bool testAapsPrediction() {
  AapsVpccGsExtension source;
  source.setDequantizationPresentFlag( true );
  source.setPredEnableFlag( true );
  auto &dequant = source.getGsDequantization();
  dequant.setShNumLvl( 2 );
  dequant.setShNumChan( 0, 3 );
  dequant.setShNumChan( 1, 3 );
  auto &prediction = source.getGsPrediction();
  prediction.setShNumComponents( 6 );
  prediction.setUsePredictionFlag( 0, true );
  prediction.setNumPredSrcMinus1( 0, 0 );
  prediction.setPredSrcIdx( 0, 0, 5 );
  prediction.setPredCoeff( 0, 0, 1.0f );

  PCCBitstream bitstream;
  PCCBitstreamWriter::aapsVpccGsExtension( bitstream, source );
  appendBits( bitstream, "10110" );
  bitstream.beginning();
  AapsVpccGsExtension decoded;
  PCCBitstreamReader::aapsVpccGsExtension( bitstream, decoded );
  return check( decoded.getGsPrediction().getShNumComponents() == 6 &&
                    decoded.getGsPrediction().getPredSrcIdx( 0, 0 ) == 5 && bitstream.read( 5 ) == 22,
                "AAPS prediction count or alignment mismatch" );
}

static bool testLargeAapsCounts() {
  for ( bool manyBands : { false, true } ) {
    AapsVpccGsExtension source;
    source.setDequantizationPresentFlag( true );
    auto &dequant = source.getGsDequantization();
    dequant.setShNumLvl( manyBands ? 16 : 1 );
    if ( manyBands )
      dequant.setShNumChan( 15, 93 );
    else
      dequant.setShNumChan( 0, 3 );
    PCCBitstream bitstream;
    PCCBitstreamWriter::aapsVpccGsExtension( bitstream, source );
    appendBits( bitstream, "10110" );
    bitstream.beginning();
    AapsVpccGsExtension decoded;
    PCCBitstreamReader::aapsVpccGsExtension( bitstream, decoded );
    auto &counts = decoded.getGsDequantization();
    if ( !check( counts.getShNumLvl() == ( manyBands ? 16u : 1u ) &&
                     counts.getShNumChan( manyBands ? 15 : 0 ) == ( manyBands ? 93u : 3u ) && bitstream.read( 5 ) == 22,
                 "AAPS SH counts or alignment were incorrect" ) )
      return false;
  }
  return true;
}

static bool testGeneralProfileBands() {
  AapsVpccGsExtension source;
  auto               &bands = source.getGsDequantization();
  bands.setShNumLvl( 5 );
  for ( int i = 0; i < 5; ++i ) { bands.setShNumChan( i, 3 ); }
  PCCBitstream bits;
  PCCBitstreamWriter::aapsVpccGsExtension( bits, source );
  bits.write( 22, 5 );
  bits.beginning();
  AapsVpccGsExtension decoded;
  PCCBitstreamReader::aapsVpccGsExtension( bits, decoded );
  return check( decoded.getGsDequantization().getShNumLvl() == 5 && bits.read( 5 ) == 22,
                "General profile band count was rejected" );
}

static bool testEmptyFirstBand() {
  AapsVpccGsExtension source;
  source.setDequantizationPresentFlag( true );
  auto &bands = source.getGsDequantization();
  bands.setShNumLvl( 2 );
  bands.setShNumChan( 0, 0 );
  bands.setShNumChan( 1, 3 );
  bands.setShPresentFlag( true );
  for ( int channel = 0; channel < 3; ++channel ) {
    bands.setMinSh( 1, channel, channel + 1 );
    bands.setMaxSh( 1, channel, channel + 10 );
  }
  PCCBitstream bits;
  PCCBitstreamWriter::aapsVpccGsExtension( bits, source );
  bits.write( 22, 5 );
  bits.beginning();
  AapsVpccGsExtension decoded;
  PCCBitstreamReader::aapsVpccGsExtension( bits, decoded, true );
  return check( decoded.getGsDequantization().getShNumChan( 0 ) == 0 &&
                    decoded.getGsDequantization().getMinSh( 1, 2 ) == 3 && bits.read( 5 ) == 22,
                "Empty first SH band was not decoded correctly" );
}

static bool testLargeTransform() {
  Gs2DTransform source;
  for ( size_t i = 0; i < 17; ++i ) source.setTrColType( i, i % 5 );
  GsSphericalHarmonicsProperty mapping;
  PCCBitstream                 bitstream;
  PCCBitstreamWriter::gs2DTransform( bitstream, source, mapping, 17 );
  appendBits( bitstream, "10110" );
  bitstream.beginning();
  Gs2DTransform decoded;
  PCCBitstreamReader::gs2DTransform( bitstream, decoded, mapping, 17 );
  for ( size_t i = 0; i < 17; ++i ) {
    if ( !check( decoded.getTrColType( i ) == i % 5, "SH column transform count was truncated" ) ) return false;
  }
  return check( bitstream.read( 5 ) == 22, "SH transform alignment mismatch" );
}

static bool testGeometryPrediction() {
  struct GeometryCase {
    bool        enabled;
    uint32_t    segmentValue;
    std::string expectedBits;
  };
  const std::vector<GeometryCase> cases = {
      { false, 0, "0" },
      { false, 256, "0" },
      { true, 0, "11" },
      { true, 5, "100110" },
      { true, 255, "100000000100000000" },
      { true, 256, "100000000100000001" },
      { true, 65536,
        "1"
        "0000000000000000"
        "10000000000000001" },
  };
  const std::string sentinel = "10110";
  for ( const auto &test : cases ) {
    for ( uint32_t offset : { 0u, 3u, 7u } ) {
      GsGeometryPrediction source;
      source.setGeometryPredictionEnableFlag( test.enabled );
      source.setGeometryPredictionSegmentVal( test.segmentValue );
      PCCBitstream written;
      written.write( 0, offset );
      PCCBitstreamWriter::gsGeometryPrediction( written, source );
      appendBits( written, sentinel );
      written.beginning();
      written.read( offset );
      for ( char bit : test.expectedBits + sentinel ) {
        if ( !check( written.read( 1 ) == static_cast<uint32_t>( bit == '1' ),
                     "Geometry prediction writer bit mismatch" ) )
          return false;
      }

      PCCBitstream input;
      input.write( 0, offset );
      appendBits( input, test.expectedBits + sentinel );
      input.beginning();
      input.read( offset );
      GsGeometryPrediction decoded;
      decoded.setGeometryPredictionSegmentVal( 99 );
      PCCBitstreamReader::gsGeometryPrediction( input, decoded );
      if ( !check( decoded.getGeometryPredictionEnableFlag() == test.enabled &&
                       decoded.getGeometryPredictionSegmentVal() == ( test.enabled ? test.segmentValue : 0 ) &&
                       input.read( 5 ) == 22,
                   "Geometry prediction reader value or alignment mismatch" ) )
        return false;
    }
  }

  const std::string fields =
      "1"
      "0000001"
      "1"
      "0"
      "00000000"
      "0";
  AapsVpccGsExtension source;
  source.setGeometryPredictionPresentFlag( true );
  source.getGsGeometryPrediction().setGeometryPredictionSegmentVal( 256 );
  PCCBitstream written;
  PCCBitstreamWriter::aapsVpccGsExtension( written, source );
  appendBits( written, sentinel );
  written.beginning();
  for ( char bit : fields + sentinel ) {
    if ( !check( written.read( 1 ) == static_cast<uint32_t>( bit == '1' ),
                 "AAPS geometry prediction writer bit mismatch" ) )
      return false;
  }
  PCCBitstream input;
  appendBits( input, fields + sentinel );
  input.beginning();
  AapsVpccGsExtension decoded;
  decoded.getGsGeometryPrediction().setGeometryPredictionSegmentVal( 99 );
  PCCBitstreamReader::aapsVpccGsExtension( input, decoded );
  return check( decoded.getGeometryPredictionPresentFlag() &&
                    !decoded.getGsGeometryPrediction().getGeometryPredictionEnableFlag() &&
                    decoded.getGsGeometryPrediction().getGeometryPredictionSegmentVal() == 0 && input.read( 5 ) == 22,
                "AAPS geometry prediction reader value or alignment mismatch" );
}

static bool testGsExtension() {
  const std::string fields =
      "1"
      "0000000"
      "1"
      "0"
      "00000000";
  const std::string   sentinel = "10110";
  AapsVpccGsExtension source;
  for ( uint32_t offset : { 0u, 6u } ) {
    PCCBitstream written;
    written.write( 0, offset );
    PCCBitstreamWriter::aapsVpccGsExtension( written, source );
    appendBits( written, sentinel );
    written.beginning();
    written.read( offset );
    for ( char bit : fields + sentinel ) {
      if ( !check( written.read( 1 ) == static_cast<uint32_t>( bit == '1' ), "GS extension writer bit mismatch" ) )
        return false;
    }

    PCCBitstream input;
    input.write( 0, offset );
    appendBits( input, fields + sentinel );
    input.beginning();
    input.read( offset );
    AapsVpccGsExtension decoded;
    PCCBitstreamReader::aapsVpccGsExtension( input, decoded );
    if ( !check( decoded.getReservedZero8bits() == 0 && input.read( 5 ) == 22,
                 "GS extension reader alignment mismatch" ) )
      return false;
  }

  for ( const auto &reserved : { std::string( "1" ), std::string( "011"
                                                                  "10101010"
                                                                  "01010101" ) } ) {
    PCCBitstream input;
    appendBits( input,
                "1"
                "0000000"
                "1"
                "0"
                "00000001" +
                    reserved + sentinel );
    input.beginning();
    AapsVpccGsExtension decoded;
    PCCBitstreamReader::aapsVpccGsExtension( input, decoded );
    if ( !check( decoded.getReservedZero8bits() == 1 && input.read( 5 ) == 22,
                 "GS extension reserved data or alignment mismatch" ) )
      return false;
  }
  return true;
}

static bool testAapsRbsp() {
  const std::string prefix =
      "1"
      "1"
      "0"
      "1"
      "000000";
  const std::string gs =
      "1"
      "0000000"
      "1"
      "0"
      "00000000";
  const std::string               expected = prefix + gs + "1000";
  AtlasAdaptationParameterSetRbsp source;
  source.setExtensionFlag( true );
  source.setVpccGsExtensionFlag( true );
  PCCBitstream       written;
  PCCBitstreamWriter writer;
  writer.atlasAdaptationParameterSetRbsp( source, written );
  if ( !check( written.getPosition().bytes_ == 4 && written.getPosition().bits_ == 0, "AAPS RBSP length mismatch" ) )
    return false;
  written.beginning();
  for ( char bit : expected ) {
    if ( !check( written.read( 1 ) == static_cast<uint32_t>( bit == '1' ), "AAPS RBSP writer bit mismatch" ) )
      return false;
  }

  PCCBitstream fixture;
  appendBits( fixture,
              "1"
              "1"
              "0"
              "1"
              "100010"
              "1"
              "0000000"
              "1"
              "0"
              "00000001"
              "011"
              "10101010"
              "01010101"
              "01011"
              "1" );
  while ( !fixture.byteAligned() ) { fixture.write( 0, 1 ); }
  const auto           size = fixture.getPosition().bytes_;
  std::vector<uint8_t> bytes( fixture.buffer(), fixture.buffer() + size );
  PCCBitstream         input;
  input.initialize( bytes );
  AtlasAdaptationParameterSetRbsp decoded;
  PCCBitstreamReader              reader;
  reader.atlasAdaptationParameterSetRbsp( decoded, input );
  return check( decoded.getExtension6Bits() == 34 && decoded.getAapsVpccGsExtension().getReservedZero8bits() == 1 &&
                    input.getPosition().bytes_ == size && input.getPosition().bits_ == 0,
                "AAPS RBSP extension parsing mismatch" );
}

int main( int argc, char **argv ) {
  if ( argc == 2 ) {
    PCCBitstream                 bitstream;
    GsSphericalHarmonicsProperty property;
    if ( std::string( argv[1] ) == "zero-reader" ) {
      appendBits( bitstream, "1" );
      bitstream.beginning();
      PCCBitstreamReader::gsShProperty( bitstream, property, 0 );
    } else if ( std::string( argv[1] ) == "zero-writer" ) {
      property.setShExplicitMappingFlag( true );
      PCCBitstreamWriter::gsShProperty( bitstream, property, 0 );
    } else if ( std::string( argv[1] ) == "reserved-writer" ) {
      AapsVpccGsExtension extension;
      extension.setReservedZero8bits( 1 );
      PCCBitstreamWriter::aapsVpccGsExtension( bitstream, extension );
    } else if ( std::string( argv[1] ) == "reserved-truncated" ) {
      appendBits( bitstream,
                  "1"
                  "0000000"
                  "1"
                  "0"
                  "00000001"
                  "011"
                  "10101010" );
      const auto           position = bitstream.getPosition();
      const auto           size     = position.bytes_ + ( position.bits_ != 0 );
      std::vector<uint8_t> bytes( bitstream.buffer(), bitstream.buffer() + size );
      PCCBitstream         input;
      input.initialize( bytes );
      AapsVpccGsExtension extension;
      PCCBitstreamReader::aapsVpccGsExtension( input, extension );
    } else if ( std::string( argv[1] ) == "reserved-length-truncated" ||
                std::string( argv[1] ) == "reserved-length-overflow" ) {
      appendBits( bitstream,
                  "000000"
                  "1"
                  "0000000"
                  "1"
                  "0"
                  "00000001" );
      if ( std::string( argv[1] ) == "reserved-length-overflow" ) { appendBits( bitstream, std::string( 32, '0' ) ); }
      std::vector<uint8_t> bytes( bitstream.buffer(), bitstream.buffer() + bitstream.getPosition().bytes_ );
      PCCBitstream         input;
      input.initialize( bytes );
      input.read( 6 );
      AapsVpccGsExtension extension;
      PCCBitstreamReader::aapsVpccGsExtension( input, extension );
    } else if ( std::string( argv[1] ) == "shared-empty-reader" || std::string( argv[1] ) == "shared-empty-writer" ) {
      GsDequantization dequant;
      dequant.setShNumLvl( 2 );
      dequant.setShNumChan( 0, 0 );
      dequant.setShNumChan( 1, 3 );
      if ( std::string( argv[1] ) == "shared-empty-writer" ) {
        dequant.setShPresentFlag( true );
        dequant.setShSameMinMaxFlag( true );
        PCCBitstreamWriter::gsDequantization( bitstream, dequant );
      } else {
        bitstream.writeUvlc( 0 );
        for ( int i = 0; i < 6; ++i ) { bitstream.writeFloat( 0 ); }
        appendBits( bitstream, "000101" );
        bitstream.beginning();
        PCCBitstreamReader::gsDequantization( bitstream, dequant );
      }
    } else if ( std::string( argv[1] ) == "bands-recgs" || std::string( argv[1] ) == "bands-general" ||
                std::string( argv[1] ) == "channels-limit" || std::string( argv[1] ) == "channels-multiple" ) {
      const std::string mode = argv[1];
      bitstream.writeUvlc( mode == "bands-recgs" ? 5 : mode == "bands-general" ? 17 : 1 );
      if ( mode == "channels-limit" || mode == "channels-multiple" ) {
        bitstream.writeUvlc( mode == "channels-limit" ? 6 : 2 );
      }
      bitstream.beginning();
      AapsVpccGsExtension extension;
      PCCBitstreamReader::aapsVpccGsExtension( bitstream, extension, mode == "bands-recgs" );
    } else {
      return 2;
    }
    return 0;
  }

  if ( !testGeneralProfileBands() || !testEmptyFirstBand() ) return 1;
  const std::vector<TestCase> cases = {
      { 1, { 0 }, "1" },
      { 3,
        { 2, 0, 1 },
        "1"
        "10"
        "10"
        "00"
        "01" },
      { 4,
        { 3, 0 },
        "1"
        "01"
        "11"
        "00" },
      { 5,
        { 4, 1 },
        "1"
        "001"
        "100"
        "001" },
      { 16,
        { 15, 0 },
        "1"
        "0001"
        "1111"
        "0000" },
      { 17,
        { 16, 0 },
        "1"
        "00001"
        "10000"
        "00000" },
      { 48,
        { 47, 0, 31 },
        "1"
        "000010"
        "101111"
        "000000"
        "011111" },
  };
  for ( const auto &test : cases ) {
    if ( !testCase( test ) ) return 1;
  }
  return testImplicitMapping() && testSharedShTransitionDeltas() && testKltMatrixOrder( false, false ) &&
                 testKltMatrixOrder( false, true ) && testKltMatrixOrder( true, false ) &&
                 testKltMatrixOrder( true, true ) && testReducedKltGroups( false ) && testReducedKltGroups( true ) &&
                 testPrediction( 3, 1, "01" ) && testPrediction( 12, 11, "1011" ) &&
                 testPrediction( 48, 47, "101111" ) && testAaps() && testAapsWithoutDequantization() &&
                 testAapsPrediction() && testLargeAapsCounts() && testLargeTransform() && testGeometryPrediction() &&
                 testGsExtension() && testAapsRbsp()
             ? 0
             : 1;
}
