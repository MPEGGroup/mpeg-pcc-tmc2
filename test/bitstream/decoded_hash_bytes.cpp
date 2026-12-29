#include "PCCAtlasAdaptationParameterSetRbsp.h"
#define protected public
#include "PCCCodec.h"
#undef protected

#include <cmath>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <limits>
#include <vector>

using namespace pcc;

static void appendLittleEndian( std::vector<uint8_t> &bytes, uint32_t value, size_t byteCount ) {
  for ( size_t i = 0; i < byteCount; ++i ) { bytes.push_back( ( value >> ( 8 * i ) ) & 0xFF ); }
}

static void appendFloatBits( std::vector<uint8_t> &bytes, uint32_t bits ) { appendLittleEndian( bytes, bits, 4 ); }

static void appendFloatValue( std::vector<uint8_t> &bytes, float value ) {
  uint32_t bits = 0;
  std::memcpy( &bits, &value, sizeof( bits ) );
  appendFloatBits( bytes, bits );
}

static bool check( const std::vector<uint8_t> &actual, const std::vector<uint8_t> &expected, const char *testName ) {
  if ( actual == expected ) { return true; }
  std::cerr << testName << " produced " << actual.size() << " bytes; expected " << expected.size() << std::endl;
  return false;
}

static bool testAapsFlagsAndCanonicalFloatBits() {
  PCCCodec                        codec;
  AtlasAdaptationParameterSetRbsp aaps;
  aaps.setVpccGsExtensionFlag( true );
  auto &extension = aaps.getAapsVpccGsExtension();

  std::vector<uint8_t> actual;
  codec.aapsApplicationByteString( actual, aaps );
  if ( !check( actual, std::vector<uint8_t>( 10, 0 ), "Empty AAPS GS extension" ) ) { return false; }

  extension.setDequantizationPresentFlag( true );
  auto &dequantization = extension.getGsDequantization();
  dequantization.setMaxPosition( 0, std::numeric_limits<float>::quiet_NaN() );
  dequantization.setMinPosition( 0, -std::numeric_limits<float>::infinity() );
  actual.clear();
  codec.aapsApplicationByteString( actual, aaps );

  std::vector<uint8_t> expected = { 0, 0, 1 };
  appendFloatBits( expected, 0x7FC00000U );
  appendFloatBits( expected, 0xFF800000U );
  for ( size_t i = 0; i < 4; ++i ) { appendFloatBits( expected, 0 ); }
  expected.insert( expected.end(), 11, 0 );
  return check( actual, expected, "AAPS canonical float bits and presence flags" );
}

static bool testPredictionByteOrder() {
  PCCCodec                        codec;
  AtlasAdaptationParameterSetRbsp aaps;
  aaps.setVpccGsExtensionFlag( true );
  auto &extension      = aaps.getAapsVpccGsExtension();
  auto &dequantization = extension.getGsDequantization();
  dequantization.setShNumLvl( 1 );
  dequantization.setShNumChan( 0, 3 );
  extension.setPredEnableFlag( true );
  auto &prediction = extension.getGsPrediction();
  prediction.setShNumComponents( 3 );
  prediction.setUsePredictionFlag( 0, true );
  prediction.setNumPredSrcMinus1( 0, 0 );
  prediction.setPredCoeff( 0, 0, 1.5f );
  prediction.setPredSrcIdx( 0, 0, 2 );

  std::vector<uint8_t> actual;
  codec.aapsApplicationByteString( actual, aaps );
  const std::vector<uint8_t> expected = { 3, 1, 0, 0, 1, 1, 0, 0, 0, 0xC0, 0x3F, 2, 0, 0, 0, 0, 0, 0, 0 };
  return check( actual, expected, "AAPS SH prediction byte order" );
}

static bool testDequantTransitionDeltaAndGeometrySegmentSize() {
  PCCCodec                        codec;
  AtlasAdaptationParameterSetRbsp aaps;
  aaps.setVpccGsExtensionFlag( true );
  auto &extension = aaps.getAapsVpccGsExtension();
  extension.setDequantizationPresentFlag( true );
  auto &dequantization = extension.getGsDequantization();
  dequantization.setScalePresentFlag( true );
  dequantization.setScaleMultipleRegionsEnableFlag( true );
  dequantization.setScaleNumQuantRegionsMinus1( 0, 1 );
  dequantization.setScaleQuantRegionTransitionPoint( 0, 0, 9 );
  dequantization.setScaleQuantRegionTransitionPointDelta( 0, 0, 3 );
  dequantization.setScaleRegionStepSize( 0, 0, 0.5f );

  std::vector<uint8_t> actual;
  codec.aapsApplicationByteString( actual, aaps );
  std::vector<uint8_t> expected = { 0, 0, 1 };
  expected.insert( expected.end(), 24, 0 );
  expected.insert( expected.end(), { 0, 1 } );
  appendFloatValue( expected, 0.0f );
  appendFloatValue( expected, 0.0f );
  appendLittleEndian( expected, 3, 2 );
  appendFloatValue( expected, 0.5f );
  for ( size_t axis = 1; axis < 3; ++axis ) {
    appendFloatValue( expected, 0.0f );
    appendFloatValue( expected, 0.0f );
  }
  expected.insert( expected.end(), 9, 0 );
  if ( !check( actual, expected, "AAPS quantization transition delta" ) ) { return false; }

  extension.setDequantizationPresentFlag( false );
  extension.setGeometryPredictionPresentFlag( true );
  auto &geometryPrediction = extension.getGsGeometryPrediction();
  geometryPrediction.setGeometryPredictionEnableFlag( true );
  geometryPrediction.setGeometryPredictionSegmentVal( 0x1233 );
  actual.clear();
  codec.aapsApplicationByteString( actual, aaps );
  return check( actual, { 0, 0, 0, 0, 0, 0, 0, 1, 1, 0x34, 0x12, 0, 0, 0, 0 },
                "AAPS geometry prediction segment size" );
}

static bool testInverseColumnTransformBytes() {
  PCCCodec                        codec;
  AtlasAdaptationParameterSetRbsp aaps;
  aaps.setVpccGsExtensionFlag( true );
  auto &extension      = aaps.getAapsVpccGsExtension();
  auto &dequantization = extension.getGsDequantization();
  dequantization.setShNumLvl( 1 );
  dequantization.setShNumChan( 0, 3 );
  extension.setTransform2DPresentFlag( true );
  extension.getGs2DTransform().setTrColType( 0, 1 );

  std::vector<uint8_t> actual;
  codec.aapsApplicationByteString( actual, aaps );
  std::vector<uint8_t> expected = { 3, 1, 0, 0, 0, 1 };
  for ( float value : { 1.0f, 0.0f, 1.402f, 1.0f, -0.340f, -0.714f, 1.0f, 1.772f, 0.0f } ) {
    uint32_t bits = 0;
    std::memcpy( &bits, &value, sizeof( bits ) );
    appendFloatBits( expected, bits );
  }
  expected.insert( expected.end(), { 0, 0, 0, 0, 0, 0 } );
  return check( actual, expected, "AAPS inverse column transform" );
}

static bool testReducedKltBytes() {
  PCCCodec                        codec;
  AtlasAdaptationParameterSetRbsp aaps;
  aaps.setVpccGsExtensionFlag( true );
  auto &extension      = aaps.getAapsVpccGsExtension();
  auto &dequantization = extension.getGsDequantization();
  dequantization.setShNumLvl( 1 );
  dequantization.setShNumChan( 0, 3 );
  extension.setTransform2DPresentFlag( true );
  auto &transform = extension.getGs2DTransform();
  transform.setTrRowNumGroups( 1 );
  transform.setDimensionReductionEnableFlag( true );
  transform.setRowTrSizeMinus1( 0, 0 );
  transform.setTrRowGroupIdx( 0, 0, 0 );
  transform.setKltFlag( 0, true );
  transform.setNumOfRetainComponentsMinus1( 0, 1 );
  for ( size_t row = 0; row < 3; ++row ) {
    for ( size_t column = 0; column < 2; ++column ) {
      transform.setKltCoeff( 0, column, row, static_cast<float>( row * 2 + column + 1 ) );
    }
    transform.setKltMean( 0, row, static_cast<float>( row + 10 ) );
  }

  std::vector<uint8_t> actual;
  codec.aapsApplicationByteString( actual, aaps );
  std::vector<uint8_t> expected = { 3, 1, 0, 0, 0, 1, 1, 1, 1, 0, 1, 2 };
  for ( float value : { 1.0f, 2.0f, 3.0f, 4.0f, 5.0f, 6.0f } ) { appendFloatValue( expected, value ); }
  for ( float value : { 1.0f, 10.0f, 1.0f, 11.0f, 1.0f, 12.0f } ) { appendFloatValue( expected, value ); }
  expected.insert( expected.end(), { 0, 0, 0, 0 } );
  return check( actual, expected, "AAPS dimension-reduced KLT" );
}

static bool testProjectedPatchApplicationAndTileTypeWidth() {
  PCCCodec                 codec;
  std::vector<PatchParams> atlasPatchParams( 1 );
  atlasPatchParams[0].patchType_         = PROJECTED;
  atlasPatchParams[0].patch45DegreeMode_ = 2;
  std::vector<uint8_t> actual;
  codec.atlasPatchApplicationByteString( actual, 0, atlasPatchParams );
  if ( !check( actual, { 0, 2 }, "Atlas projected patch application" ) ) { return false; }

  std::vector<std::vector<PatchParams>> tilePatchParams( 1, std::vector<PatchParams>( 1 ) );
  tilePatchParams[0][0].patchType_         = PROJECTED;
  tilePatchParams[0][0].patch45DegreeMode_ = 2;
  actual.clear();
  codec.tilePatchApplicationByteString( actual, 0, 0, tilePatchParams );
  if ( !check( actual, { 0, 2 }, "Tile projected patch application" ) ) { return false; }

  actual.clear();
  codec.tilePatchCommonByteString( actual, 0, 0, tilePatchParams );
  return actual.size() == 24 && actual[0] == PROJECTED && actual[1] == 0;
}

int main() {
  if ( !testAapsFlagsAndCanonicalFloatBits() || !testPredictionByteOrder() ||
       !testDequantTransitionDeltaAndGeometrySegmentSize() || !testInverseColumnTransformBytes() ||
       !testReducedKltBytes() || !testProjectedPatchApplicationAndTileTypeWidth() ) {
    return 1;
  }
  return 0;
}
