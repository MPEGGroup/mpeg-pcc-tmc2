#include "PCCGSHlsBuilder.h"
#include "PCCBitstream.h"

#include <cmath>
#include <iostream>

#define private public
#include "PCCBitstreamReader.h"
#include "PCCBitstreamWriter.h"
#undef private

using namespace pcc;

static bool check( bool condition, const char *message ) {
  if ( !condition ) { std::cerr << message << '\n'; }
  return condition;
}

static bool testEncoderRanges( bool fourComponents, bool shared ) {
  PCCAdaptationParameters params;
  params.rotQuaternionRepresentationType_ = fourComponents;
  params.enableOpacityQuantization_       = false;
  params.enableShQuantization_            = false;
  params.enableScaleQuantization_         = false;
  params.computedRotationMin_ =
      shared ? std::array<double, 4>{ -1, -1, -1, -1 } : std::array<double, 4>{ -4, -1, -2, -3 };
  params.computedRotationMax_ = shared ? std::array<double, 4>{ 1, 1, 1, 1 } : std::array<double, 4>{ 4, 1, 2, 3 };
  params.rotationLimitMin_    = params.computedRotationMin_;
  params.rotationLimitMax_    = params.computedRotationMax_;
  params.rotationBitDepth_    = 8;
  PCCPointSetGS original;
  original.resize( 1 );
  original.addRotations();
  original.setRotation( 0, fourComponents ? GSRotation( shared ? 1 : 4, 1, shared ? -1 : -2, shared ? 1 : 3 )
                                          : GSRotation( 1, shared ? 1 : 4, -1, shared ? 1 : 2 ) );
  PCCPointSet3 quantized;
  quantized.resize( 1 );
  quantized.addRotations();
  PCCAdaptation adaptation;
  if ( !check( adaptation.quantizeRotations( original, quantized, params ) && quantized.getRotation( 0 )[0][0] == 255 &&
                   quantized.getRotation( 0 )[0][1] == 0 && quantized.getRotation( 0 )[0][2] == 255 &&
                   ( !fourComponents || quantized.getRotation( 0 )[1][0] == 255 ),
               "Rotation quantization used the wrong component ranges" ) )
    return false;
  PCCHighLevelSyntax hls;
  hls.allocateAtlasHLS( 1 );
  PCCGSEncoderParameters encoderParams;
  PCCGSHlsBuilder        builder;
  builder.replaceAtlasAapsHls( hls, encoderParams, params );
  auto &dequant = hls.getAtlasAdaptationParameterSet( 1 ).getAapsVpccGsExtension().getGsDequantization();

  PCCBitstream bits;
  PCCBitstreamWriter::gsDequantization( bits, dequant );
  bits.write( 22, 5 );
  bits.beginning();
  if ( !check( bits.readUvlc() == 0, "Incorrect dequantization method" ) ) return false;
  for ( int i = 0; i < 6; ++i ) { bits.readFloat(); }
  if ( !check( bits.read( 1 ) == 1 && bits.read( 1 ) == shared && bits.read( 1 ) == fourComponents,
               "Incorrect rotation syntax flags" ) )
    return false;
  const float distinctFour[]  = { 1, 2, 3, 4 };
  const float distinctThree[] = { 4, 1, 2 };
  for ( int i = 0; i < ( shared ? 1 : ( fourComponents ? 4 : 3 ) ); ++i ) {
    const float expected = shared ? 1 : ( fourComponents ? distinctFour[i] : distinctThree[i] );
    if ( !check( bits.readFloat() == -expected && bits.readFloat() == expected,
                 "Encoded rotation range order does not match attribute dimensions" ) )
      return false;
  }
  bits.beginning();
  GsDequantization decoded;
  PCCBitstreamReader::gsDequantization( bits, decoded );
  if ( !check( bits.read( 5 ) == 22 && decoded.getRotationPresentFlag() &&
                   decoded.getRotQuaternionRepresentationTypeFlag() == fourComponents &&
                   decoded.getRotSameMinMaxFlag() == shared,
               "Rotation syntax flags or alignment mismatch" ) )
    return false;

  for ( int i = 0; i < ( fourComponents ? 4 : 3 ); ++i ) {
    const float expected = shared ? 1 : ( fourComponents ? distinctFour[i] : distinctThree[i] );
    if ( !check( decoded.getMinRotation( i ) == -expected && decoded.getMaxRotation( i ) == expected,
                 "Encoder signalled ranges in the wrong attribute dimension order" ) )
      return false;
  }
  return true;
}

static bool testDecoderRanges( bool fourComponents, bool shared ) {
  AtlasAdaptationParameterSetRbsp aaps;
  AtlasSequenceParameterSetRbsp   asps;
  AttributeInformation            attributes;
  attributes.setAttributeCount( 1 );
  attributes.allocate();
  attributes.setAttributeTypeId( 0, ATTR_ROTATION );
  attributes.setAttribute2dBitdepthMinus1( 0, 7 );
  auto &ext = aaps.getAapsVpccGsExtension();
  ext.setDequantizationPresentFlag( true );
  auto        &dequant = ext.getGsDequantization();
  PCCBitstream bits;
  bits.writeUvlc( 0 );
  for ( int i = 0; i < 6; ++i ) { bits.writeFloat( 0 ); }
  bits.write( 1, 1 );
  bits.write( shared, 1 );
  bits.write( fourComponents, 1 );
  for ( int i = 0; i < ( shared ? 1 : ( fourComponents ? 4 : 3 ) ); ++i ) {
    bits.writeFloat( -float( i + 1 ) );
    bits.writeFloat( float( i + 1 ) );
  }
  bits.write( 0, 3 );
  bits.write( 22, 5 );
  bits.beginning();
  PCCBitstreamReader::gsDequantization( bits, dequant );
  if ( !check( bits.read( 5 ) == 22, "Independent rotation syntax was not parsed correctly" ) ) return false;

  const auto              params = PCCAdaptation::deriveParameters( aaps, asps, attributes );
  PCCAdaptationParameters decoderParams;
  PCCAdaptation::loadRotationDequantizationParameters( dequant, decoderParams );
  if ( !check( params.computedRotationMin_ == decoderParams.computedRotationMin_ &&
                   params.computedRotationMax_ == decoderParams.computedRotationMax_,
               "Decoder and conformance rotation parameters differ" ) )
    return false;

  PCCPointSet3 input;
  input.resize( 1 );
  input.addRotations();
  input.getRotation( 0 )[0] = { 255, 0, 255 };
  input.getRotation( 0 )[1] = { 255, 0, 0 };
  PCCPointSetGS output;
  output.resize( 1 );
  output.addRotations();
  PCCAdaptation adaptation;
  if ( !check( adaptation.dequantizeRotations( input, output, params ), "Rotation dequantization failed" ) )
    return false;
  const double x        = 1;
  const double y        = shared ? -1 : -2;
  const double z        = shared ? 1 : 3;
  const double w        = fourComponents && !shared ? 4 : 1;
  const double norm     = std::sqrt( w * w + x * x + y * y + z * z );
  const auto  &rotation = output.getRotation( 0 );
  return check( std::fabs( rotation.w - w / norm ) < 1e-6 && std::fabs( rotation.x - x / norm ) < 1e-6 &&
                    std::fabs( rotation.y - y / norm ) < 1e-6 && std::fabs( rotation.z - z / norm ) < 1e-6,
                "Rotation reconstruction differs from H.13.3 and H.13.6" );
}

int main() {
  for ( bool fourComponents : { false, true } ) {
    for ( bool shared : { false, true } ) {
      if ( !testEncoderRanges( fourComponents, shared ) || !testDecoderRanges( fourComponents, shared ) ) return 1;
    }
  }
  return 0;
}
