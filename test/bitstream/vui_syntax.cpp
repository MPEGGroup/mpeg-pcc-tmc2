#include "PCCBitstreamCommon.h"
#include "PCCBitstream.h"
#include "PCCVUIParameters.h"
#include "PCCPackedVideoExtension.h"
#include "PCCVpccExtension.h"
#include "PCCAtlasAdaptationParameterSetRbsp.h"
#include "PCCGSHlsBuilder.h"
#include <iostream>
#include <map>
#include <string>
#include <vector>

#define private public
#include "PCCBitstreamReader.h"
#include "PCCBitstreamWriter.h"
#undef private

using namespace pcc;

static bool testBuilderAnchorWithoutDisplayBox() {
  PCCHighLevelSyntax hls;
  hls.allocateAtlasHLS( 1 );
  PCCGSEncoderParameters params;
  params.aspsVuiParametersPresentFlag_ = true;
  params.vuiDisplayBoxInfoPresentFlag_ = false;
  params.vuiAnchorPointPresentFlag_    = true;
  params.vuiAnchorPointX_              = 7;
  params.vuiAnchorPointY_              = 8;
  params.vuiAnchorPointZ_              = 9;
  PCCGSHlsBuilder builder;
  builder.replaceAtlasAspsHls( hls, params );
  auto &vui = hls.getAtlasSequenceParameterSet( 1 ).getVuiParameters();
  if ( vui.getDisplayBoxInfoPresentFlag() || !vui.getAnchorPointPresentFlag() || vui.getAnchorPoint( 0 ) != 7 ||
       vui.getAnchorPoint( 1 ) != 8 || vui.getAnchorPoint( 2 ) != 9 ) {
    std::cerr << "GS HLS builder lost anchor point without a display box\n";
    return false;
  }
  return true;
}

static bool testHrd( int mode ) {
  HrdParameters source;
  std::string   bits;
  if ( mode == 0 ) {
    source.setFixedAtlasRateGeneralFlag( 0, true );
    source.setFixedAtlasRateWithinCasFlag( 0, false );
    source.setLowDelayFlag( 0, true );
    source.setElementalDurationInTcMinus1( 0, 4 );
    source.setCabCntMinus1( 0, 2 );
    bits = "00100101011";
  } else if ( mode == 1 ) {
    source.setNalParametersPresentFlag( true );
    source.setAclParametersPresentFlag( true );
    source.setBitRateScale( 2 );
    source.setCabSizeScale( 3 );
    source.setLowDelayFlag( 0, true );
    source.setCabCntMinus1( 0, 9 );
    auto &nal = source.getHdrSubLayerParameters( 0, 0 );
    auto &acl = source.getHdrSubLayerParameters( 1, 0 );
    nal.allocate( 1 );
    nal.setBitRateValueMinus1( 0, 0 );
    nal.setCabSizeValueMinus1( 0, 1 );
    nal.setCbrFlag( 0, true );
    acl.allocate( 1 );
    acl.setBitRateValueMinus1( 0, 2 );
    acl.setCabSizeValueMinus1( 0, 3 );
    acl.setCbrFlag( 0, false );
    bits = "110010001100110101011001000";
  } else if ( mode == 2 ) {
    source.setFixedAtlasRateWithinCasFlag( 0, true );
    source.setLowDelayFlag( 0, true );
    source.setElementalDurationInTcMinus1( 0, 2 );
    source.setCabCntMinus1( 0, 1 );
    bits = "0001011010";
  } else if ( mode == 3 ) {
    source.setNalParametersPresentFlag( true );
    source.setCabCntMinus1( 0, 2 );
    auto &nal = source.getHdrSubLayerParameters( 0, 0 );
    nal.allocate( 3 );
    for ( size_t j = 0; j < 3; ++j ) {
      nal.setBitRateValueMinus1( j, j );
      nal.setCabSizeValueMinus1( j, j + 1 );
      nal.setCbrFlag( j, j == 1 );
    }
    bits = "1000000000000011101000100111011001000";
  } else {
    source.setFixedAtlasRateGeneralFlag( 0, true );
    source.setElementalDurationInTcMinus1( 0, 2047 );
    source.setCabCntMinus1( 0, 31 );
    bits = "0010000000000010000000000000000100000";
  }
  const std::string sentinel = "10110";

  PCCBitstream       written;
  PCCBitstreamWriter writer;
  writer.hrdParameters( written, source );
  written.write( 22, 5 );
  written.beginning();
  for ( char bit : bits + sentinel ) {
    if ( written.read( 1 ) != static_cast<uint32_t>( bit == '1' ) ) {
      std::cerr << "HRD writer syntax mismatch, mode " << mode << '\n';
      return false;
    }
  }

  PCCBitstream encoded;
  for ( char bit : bits + sentinel ) { encoded.write( bit == '1', 1 ); }
  encoded.beginning();
  HrdParameters decoded;
  decoded.setFixedAtlasRateWithinCasFlag( 0, mode != 2 );
  decoded.setLowDelayFlag( 0, true );
  decoded.setCabCntMinus1( 0, 12 );
  PCCBitstreamReader::hrdParameters( encoded, decoded );
  bool ok = decoded.getFixedAtlasRateGeneralFlag( 0 ) == ( mode == 0 || mode == 4 ) &&
            decoded.getFixedAtlasRateWithinCasFlag( 0 ) == ( mode == 0 || mode == 2 || mode == 4 ) &&
            decoded.getLowDelayFlag( 0 ) == ( mode == 1 ) &&
            decoded.getCabCntMinus1( 0 ) == ( mode == 1   ? 0u
                                              : mode == 2 ? 1u
                                              : mode == 4 ? 31u
                                                          : 2u ) &&
            ( mode == 1 || mode == 3 ||
              decoded.getElementalDurationInTcMinus1( 0 ) == ( mode == 0   ? 4u
                                                               : mode == 2 ? 2u
                                                                           : 2047u ) );
  if ( mode == 1 ) {
    auto &nal = decoded.getHdrSubLayerParameters( 0, 0 );
    auto &acl = decoded.getHdrSubLayerParameters( 1, 0 );
    ok = ok && decoded.getNalParametersPresentFlag() && decoded.getAclParametersPresentFlag() &&
         decoded.getBitRateScale() == 2 && decoded.getCabSizeScale() == 3 && nal.size() == 1 && acl.size() == 1 &&
         nal.getBitRateValueMinus1( 0 ) == 0 && nal.getCabSizeValueMinus1( 0 ) == 1 && nal.getCbrFlag( 0 ) &&
         acl.getBitRateValueMinus1( 0 ) == 2 && acl.getCabSizeValueMinus1( 0 ) == 3 && !acl.getCbrFlag( 0 );
  }
  if ( mode == 3 ) {
    auto &nal = decoded.getHdrSubLayerParameters( 0, 0 );
    ok = ok && decoded.getNalParametersPresentFlag() && !decoded.getAclParametersPresentFlag() && nal.size() == 3;
    for ( size_t j = 0; ok && j < 3; ++j ) {
      ok = nal.getBitRateValueMinus1( j ) == j && nal.getCabSizeValueMinus1( j ) == j + 1 &&
           nal.getCbrFlag( j ) == ( j == 1 );
    }
  }
  ok = ok && encoded.read( 5 ) == 22;
  if ( !ok ) { std::cerr << "HRD reader mismatch, mode " << mode << '\n'; }
  return ok;
}

static bool testVuiWithHrd() {
  VUIParameters source;
  source.setTimingInfoPresentFlag( true );
  source.setNumUnitsInTick( 3000 );
  source.setTimeScale( 90000 );
  source.setHrdParametersPresentFlag( true );
  auto &hrd = source.getHrdParameters();
  hrd.setFixedAtlasRateGeneralFlag( 0, true );
  hrd.setElementalDurationInTcMinus1( 0, 10 );
  hrd.setCabCntMinus1( 0, 3 );
  source.setAnchorPointPresentFlag( true );
  source.setAnchorPoint( 0, 7 );
  source.setAnchorPoint( 1, 8 );
  source.setAnchorPoint( 2, 9 );

  PCCBitstream       encoded;
  PCCBitstreamWriter writer;
  writer.vuiParameters( encoded, source, 3 );
  encoded.write( 22, 5 );
  encoded.beginning();
  VUIParameters decoded;
  PCCBitstreamReader::vuiParameters( encoded, decoded, 3 );
  auto      &actual = decoded.getHrdParameters();
  const bool ok     = decoded.getTimingInfoPresentFlag() && decoded.getNumUnitsInTick() == 3000 &&
                      decoded.getTimeScale() == 90000 && decoded.getHrdParametersPresentFlag() &&
                      actual.getFixedAtlasRateGeneralFlag( 0 ) && actual.getFixedAtlasRateWithinCasFlag( 0 ) &&
                      actual.getElementalDurationInTcMinus1( 0 ) == 10 && actual.getCabCntMinus1( 0 ) == 3 &&
                      decoded.getAnchorPointPresentFlag() && decoded.getAnchorPoint( 0 ) == 7 &&
                      decoded.getAnchorPoint( 1 ) == 8 && decoded.getAnchorPoint( 2 ) == 9 && encoded.read( 5 ) == 22;
  if ( !ok ) { std::cerr << "VUI with HRD round trip failed\n"; }
  return ok;
}

static bool testVui( bool resolution, bool display, bool anchor ) {
  VUIParameters source;
  source.setMaxCodedVideoResolutionPresentFlag( resolution );
  auto &mcv = source.getMaxCodedVideoResolution();
  mcv.setOccupancyResolutionPresentFlag( true );
  mcv.setGeometryResolutionPresentFlag( true );
  mcv.setAttributeResolutionPresentFlag( true );
  mcv.setOccupancyWidth( 1 );
  mcv.setOccupancyHeight( 2 );
  mcv.setGeometryWidth( 3 );
  mcv.setGeometryHeight( 4 );
  mcv.setAttributeWidth( 5 );
  mcv.setAttributeHeight( 6 );
  source.setCoordinateSystemParametersPresentFlag( true );
  auto &csp = source.getCoordinateSystemParameters();
  csp.setForwardAxis( 2 );
  csp.setDeltaLeftAxis( 1 );
  csp.setForwardSign( 1 );
  csp.setLeftSign( 0 );
  csp.setUpSign( 1 );
  source.setUnitInMetresFlag( true );
  source.setDisplayBoxInfoPresentFlag( display );
  source.setAnchorPointPresentFlag( anchor );
  for ( size_t d = 0; d < 3; ++d ) {
    source.setDisplayBoxOrigin( d, d + 1 );
    source.setDisplayBoxSize( d, d + 4 );
    source.setAnchorPoint( d, d + 7 );
  }

  std::string bits = "00";  // timing and tile restrictions absent
  bits += resolution ? "111101001100100001010011000111" : "0";
  bits += "11011011";  // coordinate system present, parameters, unit in metres
  bits += display ? "1000101000010010100110110" : "0";
  bits += anchor ? "1011110001001" : "0";
  const std::string sentinel = "10110";

  PCCBitstream       written;
  PCCBitstreamWriter writer;
  writer.vuiParameters( written, source, 3 );
  written.write( 22, 5 );
  written.beginning();
  for ( char bit : bits + sentinel ) {
    if ( written.read( 1 ) != static_cast<uint32_t>( bit == '1' ) ) {
      std::cerr << "VUI writer syntax mismatch: resolution=" << resolution << " display=" << display
                << " anchor=" << anchor << '\n';
      return false;
    }
  }

  PCCBitstream encoded;
  for ( char bit : bits + sentinel ) { encoded.write( bit == '1', 1 ); }
  encoded.beginning();
  VUIParameters decoded;
  PCCBitstreamReader::vuiParameters( encoded, decoded, 3 );
  auto &actual = decoded.getMaxCodedVideoResolution();
  auto &coord  = decoded.getCoordinateSystemParameters();
  bool ok = decoded.getMaxCodedVideoResolutionPresentFlag() == resolution &&
            ( !resolution ||
              ( actual.getOccupancyResolutionPresentFlag() && actual.getGeometryResolutionPresentFlag() &&
                actual.getAttributeResolutionPresentFlag() && actual.getOccupancyWidth() == 1 &&
                actual.getOccupancyHeight() == 2 && actual.getGeometryWidth() == 3 && actual.getGeometryHeight() == 4 &&
                actual.getAttributeWidth() == 5 && actual.getAttributeHeight() == 6 ) ) &&
            decoded.getCoordinateSystemParametersPresentFlag() && coord.getForwardAxis() == 2 &&
            coord.getDeltaLeftAxis() == 1 && coord.getForwardSign() == 1 && coord.getLeftSign() == 0 &&
            coord.getUpSign() == 1 && decoded.getUnitInMetresFlag() &&
            decoded.getDisplayBoxInfoPresentFlag() == display && decoded.getAnchorPointPresentFlag() == anchor;
  for ( size_t d = 0; d < 3; ++d ) {
    ok = ok &&
         ( !display || ( decoded.getDisplayBoxOrigin( d ) == d + 1 && decoded.getDisplayBoxSize( d ) == d + 4 ) ) &&
         ( !anchor || decoded.getAnchorPoint( d ) == d + 7 );
  }
  ok = ok && encoded.read( 5 ) == 22;
  if ( !ok ) {
    std::cerr << "VUI reader mismatch: resolution=" << resolution << " display=" << display << " anchor=" << anchor
              << '\n';
  }
  return ok;
}

static void testInvalidHrd( const std::string &mode ) {
  const bool    reader   = mode.find( "reader" ) != std::string::npos;
  const bool    duration = mode.find( "duration" ) != std::string::npos;
  HrdParameters hrd;
  PCCBitstream  bits;
  if ( mode == "hrd-missing-nal-writer" || mode == "hrd-missing-acl-writer" ) {
    hrd.setNalParametersPresentFlag( mode == "hrd-missing-nal-writer" );
    hrd.setAclParametersPresentFlag( mode == "hrd-missing-acl-writer" );
    PCCBitstreamWriter writer;
    writer.hrdParameters( bits, hrd );
  } else if ( reader ) {
    bits.write( 0, 2 );
    bits.write( 1, 1 );
    bits.writeUvlc( duration ? 2048 : 0 );
    if ( !duration ) bits.writeUvlc( 32 );
    bits.beginning();
    PCCBitstreamReader::hrdParameters( bits, hrd );
  } else {
    hrd.setFixedAtlasRateGeneralFlag( 0, true );
    hrd.setElementalDurationInTcMinus1( 0, duration ? 2048 : 0 );
    hrd.setCabCntMinus1( 0, duration ? 0 : 32 );
    PCCBitstreamWriter writer;
    writer.hrdParameters( bits, hrd );
  }
}

int main( int argc, char *argv[] ) {
  if ( argc == 2 ) {
    testInvalidHrd( argv[1] );
    std::cerr << "Invalid HRD input was accepted\n";
    return 0;
  }
  if ( !testBuilderAnchorWithoutDisplayBox() ) return 1;
  for ( int mode = 0; mode < 5; ++mode ) {
    if ( !testHrd( mode ) ) return 1;
  }
  if ( !testVuiWithHrd() ) return 1;
  for ( bool resolution : { false, true } ) {
    for ( bool display : { false, true } ) {
      for ( bool anchor : { false, true } ) {
        if ( !testVui( resolution, display, anchor ) ) return 1;
      }
    }
  }
  return 0;
}
