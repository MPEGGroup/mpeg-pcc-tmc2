#include "PCCGSHlsBuilder.h"
#include "PCCBitstream.h"

#include <iostream>
#include <stdexcept>

#define private public
#include "PCCBitstreamReader.h"
#include "PCCBitstreamWriter.h"
#undef private

using namespace pcc;

static bool check( bool condition, const char *message ) {
  if ( !condition ) { std::cerr << message << '\n'; }
  return condition;
}

static void initializeVps( PCCHighLevelSyntax &hls, size_t shCount ) {
  auto &vps = hls.addV3CParameterSet( 0 );
  vps.setAtlasCountMinus1( 0 );
  vps.allocateAtlas();
  vps.setMapCountMinus1( 0, 0 );
  auto &ai = vps.getAttributeInformation( 0 );
  ai.setAttributeCount( 4 );
  ai.allocate();
  const AttributeTypeId types[] = { ATTR_ROTATION, ATTR_SCALE, ATTR_SPHERICAL_HARMONICS, ATTR_TRANSPARENCY };
  for ( size_t i = 0; i < 4; ++i ) {
    ai.setAttributeTypeId( i, types[i] );
    ai.setAttribute2dBitdepthMinus1( i, 9 );
    ai.setAttributeDimensionMinus1( i, i == 2 ? shCount * 3 - 1 : i == 3 ? 0 : 2 );
    ai.setAttributeDimensionPartitionsMinus1( i, i == 2 ? shCount - 1 : 0 );
    for ( size_t p = 0; p <= ai.getAttributeDimensionPartitionsMinus1( i ); ++p ) {
      ai.setAttributePartitionChannelsMinus1( i, p, i == 3 ? 0 : 2 );
    }
  }
}

static bool testPacking( size_t shCount, bool implicit, bool temporal, int split ) {
  PCCGSEncoderParameters params;
  params.packAttributes_ = true;
  params.implicitPacking_ = implicit;
  params.temporalPacking_ = temporal;
  if ( split == 1 ) {
    params.attributeSHPartitionPackedMapIndex_ = { 0 };
  } else if ( split == 2 ) {
    params.attributeColorPackedMapIndex_ = 2;
    params.attributeSHPartitionPackedMapIndex_ = { 0, 1, 1, 1, 1, 1, 1, 1, 1 };
  }
  params.packedMapColumnsCount_ = { 4, 4, 4 };
  PCCHighLevelSyntax hls;
  initializeVps( hls, shCount );
  PCCGSHlsBuilder builder;
  builder.updateVps( hls, 64, 64, params );

  auto &vps = hls.getVps();
  auto &pve = vps.getVpsPackedVideoExtension();
  auto &pin = pve.getPackingInformation( 0 );
  const size_t mapCount = split == 0 ? 2 : shCount == 1 ? 1 : split == 2 && shCount > 9 ? 3 : 2;
  if ( !check( pin.getPackedMapCountMinus1() + 1 == mapCount &&
                   pin.getRegionsCountMinus1() + 1 == shCount + 3,
               "Incorrect packed map or region count" ) ) return false;

  PCCBitstream bits;
  PCCBitstreamWriter::vpsPackedVideoExtension( pve, 2, vps, bits );
  bits.write( 22, 5 );
  bits.beginning();
  V3CParameterSet decodedVps;
  decodedVps.setAtlasCountMinus1( 0 );
  decodedVps.allocateAtlas();
  auto &decodedPve = decodedVps.getVpsPackedVideoExtension();
  PCCBitstreamReader::vpsPackedVideoExtension( decodedPve, 2, decodedVps, bits );
  auto &decodedPin = decodedPve.getPackingInformation( 0 );
  if ( !check( bits.read( 5 ) == 22 && decodedPin.getPackedMapCountMinus1() + 1 == mapCount,
               "Packed extension round trip failed" ) ) return false;

  std::vector<size_t> frameCounts( mapCount );
  size_t shRegions = 0;
  for ( size_t i = 0; i <= pin.getRegionsCountMinus1(); ++i ) {
    const auto &region = pin.getRegion( i );
    const auto &decoded = decodedPin.getRegion( i );
    const auto type = vps.getAttributeInformation( 0 ).getAttributeTypeId( region.getAttrIndex() );
    const size_t part = region.getAttrPartitionIndex();
    const size_t expectedMap = type != ATTR_SPHERICAL_HARMONICS ? 0 :
        split == 0 ? 1 : part == 0 ? 0 : split == 2 && part > 8 ? 2 : 1;
    if ( type == ATTR_SPHERICAL_HARMONICS ) { ++shRegions; }
    if ( !check( region.getPackedMapIndex() == expectedMap &&
                     decoded.getPackedMapIndex() == expectedMap &&
                     decoded.getAttrIndex() == region.getAttrIndex() &&
                     decoded.getAttrPartitionIndex() == part,
                 "SH partition was mapped or decoded incorrectly" ) ) return false;
    if ( temporal && !check( region.getConstituentFrameIndex() == frameCounts[expectedMap]++ &&
                                 decoded.getConstituentFrameIndex() == region.getConstituentFrameIndex(),
                             "Incorrect temporal frame index" ) ) return false;
  }
  return check( shRegions == shCount, "SH partition was lost" );
}

static bool testInvalidMap( int map ) {
  PCCGSEncoderParameters params;
  params.packAttributes_ = true;
  params.attributeSHPartitionPackedMapIndex_ = { map };
  PCCHighLevelSyntax hls;
  initializeVps( hls, 1 );
  PCCGSHlsBuilder builder;
  try {
    builder.updateVps( hls, 64, 64, params );
  } catch ( const std::invalid_argument & ) {
    return true;
  }
  return check( false, "Invalid or sparse packed map index was accepted" );
}

int main() {
  for ( size_t shCount : { 1, 4, 9, 16 } ) {
    for ( bool implicit : { false, true } ) {
      for ( bool temporal : { false, true } ) {
        for ( int split : { 0, 1, 2 } ) {
          if ( !testPacking( shCount, implicit, temporal, split ) ) return 1;
        }
      }
    }
  }
  for ( int map : { -256, -1, 2, 255, 256 } ) {
    if ( !testInvalidMap( map ) ) return 1;
  }
  return 0;
}
