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
  hls.setActiveVpsId( 0 );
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

static bool testAutomaticPacking( bool implicit, int maxWidth, size_t expectedMaps, size_t perMap ) {
  PCCGSEncoderParameters params;
  params.automaticPackedMaps_ = true;
  params.implicitPacking_ = implicit;
  params.maxPackedMapWidth_ = maxWidth;
  params.maxPackedMapHeight_ = 128;
  params.attributeSHPartitionPackedMapIndex_ = { -1 };
  params.packedMapColumnsCount_ = { 0 };
  PCCHighLevelSyntax hls;
  initializeVps( hls, 4 );
  PCCGSHlsBuilder builder;
  builder.updateVps( hls, 64, 64, params );
  auto &vps = hls.getVps();
  auto &pve = vps.getVpsPackedVideoExtension();
  auto &pin = pve.getPackingInformation( 0 );
  if ( !check( pin.getPackedMapCountMinus1() + 1 == expectedMaps, "Automatic map count is incorrect" ) ) return false;
  PCCBitstream bits;
  PCCBitstreamWriter::vpsPackedVideoExtension( pve, 2, vps, bits );
  bits.beginning();
  V3CParameterSet decodedVps;
  decodedVps.setAtlasCountMinus1( 0 );
  decodedVps.allocateAtlas();
  auto &decodedPve = decodedVps.getVpsPackedVideoExtension();
  PCCBitstreamReader::vpsPackedVideoExtension( decodedPve, 2, decodedVps, bits );
  auto &decodedPin = decodedPve.getPackingInformation( 0 );
  for ( size_t i = 0; i <= pin.getRegionsCountMinus1(); ++i ) {
    const auto &region = pin.getRegion( i );
    const auto &decoded = decodedPin.getRegion( i );
    if ( !check( region.getPackedMapIndex() == i / perMap &&
                     decoded.getPackedMapIndex() == region.getPackedMapIndex() &&
                     decoded.getAttrIndex() == region.getAttrIndex() &&
                     decoded.getAttrPartitionIndex() == region.getAttrPartitionIndex() &&
                     region.getTopLeftX() + 64 <= static_cast<size_t>( maxWidth ) &&
                     region.getTopLeftY() + 64 <= 128,
                 "Automatic packed region assignment or signaling is incorrect" ) ) return false;
  }
  return true;
}

static bool testAutomaticOversizedRegion() {
  PCCGSEncoderParameters params;
  params.automaticPackedMaps_ = true;
  params.maxPackedMapWidth_ = 63;
  PCCHighLevelSyntax hls;
  initializeVps( hls, 1 );
  PCCGSHlsBuilder builder;
  try {
    builder.updateVps( hls, 64, 64, params );
  } catch ( const std::invalid_argument & ) {
    return true;
  }
  return check( false, "Oversized automatic region was accepted" );
}

static bool testAutomaticGeometryOrder() {
  PCCGSEncoderParameters params;
  params.automaticPackedMaps_ = true;
  params.packGeometry_ = true;
  params.maxPackedMapWidth_ = 64;
  params.maxPackedMapHeight_ = 128;
  PCCHighLevelSyntax hls;
  initializeVps( hls, 1 );
  PCCGSHlsBuilder builder;
  builder.updateVps( hls, 64, 64, params );
  auto &pin = hls.getVps().getVpsPackedVideoExtension().getPackingInformation( 0 );
  return check( pin.getRegion( 0 ).getRegionTypeId() == V3C_GVD &&
                    pin.getRegion( 0 ).getPackedMapIndex() == 0 &&
                    pin.getRegion( 1 ).getPackedMapIndex() == 0 &&
                    pin.getRegion( 2 ).getPackedMapIndex() == 1 &&
                    pin.getPackedMapCountMinus1() == 2,
                "Automatic geometry ordering is incorrect" );
}

static bool testAutomaticLodOrder() {
  PCCGSEncoderParameters params;
  params.automaticPackedMaps_ = true;
  params.implicitPacking_ = false;
  params.lodEnabled_ = true;
  params.lodSplitRatios_ = { 1, 1 };
  params.maxPackedMapWidth_ = 128;
  params.maxPackedMapHeight_ = 128;
  PCCHighLevelSyntax hls;
  initializeVps( hls, 1 );
  PCCGSHlsBuilder builder;
  builder.updateVps( hls, 64, 64, params );
  auto &pin = hls.getVps().getVpsPackedVideoExtension().getPackingInformation( 0 );
  for ( size_t i = 0; i <= pin.getRegionsCountMinus1(); ++i ) {
    auto &region = pin.getRegion( i );
    region.setWidthMinus1( 63 );
    region.setHeightMinus1( 31 );
    region.setUnpackTopLeftY( region.getRegionLodMask() == 2 ? 32 : 0 );
  }
  builder.layoutPackedMapsHls( hls, params );
  for ( size_t i = 0; i < 4; ++i ) {
    const auto &first  = pin.getRegion( i );
    const auto &second = pin.getRegion( i + 4 );
    if ( !check( first.getPackedMapIndex() == 0 && second.getPackedMapIndex() == 0 &&
                     first.getTopLeftX() == 0 && second.getTopLeftX() == 64 &&
                     first.getTopLeftY() == i * 32 && second.getTopLeftY() == i * 32,
                 "Automatic LoD ordering or layout is incorrect" ) ) return false;
  }
  return true;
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
  for ( bool implicit : { false, true } ) {
    if ( !testAutomaticPacking( implicit, 128, 2, 4 ) ||
         !testAutomaticPacking( implicit, 127, 4, 2 ) ) return 1;
  }
  if ( !testAutomaticOversizedRegion() || !testAutomaticGeometryOrder() || !testAutomaticLodOrder() ) return 1;
  return 0;
}
