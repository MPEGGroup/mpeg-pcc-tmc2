#include "PCCGSHlsBuilder.h"
#include "PCCGSMapGenerator.h"
#include "PCCGSPackedMap.h"
#include "PCCGSPatchGenerator.h"
#include "PCCBitstream.h"

#include <algorithm>
#include <iostream>
#include <set>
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
  params.packAttributes_  = true;
  params.implicitPacking_ = implicit;
  params.temporalPacking_ = temporal;
  if ( split == 1 ) {
    params.attributeSHPartitionPackedMapIndex_ = { 0 };
  } else if ( split == 2 ) {
    params.attributeColorPackedMapIndex_       = 2;
    params.attributeSHPartitionPackedMapIndex_ = { 0, 1, 1, 1, 1, 1, 1, 1, 1 };
  }
  params.packedMapColumnsCount_ = { 4, 4, 4 };
  PCCHighLevelSyntax hls;
  initializeVps( hls, shCount );
  PCCGSHlsBuilder builder;
  builder.updateVps( hls, 64, 64, params );

  auto        &vps      = hls.getVps();
  auto        &pve      = vps.getVpsPackedVideoExtension();
  auto        &pin      = pve.getPackingInformation( 0 );
  const size_t mapCount = split == 0 ? 2 : shCount == 1 ? 1 : split == 2 && shCount > 9 ? 3 : 2;
  if ( !check( pin.getPackedMapCountMinus1() + 1 == mapCount && pin.getRegionsCountMinus1() + 1 == shCount + 3,
               "Incorrect packed map or region count" ) )
    return false;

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
               "Packed extension round trip failed" ) )
    return false;

  std::vector<size_t> frameCounts( mapCount );
  size_t              shRegions = 0;
  for ( size_t i = 0; i <= pin.getRegionsCountMinus1(); ++i ) {
    const auto  &region      = pin.getRegion( i );
    const auto  &decoded     = decodedPin.getRegion( i );
    const auto   type        = vps.getAttributeInformation( 0 ).getAttributeTypeId( region.getAttrIndex() );
    const size_t part        = region.getAttrPartitionIndex();
    const size_t expectedMap = type != ATTR_SPHERICAL_HARMONICS ? 0
                               : split == 0                     ? 1
                               : part == 0                      ? 0
                               : split == 2 && part > 8         ? 2
                                                                : 1;
    if ( type == ATTR_SPHERICAL_HARMONICS ) { ++shRegions; }
    if ( !check( region.getPackedMapIndex() == expectedMap && decoded.getPackedMapIndex() == expectedMap &&
                     decoded.getAttrIndex() == region.getAttrIndex() && decoded.getAttrPartitionIndex() == part,
                 "SH partition was mapped or decoded incorrectly" ) )
      return false;
    if ( temporal && !check( region.getConstituentFrameIndex() == frameCounts[expectedMap]++ &&
                                 decoded.getConstituentFrameIndex() == region.getConstituentFrameIndex(),
                             "Incorrect temporal frame index" ) )
      return false;
  }
  return check( shRegions == shCount, "SH partition was lost" );
}

static bool testInvalidMap( int map ) {
  PCCGSEncoderParameters params;
  params.packAttributes_                     = true;
  params.attributeSHPartitionPackedMapIndex_ = { map };
  PCCHighLevelSyntax hls;
  initializeVps( hls, 1 );
  PCCGSHlsBuilder builder;
  try {
    builder.updateVps( hls, 64, 64, params );
  } catch ( const std::invalid_argument & ) { return true; }
  return check( false, "Invalid or sparse packed map index was accepted" );
}

static bool testAutomaticPacking( bool implicit, int maxWidth, size_t expectedMaps, size_t perMap ) {
  PCCGSEncoderParameters params;
  params.automaticPackedMaps_                = true;
  params.implicitPacking_                    = implicit;
  params.maxPackedMapWidth_                  = maxWidth;
  params.maxPackedMapHeight_                 = 128;
  params.attributeSHPartitionPackedMapIndex_ = { -1 };
  params.packedMapColumnsCount_              = { 0 };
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
    const auto &region  = pin.getRegion( i );
    const auto &decoded = decodedPin.getRegion( i );
    if ( !check( region.getPackedMapIndex() == i / perMap &&
                     decoded.getPackedMapIndex() == region.getPackedMapIndex() &&
                     decoded.getAttrIndex() == region.getAttrIndex() &&
                     decoded.getAttrPartitionIndex() == region.getAttrPartitionIndex() &&
                     region.getTopLeftX() + 64 <= static_cast<size_t>( maxWidth ) && region.getTopLeftY() + 64 <= 128,
                 "Automatic packed region assignment or signaling is incorrect" ) )
      return false;
  }
  return true;
}

static bool testAutomaticCtcGroups( bool implicit ) {
  PCCGSEncoderParameters params;
  params.automaticPackedMaps_            = true;
  params.automaticPackedMapsCtcQpGroups_ = true;
  params.implicitPacking_                = implicit;
  params.maxPackedMapWidth_              = 64;
  params.maxPackedMapHeight_             = 128;
  PCCHighLevelSyntax hls;
  initializeVps( hls, 4 );
  PCCGSHlsBuilder builder;
  builder.updateVps( hls, 64, 64, params );
  auto &vps        = hls.getVps();
  auto &pve        = vps.getVpsPackedVideoExtension();
  auto &pin        = pve.getPackingInformation( 0 );
  auto &attributes = vps.getAttributeInformation( 0 );
  if ( !check( pin.getPackedMapCountMinus1() + 1 == 4, "Expected two maps for each CTC group" ) ) return false;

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
    const auto &region  = pin.getRegion( i );
    const auto &decoded = decodedPin.getRegion( i );
    const bool  sh      = attributes.getAttributeTypeId( region.getAttrIndex() ) == ATTR_SPHERICAL_HARMONICS;
    const auto  map     = region.getPackedMapIndex();
    if ( !check( ( sh ? map >= 2 : map < 2 ) && decoded.getPackedMapIndex() == map &&
                     decoded.getAttrIndex() == region.getAttrIndex() &&
                     decoded.getAttrPartitionIndex() == region.getAttrPartitionIndex() &&
                     region.getTopLeftX() + 64 <= 64 && region.getTopLeftY() + 64 <= 128,
                 "CTC group layout or signaling is incorrect" ) )
      return false;
  }
  for ( size_t map = 0; map < 4; ++map ) {
    if ( !check( getCtcPackedMapQP( map, pin, attributes, { 17, 13 } ) == ( map < 2 ? 17 : 13 ) &&
                     getCtcPackedMapQP( map, pin, attributes, { 5, -2 } ) == ( map < 2 ? 5 : -2 ) &&
                     getCtcPackedMapQP( map, pin, attributes, { 4 } ) == 4,
                 "CTC packed map QP is incorrect" ) )
      return false;
  }
  auto &shRegion = pin.getRegion( 2 );
  shRegion.setPackedMapIndex( 0 );
  try {
    getCtcPackedMapQP( 0, pin, attributes, { 17, 13 } );
  } catch ( const std::invalid_argument & ) { return true; }
  return check( false, "A mixed SH and non-SH map was accepted" );
}

static bool testCtcGroupsWithGeometry() {
  PCCGSEncoderParameters params;
  params.automaticPackedMaps_            = true;
  params.automaticPackedMapsCtcQpGroups_ = true;
  params.packGeometry_                   = true;
  PCCHighLevelSyntax hls;
  initializeVps( hls, 1 );
  PCCGSHlsBuilder builder;
  builder.updateVps( hls, 64, 64, params );
  auto &vps = hls.getVps();
  auto &pin = vps.getVpsPackedVideoExtension().getPackingInformation( 0 );
  auto &attributes = vps.getAttributeInformation( 0 );
  return check( pin.getPackedMapCountMinus1() == 2 &&
                    getCtcPackedMapGroup( 0, pin, attributes ) == CtcPackedMapGroup::geometry &&
                    getCtcPackedMapQP( 1, pin, attributes, { 17, 13 } ) == 17 &&
                    getCtcPackedMapQP( 2, pin, attributes, { 17, 13 } ) == 13,
                "CTC geometry, non-SH and SH maps were not separated" );
}

static bool testCtcGroupsWithLod() {
  PCCGSEncoderParameters params;
  params.automaticPackedMaps_            = true;
  params.automaticPackedMapsCtcQpGroups_ = true;
  params.implicitPacking_                = false;
  params.lodEnabled_                     = true;
  params.lodSplitRatios_                 = { 1, 1 };
  params.maxPackedMapWidth_              = 64;
  params.maxPackedMapHeight_             = 128;
  PCCHighLevelSyntax hls;
  initializeVps( hls, 4 );
  PCCGSHlsBuilder builder;
  builder.updateVps( hls, 64, 64, params );
  auto &vps = hls.getVps();
  auto &pin = vps.getVpsPackedVideoExtension().getPackingInformation( 0 );
  for ( size_t i = 0; i <= pin.getRegionsCountMinus1(); ++i ) {
    auto &region = pin.getRegion( i );
    region.setWidthMinus1( 63 );
    region.setHeightMinus1( 31 );
    region.setUnpackTopLeftY( region.getRegionLodMask() == 2 ? 32 : 0 );
  }
  builder.layoutPackedMapsHls( hls, params );
  auto &attributes = vps.getAttributeInformation( 0 );
  if ( !check( pin.getPackedMapCountMinus1() + 1 == 4, "Incorrect CTC LoD group map count" ) ) return false;
  for ( size_t i = 0; i <= pin.getRegionsCountMinus1(); ++i ) {
    const auto &region = pin.getRegion( i );
    const bool  sh     = attributes.getAttributeTypeId( region.getAttrIndex() ) == ATTR_SPHERICAL_HARMONICS;
    if ( !check( getCtcPackedMapQP( region.getPackedMapIndex(), pin, attributes, { 17, 13 } ) == ( sh ? 13 : 17 ) &&
                     region.getTopLeftX() + 64 <= 64 && region.getTopLeftY() + 32 <= 128,
                 "CTC LoD region QP or dimensions are incorrect" ) )
      return false;
  }
  return true;
}

static bool testCtcGroupsWithTiles() {
  PCCGSEncoderParameters params;
  params.automaticPackedMaps_            = true;
  params.automaticPackedMapsCtcQpGroups_ = true;
  params.maxPackedMapWidth_              = 64;
  params.maxPackedMapHeight_             = 64;
  PCCHighLevelSyntax hls;
  initializeVps( hls, 1 );
  hls.allocateAtlasHLS( 1 );
  hls.setAtlasIndex( 0 );
  auto &asps = hls.addAtlasSequenceParameterSet( 0 );
  asps.setGeometry2dBitdepthMinus1( 9 );
  asps.setGeometry3dBitdepthMinus1( 17 );
  auto &afps = hls.addAtlasFrameParameterSet( 0 );
  afps.setAtlasSequenceParameterSetId( 0 );
  std::vector<GSEncoderPatchInformation> patches( 2 );
  for ( size_t i = 0; i < patches.size(); ++i ) {
    patches[i].patch.u0_    = i * 64;
    patches[i].patch.sizeU_ = 64;
    patches[i].patch.sizeV_ = 64;
    patches[i].patch.setNumberOfRawPoints( 1 );
  }
  PCCGSHlsBuilder builder;
  builder.addAtlasFrame( hls, patches, 128, 64, params );
  builder.updateVps( hls, 128, 64, params );
  auto &vps        = hls.getVps();
  auto &pve        = vps.getVpsPackedVideoExtension();
  auto &pin        = pve.getPackingInformation( 0 );
  auto &attributes = vps.getAttributeInformation( 0 );
  if ( !check(
           pin.getPackedMapCountMinus1() + 1 == 8 && pve.getImplicitPackingMode() == ImplicitPackingMode::explicit_mode,
           "Incorrect CTC tiled group map count or packing mode" ) )
    return false;
  for ( size_t i = 0; i <= pin.getRegionsCountMinus1(); ++i ) {
    const auto &region = pin.getRegion( i );
    const bool  sh     = attributes.getAttributeTypeId( region.getAttrIndex() ) == ATTR_SPHERICAL_HARMONICS;
    if ( !check( getCtcPackedMapQP( region.getPackedMapIndex(), pin, attributes, { 17, 13 } ) == ( sh ? 13 : 17 ) &&
                     region.getTileId() < 2 && region.getUnpackTopLeftX() == region.getTileId() * 64,
                 "CTC tiled region group or tile is incorrect" ) )
      return false;
  }
  return true;
}

static bool testAutomaticOversizedRegion() {
  PCCGSEncoderParameters params;
  params.automaticPackedMaps_ = true;
  params.maxPackedMapWidth_   = 63;
  PCCHighLevelSyntax hls;
  initializeVps( hls, 1 );
  PCCGSHlsBuilder builder;
  try {
    builder.updateVps( hls, 64, 64, params );
  } catch ( const std::invalid_argument & ) { return true; }
  return check( false, "Oversized automatic region was accepted" );
}

static bool testAutomaticRegionLimit( size_t shCount, bool shouldFit ) {
  PCCGSEncoderParameters params;
  params.automaticPackedMaps_ = true;
  params.implicitPacking_     = false;
  params.maxPackedMapWidth_   = 64;
  params.maxPackedMapHeight_  = 64;
  PCCHighLevelSyntax hls;
  initializeVps( hls, shCount );
  hls.allocateAtlasHLS( 1 );
  hls.setAtlasIndex( 0 );
  auto &asps = hls.addAtlasSequenceParameterSet( 0 );
  asps.setGeometry2dBitdepthMinus1( 9 );
  asps.setGeometry3dBitdepthMinus1( 17 );
  auto &afps = hls.addAtlasFrameParameterSet( 0 );
  afps.setAtlasSequenceParameterSetId( 0 );
  // Each 64x64 tile holds one 32x32 patch per LoD level, so every (tile, LoD) pair has regions.
  std::vector<GSEncoderPatchInformation> patches( 16 );
  for ( size_t i = 0; i < patches.size(); ++i ) {
    const size_t tile       = i / 4;
    const size_t lodLevel   = i % 4;
    patches[i].patch.u0_    = ( tile % 2 ) * 64 + ( lodLevel % 2 ) * 32;
    patches[i].patch.v0_    = ( tile / 2 ) * 64 + ( lodLevel / 2 ) * 32;
    patches[i].patch.sizeU_ = 32;
    patches[i].patch.sizeV_ = 32;
    patches[i].patch.setNumberOfRawPoints( 1 );
    patches[i].patch.setLodMask( static_cast<uint8_t>( 1U << lodLevel ) );
  }
  PCCGSHlsBuilder builder;
  builder.addAtlasFrame( hls, patches, 128, 128, params );

  params.lodEnabled_     = true;
  params.lodSplitRatios_ = { 1, 1, 1, 1 };
  try {
    builder.updateVps( hls, 128, 128, params );
  } catch ( const std::invalid_argument &error ) {
    return !shouldFit && check( std::string( error.what() ).find( "atlas limit is 256" ) != std::string::npos,
                                "Region overflow reported an unexpected error" );
  }
  if ( !shouldFit ) { return check( false, "Packed region overflow was accepted" ); }
  auto &pin = hls.getVps().getVpsPackedVideoExtension().getPackingInformation( 0 );
  return check( pin.getRegionsCountMinus1() + 1 == 256, "The exact packed region limit was rejected" );
}

static bool testAutomaticGeometryOrder() {
  PCCGSEncoderParameters params;
  params.automaticPackedMaps_ = true;
  params.packGeometry_        = true;
  params.maxPackedMapWidth_   = 64;
  params.maxPackedMapHeight_  = 128;
  PCCHighLevelSyntax hls;
  initializeVps( hls, 1 );
  PCCGSHlsBuilder builder;
  builder.updateVps( hls, 64, 64, params );
  auto &pin = hls.getVps().getVpsPackedVideoExtension().getPackingInformation( 0 );
  return check( pin.getRegion( 0 ).getRegionTypeId() == V3C_GVD && pin.getRegion( 0 ).getPackedMapIndex() == 0 &&
                    pin.getRegion( 1 ).getPackedMapIndex() == 1 && pin.getRegion( 2 ).getPackedMapIndex() == 1 &&
                    pin.getPackedMapCountMinus1() == 2,
                "Automatic geometry ordering is incorrect" );
}

static bool testAutomaticAtlasTiling( bool crossTilePatch ) {
  PCCGSEncoderParameters params;
  params.automaticPackedMaps_ = true;
  params.implicitPacking_     = true;
  params.packGeometry_        = true;
  params.packAttributes_      = false;
  params.maxPackedMapWidth_   = 64;
  params.maxPackedMapHeight_  = 64;
  params.geometryBitDepth3D_  = 10;
  params.geometryBitDepth2D_  = 8;

  PCCHighLevelSyntax hls;
  initializeVps( hls, 1 );
  hls.allocateAtlasHLS( 1 );
  hls.setAtlasIndex( 0 );
  auto &asps = hls.addAtlasSequenceParameterSet( 0 );
  asps.setGeometry2dBitdepthMinus1( 7 );
  asps.setGeometry3dBitdepthMinus1( 9 );
  auto &afps = hls.addAtlasFrameParameterSet( 0 );
  afps.setAtlasSequenceParameterSetId( 0 );
  asps.setAuxiliaryVideoEnabledFlag( false );

  std::vector<GSEncoderPatchInformation> patches( 2 );
  for ( size_t i = 0; i < patches.size(); ++i ) {
    auto &patch  = patches[i].patch;
    patch.u0_    = crossTilePatch && i == 0 ? 32 : i * 64;
    patch.v0_    = 0;
    patch.sizeU_ = 64;
    patch.sizeV_ = 64;
    patch.setNumberOfRawPoints( 1 );
    patches[i].pointsIndicesInPatch.push_back( i );
    for ( auto &component : patches[i].pointsPositionsIn2D ) { component.push_back( { i * 64, 0 } ); }
  }

  PCCPointSet3 source;
  source.addPoint( PCCPoint3D( 10, 20, 30 ) );
  source.addPoint( PCCPoint3D( 40, 50, 60 ) );

  PCCGSHlsBuilder builder;
  try {
    builder.addAtlasFrame( hls, patches, 128, 64, params );
  } catch ( const std::invalid_argument &error ) {
    return crossTilePatch &&
           check( std::string( error.what() ).find( "cannot preserve a generated patch" ) != std::string::npos,
                  "Cross-tile patch failed for an unexpected reason" );
  }
  if ( crossTilePatch ) { return check( false, "A patch crossing a tile boundary was accepted" ); }

  builder.updateVps( hls, 128, 64, params );
  builder.updateAsps( hls, 128, 64, params );
  PCCGSMapGenerator mapGenerator;
  const auto        generated = mapGenerator.generate( source, params, patches, hls, 128, 64 );
  if ( !check( generated.packed.size() == 2, "Expected one packed map per atlas tile" ) ) { return false; }
  const auto tile0Value = generated.packed[0].getFrame( 0 ).getValue( 0, 0, 0 );
  const auto tile1Value = generated.packed[1].getFrame( 0 ).getValue( 0, 0, 0 );
  if ( !check( tile0Value == 30 && tile1Value == 60,
               "Packed map generation did not crop source samples by atlas tile" ) )
    return false;
  auto &afti = afps.getAtlasFrameTileInformationRbsp();
  if ( !check( !afti.getSingleTileInAtlasFrameFlag() && afti.getNumPartitionColumnsMinus1() == 1 &&
                   afti.getNumPartitionRowsMinus1() == 0 && afti.getSinglePartitionPerTileFlag() == 1 &&
                   hls.getAtlasTileLayerList().size() == 2,
               "Automatic atlas tile syntax was not generated" ) )
    return false;
  PCCBitstream aftiBits;
  PCCBitstreamWriter::atlasFrameTileInformationRbsp( afti, asps, aftiBits );
  aftiBits.beginning();
  AtlasFrameTileInformationRbsp decodedAfti;
  PCCBitstreamReader::atlasFrameTileInformationRbsp( decodedAfti, asps, aftiBits );
  if ( !check( decodedAfti.getNumTilesInAtlasFrameMinus1() == 1 && decodedAfti.getNumPartitionColumnsMinus1() == 1 &&
                   decodedAfti.getNumPartitionRowsMinus1() == 0,
               "Atlas tile information did not survive its bitstream round trip" ) )
    return false;

  for ( size_t tileId = 0; tileId < 2; ++tileId ) {
    auto &tile = hls.getAtlasTileLayerList()[tileId];
    if ( !check( tile.getHeader().getId() == tileId && tile.getDataUnit().getPatchCount() == 2,
                 "Patch data was not grouped into its atlas tile" ) )
      return false;
  }

  auto        &pin = hls.getVps().getVpsPackedVideoExtension().getPackingInformation( 0 );
  PCCBitstream pinBits;
  PCCBitstreamWriter::vpsPackedVideoExtension( hls.getVps().getVpsPackedVideoExtension(), 2, hls.getVps(), pinBits );
  pinBits.beginning();
  V3CParameterSet decodedVps;
  decodedVps.setAtlasCountMinus1( 0 );
  decodedVps.allocateAtlas();
  auto &decodedPve = decodedVps.getVpsPackedVideoExtension();
  PCCBitstreamReader::vpsPackedVideoExtension( decodedPve, 2, decodedVps, pinBits );
  auto &decodedPin = decodedPve.getPackingInformation( 0 );
  if ( !check(
           pin.getRegionsCountMinus1() + 1 == 2 && pin.getRegion( 0 ).getTileId() == 0 &&
               pin.getRegion( 1 ).getTileId() == 1 && pin.getRegion( 1 ).getUnpackTopLeftX() == 64 &&
               decodedPin.getRegion( 1 ).getTileId() == 1 &&
               hls.getVps().getVpsPackedVideoExtension().getImplicitPackingMode() == ImplicitPackingMode::explicit_mode,
           "Packed regions did not follow the explicit tile layout" ) )
    return false;
  return true;
}

static bool testSpatialAtlasTiling() {
  PCCGSEncoderParameters params;
  params.automaticPackedMaps_                 = true;
  params.packAttributes_                      = true;
  params.packGeometry_                        = false;
  params.occupancyResolution_                 = 1;
  params.minimumImageWidth_                   = 64;
  params.minimumImageHeight_                  = 64;
  params.patchTranspositionFlag_              = true;
  params.raw3dOffsetBitCountExplicitModeFlag_ = false;
  params.geometryBitDepth2D_                  = 8;
  params.maxPackedMapWidth_                   = 64;
  params.maxPackedMapHeight_                  = 128;

  // One 3000-point region exceeds a 64x128 tile and must be split; a distant 1000-point region needs its own space.
  PCCPointSet3 source;
  for ( size_t i = 0; i < 4000; ++i ) {
    const double x = i < 3000 ? double( i % 50 ) : 600.0 + double( i % 10 );
    source.addPoint( PCCPoint3D( x, double( ( i / 50 ) % 60 ), double( i % 7 ) ) );
  }
  std::vector<uint8_t>    lodAssignment;
  PCCAdaptationParameters adaptationParams;
  PCCGSPatchGenerator     generator;
  const auto              result = generator.generate( source, lodAssignment, params, adaptationParams );

  size_t tileCount = 0;
  for ( const auto &patchInfo : result.patches ) { tileCount = std::max( tileCount, patchInfo.patch.tileIndex_ + 1 ); }
  if ( !check(
           tileCount >= 2 && result.patches.size() >= 3 && result.mapWidth == tileCount * 64 && result.mapHeight == 128,
           "Spatial atlas tiling produced an unexpected tile grid" ) )
    return false;

  std::vector<size_t>                 pointUses( source.getPointCount(), 0 );
  std::set<std::pair<size_t, size_t>> samples;
  size_t                              sampleCount = 0;
  for ( const auto &patchInfo : result.patches ) {
    const auto  &patch = patchInfo.patch;
    const size_t tileX = patch.tileIndex_ * 64;
    if ( !check( patch.u0_ >= tileX && patch.u0_ + patch.sizeU_ <= tileX + 64 && patch.v0_ + patch.sizeV_ <= 128,
                 "A spatially tiled patch crosses its atlas tile" ) )
      return false;
    for ( const auto pointIndex : patchInfo.pointsIndicesInPatch ) { ++pointUses[pointIndex]; }
    for ( const auto &component : patchInfo.pointsPositionsIn2D ) {
      for ( const auto &position : component ) {
        if ( !check( size_t( position.x ) >= patch.u0_ && size_t( position.x ) < patch.u0_ + patch.sizeU_ &&
                         size_t( position.y ) >= patch.v0_ && size_t( position.y ) < patch.v0_ + patch.sizeV_,
                     "A raw point sample lies outside its patch" ) )
          return false;
        samples.insert( { size_t( position.x ), size_t( position.y ) } );
        ++sampleCount;
      }
    }
  }
  return check( std::all_of( pointUses.begin(), pointUses.end(), []( size_t uses ) { return uses == 1; } ),
                "Spatial atlas tiling lost or duplicated source points" ) &&
         check( samples.size() == sampleCount && sampleCount == 3 * source.getPointCount(),
                "Spatially tiled raw point samples overlap" );
}

static bool testSpatialLodTiling() {
  PCCGSEncoderParameters params;
  params.automaticPackedMaps_                 = true;
  params.packAttributes_                      = true;
  params.packGeometry_                        = false;
  params.occupancyResolution_                 = 1;
  params.minimumImageWidth_                   = 64;
  params.minimumImageHeight_                  = 64;
  params.patchTranspositionFlag_              = true;
  params.raw3dOffsetBitCountExplicitModeFlag_ = false;
  params.geometryBitDepth2D_                  = 8;
  params.maxPackedMapWidth_                   = 64;
  params.maxPackedMapHeight_                  = 128;

  // LoD 1 and part of LoD 2 share the first tile; the distant LoD 2 region needs a second tile.
  PCCPointSet3         source;
  std::vector<uint8_t> lodAssignment;
  for ( size_t i = 0; i < 4000; ++i ) {
    const double x = i < 2000 ? double( i % 50 ) : 600.0 + double( i % 10 );
    source.addPoint( PCCPoint3D( x, double( ( i / 50 ) % 60 ), double( i % 7 ) ) );
    lodAssignment.push_back( i < 1000 ? 1 : 2 );
  }
  // Adaptive SH quantization splits every patch into two groups; the split patches keep their LoD mask.
  source.addQuantizationGroupIds();
  for ( size_t i = 0; i < source.getPointCount(); ++i ) { source.setQuantizationGroupId( i, i % 2 ); }
  source.getQuantizationGroupBitDepthDeltas() = { 0, 1 };
  PCCAdaptationParameters adaptationParams;
  adaptationParams.enableAdaptiveShQuantization_ = true;
  PCCGSPatchGenerator     generator;
  const auto              result = generator.generate( source, lodAssignment, params, adaptationParams );
  const auto             &bboxes = generator.getLodRegionBBoxes();
  const auto              key    = []( size_t tile, uint8_t lodMask ) { return std::make_pair( tile, lodMask ); };
  if ( !check( result.mapWidth == 128 && result.mapHeight == 128 && bboxes.size() == 3 &&
                   bboxes.count( key( 0, 1 ) ) == 1 && bboxes.count( key( 0, 2 ) ) == 1 &&
                   bboxes.count( key( 1, 2 ) ) == 1,
               "Spatial LoD tiling produced unexpected (tile, LoD) regions" ) )
    return false;

  for ( const auto &patchInfo : result.patches ) {
    const auto &patch = patchInfo.patch;
    if ( !check( bboxes.count( key( patch.tileIndex_, patch.getLodMask() ) ) == 1,
                 "A patch lost its LoD mask or has no (tile, LoD) region" ) )
      return false;
    const auto &bb = bboxes.at( key( patch.tileIndex_, patch.getLodMask() ) );
    if ( !check( patch.u0_ >= bb[0] && patch.v0_ >= bb[1] && patch.u0_ + patch.sizeU0_ <= bb[2] &&
                     patch.v0_ + patch.sizeV0_ <= bb[3],
                 "A patch lies outside its (tile, LoD) region" ) )
      return false;
  }
  // Region bounds are rounded out to even samples; they must stay within the tile and not overlap.
  std::vector<std::array<size_t, 4>> evenBoxes;
  for ( const auto &entry : bboxes ) {
    const auto  &bb    = entry.second;
    const size_t tileX = entry.first.first * 64;
    evenBoxes.push_back( { bb[0] / 2 * 2, bb[1] / 2 * 2, ( bb[2] + 1 ) / 2 * 2, ( bb[3] + 1 ) / 2 * 2 } );
    const auto &box = evenBoxes.back();
    if ( !check( box[0] >= tileX && box[2] <= tileX + 64 && box[3] <= 128, "A LoD region crosses its atlas tile" ) )
      return false;
  }
  for ( size_t i = 0; i < evenBoxes.size(); ++i ) {
    for ( size_t j = i + 1; j < evenBoxes.size(); ++j ) {
      const auto &a = evenBoxes[i];
      const auto &b = evenBoxes[j];
      if ( !check( a[2] <= b[0] || b[2] <= a[0] || a[3] <= b[1] || b[3] <= a[1], "LoD regions overlap" ) ) return false;
    }
  }
  return true;
}

static bool testAutomaticLodOrder() {
  PCCGSEncoderParameters params;
  params.automaticPackedMaps_ = true;
  params.implicitPacking_     = false;
  params.lodEnabled_          = true;
  params.lodSplitRatios_      = { 1, 1 };
  params.maxPackedMapWidth_   = 128;
  params.maxPackedMapHeight_  = 128;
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
    if ( !check( first.getPackedMapIndex() == 0 && second.getPackedMapIndex() == 0 && first.getTopLeftX() == 0 &&
                     second.getTopLeftX() == 64 && first.getTopLeftY() == i * 32 && second.getTopLeftY() == i * 32,
                 "Automatic LoD ordering or layout is incorrect" ) )
      return false;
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
    if ( !testAutomaticPacking( implicit, 128, 2, 4 ) || !testAutomaticPacking( implicit, 127, 4, 2 ) ||
         !testAutomaticCtcGroups( implicit ) )
      return 1;
  }
  if ( !testCtcGroupsWithGeometry() || !testCtcGroupsWithLod() || !testCtcGroupsWithTiles() ||
       !testAutomaticOversizedRegion() || !testAutomaticRegionLimit( 13, true ) ||
       !testAutomaticRegionLimit( 14, false ) || !testAutomaticGeometryOrder() || !testAutomaticLodOrder() ||
       !testAutomaticAtlasTiling( false ) || !testAutomaticAtlasTiling( true ) || !testSpatialAtlasTiling() ||
       !testSpatialLodTiling() )
    return 1;
  return 0;
}
