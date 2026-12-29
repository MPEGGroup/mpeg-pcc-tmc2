#include "PCCGSConformance.h"
#include "PCCConformance.h"
#include "PCCConformanceParameters.h"

#include "PCCCodec.h"
#include "PCCAdaptation.h"
#include "PCCContext.h"
#include "PCCGSMapGenerator.h"
#include "PCCGSPatchInfo.h"
#include "PCCConfigurationFileParser.h"
#include <algorithm>
#include <cstdint>
#include <cctype>
#include <limits>

using namespace pcc;

namespace {
constexpr uint8_t kHevcMainCodecGroupIdc = 4;
}

void PCCGSConformance::check( const PCCConformanceParameters &params ) {
  std::cout << "GS conformance: shared V3C log and level checks" << std::endl;
  PCCConformance conformance;
  conformance.check( params, 3 );
}

bool PCCGSConformance::deriveProfileCodecGroupIdc( PCCCodecId                      codecId,
                                                   const std::vector<std::string> &profiles,
                                                   uint8_t                        &profileCodecGroupIdc ) {
  const auto normalizeProfile = []( std::string profile ) {
    std::transform( profile.begin(), profile.end(), profile.begin(),
                    []( unsigned char value ) { return static_cast<char>( std::tolower( value ) ); } );
    profile.erase( std::remove_if( profile.begin(), profile.end(),
                                   []( unsigned char value ) { return value == '-' || value == '_' || value == ' '; } ),
                   profile.end() );
    return profile;
  };

  switch ( codecId ) {
#ifdef USE_JMAPP_VIDEO_CODEC
    case JMAPP:
#endif
#ifdef USE_JMLIB_VIDEO_CODEC
    case JMLIB:
#endif
    {
      if ( profiles.empty() || std::any_of( profiles.begin(), profiles.end(), [&]( const std::string &profile ) {
             const auto normalized = normalizeProfile( profile );
             return normalized != "100" && normalized != "progressivehigh";
           } ) ) {
        return false;
      }
      profileCodecGroupIdc = CODEC_GROUP_AVC_PROGRESSIVE_HIGH;
      return true;
    }
#ifdef USE_VTMLIB_VIDEO_CODEC
    case VTMLIB:
#endif
#ifdef USE_VVLIB_VIDEO_CODEC
    case VVLIB:
#endif
      if ( profiles.empty() || std::any_of( profiles.begin(), profiles.end(), [&]( const std::string &profile ) {
             const auto normalized = normalizeProfile( profile );
             return normalized != "main10" && normalized != "auto";
           } ) ) {
        return false;
      }
      profileCodecGroupIdc = CODEC_GROUP_VVC_MAIN10;
      return true;
#ifdef USE_FFMPEG_VIDEO_CODEC
    case FFMPEG: profileCodecGroupIdc = CODEC_GROUP_HEVC_MAIN10; return true;
#endif
#ifdef USE_HMAPP_VIDEO_CODEC
    case HMAPP:
#endif
#ifdef USE_HMLIB_VIDEO_CODEC
    case HMLIB:
#endif
    {
      if ( profiles.empty() ) { return false; }
      uint8_t detectedGroupIdc = 0;
      for ( const auto &profile : profiles ) {
        const auto normalized      = normalizeProfile( profile );
        uint8_t    profileGroupIdc = 0;
        if ( normalized == "main" ) {
          profileGroupIdc = kHevcMainCodecGroupIdc;
        } else if ( normalized == "main10" ) {
          profileGroupIdc = CODEC_GROUP_HEVC_MAIN10;
        } else if ( normalized == "main44410" ) {
          profileGroupIdc = CODEC_GROUP_HEVC444;
        } else {
          return false;
        }
        if ( detectedGroupIdc != 0 && detectedGroupIdc != profileGroupIdc ) { return false; }
        detectedGroupIdc = profileGroupIdc;
      }
      profileCodecGroupIdc = detectedGroupIdc;
      return true;
    }
    default: return false;
  }
}

bool PCCGSConformance::aggregateFrameMetrics( const std::vector<PCCGSFrameMetrics> &frames,
                                              uint64_t                              frameRate,
                                              PCCGSLevelMetrics                    &metrics ) {
  if ( frames.empty() || frameRate == 0 || frames.size() > frameRate ) { return false; }

  metrics                    = {};
  uint64_t   gsPointCount    = 0;
  uint64_t   rawPatchCount   = 0;
  uint64_t   lumaSampleCount = 0;
  uint64_t   videoBytes      = 0;
  const auto addSaturated    = []( uint64_t lhs, uint64_t rhs ) {
    return rhs > std::numeric_limits<uint64_t>::max() - lhs ? std::numeric_limits<uint64_t>::max() : lhs + rhs;
  };
  for ( const auto &frame : frames ) {
    metrics.maxGSSize             = std::max( metrics.maxGSSize, frame.gsPointCount );
    metrics.maxPictureSize        = std::max( metrics.maxPictureSize, frame.maxPictureSize );
    metrics.mapCount              = std::max( metrics.mapCount, frame.mapCount );
    metrics.attributeCount        = std::max( metrics.attributeCount, frame.attributeCount );
    metrics.maxAttributeDimension = std::max( metrics.maxAttributeDimension, frame.maxAttributeDimension );
    gsPointCount                  = addSaturated( gsPointCount, frame.gsPointCount );
    rawPatchCount                 = addSaturated( rawPatchCount, frame.rawPatchCount );
    lumaSampleCount               = addSaturated( lumaSampleCount, frame.lumaSampleCount );
    videoBytes                    = addSaturated( videoBytes, frame.videoBytes );
  }

  metrics.maxGSPerSecond          = gsPointCount;
  metrics.maxRawPatchesPerSecond  = rawPatchCount;
  metrics.aggregateLumaSampleRate = lumaSampleCount;
  const long double bitrateKbps   = static_cast<long double>( videoBytes ) * 8.0L / 1000.0L;
  metrics.aggregateBitrateKbps    = bitrateKbps >= static_cast<long double>( std::numeric_limits<uint64_t>::max() )
                                        ? std::numeric_limits<uint64_t>::max()
                                        : static_cast<uint64_t>( std::ceil( bitrateKbps ) );
  return true;
}

bool PCCGSConformance::isSupportedLevelIdc( uint8_t levelIdc ) {
  const size_t levelCount = sizeof( GSLevelIdcTable ) / sizeof( GSLevelIdcTable[0] );
  return std::find( GSLevelIdcTable, GSLevelIdcTable + levelCount, levelIdc ) != GSLevelIdcTable + levelCount;
}

bool PCCGSConformance::levelFits( const PCCGSLevelMetrics &metrics, uint8_t levelIdc, bool tierFlag ) {
  const size_t levelCount = sizeof( GSLevelIdcTable ) / sizeof( GSLevelIdcTable[0] );
  const auto   levelIt    = std::find( GSLevelIdcTable, GSLevelIdcTable + levelCount, levelIdc );
  if ( levelIt == GSLevelIdcTable + levelCount ) { return false; }

  const size_t levelIndex   = static_cast<size_t>( levelIt - GSLevelIdcTable );
  const size_t bitrateIndex = tierFlag ? MaxGSAggregateBitRateTier1 : MaxGSAggregateBitRateTier0;
  return metrics.maxGSSize <= GSLevelTable[levelIndex][MaxGSSize] &&
         metrics.maxGSPerSecond <= GSLevelTable[levelIndex][MaxGSPerSec] &&
         metrics.maxRawPatchesPerSecond <= GSLevelTable[levelIndex][MaxGSRawPatchesPerSec] &&
         metrics.maxPictureSize <= GSLevelTable[levelIndex][MaxGSPictureSize] &&
         metrics.aggregateLumaSampleRate <= GSLevelTable[levelIndex][MaxGSAggregateLumaSr] &&
         metrics.aggregateBitrateKbps <= GSLevelTable[levelIndex][bitrateIndex] &&
         metrics.mapCount <= GSLevelTable[levelIndex][LevelMapCountGS] &&
         metrics.attributeCount <= GSLevelTable[levelIndex][MaxGSNumAttributeCount] &&
         metrics.maxAttributeDimension <= GSLevelTable[levelIndex][MaxGSNumAttributeDims];
}

bool PCCGSConformance::selectLevelIdc( const PCCGSLevelMetrics &metrics,
                                       int                      requestedTierFlag,
                                       uint8_t                 &levelIdc,
                                       bool                    &tierFlag ) {
  if ( requestedTierFlag < 0 || requestedTierFlag > 2 ) { return false; }
  const size_t levelCount = sizeof( GSLevelIdcTable ) / sizeof( GSLevelIdcTable[0] );
  for ( size_t levelIndex = 0; levelIndex < levelCount; ++levelIndex ) {
    const int firstTier = requestedTierFlag == 2 ? 0 : requestedTierFlag;
    const int lastTier  = requestedTierFlag == 2 ? 1 : requestedTierFlag;
    for ( int tierIndex = firstTier; tierIndex <= lastTier; ++tierIndex ) {
      const bool candidateTier = tierIndex != 0;
      if ( levelFits( metrics, GSLevelIdcTable[levelIndex], candidateTier ) ) {
        levelIdc = GSLevelIdcTable[levelIndex];
        tierFlag = candidateTier;
        return true;
      }
    }
  }
  return false;
}

namespace {
class PCCGSEncoderConformanceCodec : public PCCCodec {
 public:
  using PCCCodec::aapsApplicationByteString;
  using PCCCodec::aapsCommonByteString;
  using PCCCodec::afpsApplicationByteString;
  using PCCCodec::afpsCommonByteString;
  using PCCCodec::aspsApplicationByteString;
  using PCCCodec::aspsCommonByteString;
  using PCCCodec::atlasBlockToPatchByteString;
  using PCCCodec::atlasPatchApplicationByteString;
  using PCCCodec::atlasPatchCommonByteString;
  using PCCCodec::deriveTilePartitions;
  using PCCCodec::tileBlockToPatchByteString;
  using PCCCodec::tilePatchApplicationByteString;
  using PCCCodec::tilePatchCommonByteString;
};

struct GSTileRect {
  size_t x = 0, y = 0, width = 0, height = 0;
};

// Byte strings hashed by the conformance logs and the decoded atlas information hash SEI; they match the
// decoder-side derivation in PCCDecoder::createHashSEI() and PCCDecoder::createHlsAtlasTileLogFiles().
struct GSAtlasHashData {
  std::vector<AtlasTileLayerRbsp *> tileLayers;  // latest atlas frame, sorted by tile ID
  std::vector<GSTileRect>           tileRects;
  size_t                            atlasPatchCount = 0;
  std::vector<uint8_t>              highLevel;
  std::vector<uint8_t>              atlas;
  std::vector<uint8_t>              atlasB2P;
  std::vector<std::vector<uint8_t>> tiles;
  std::vector<std::vector<uint8_t>> tilesB2P;
};

bool collectAtlasHashData( PCCHighLevelSyntax &hls, const char *user, GSAtlasHashData &data ) {
  auto &atlasTileLayers = hls.getAtlasTileLayerList();
  if ( atlasTileLayers.empty() ) { return false; }

  // Collect the tile layers of the most recently added atlas frame in tile order.
  const size_t encFrameIndex = atlasTileLayers.back().getEncFrameIndex();
  size_t       firstLayer    = atlasTileLayers.size() - 1;
  while ( firstLayer > 0 && atlasTileLayers[firstLayer - 1].getEncFrameIndex() == encFrameIndex ) { --firstLayer; }
  auto &tileLayers = data.tileLayers;
  for ( size_t layerIndex = firstLayer; layerIndex < atlasTileLayers.size(); ++layerIndex ) {
    tileLayers.push_back( &atlasTileLayers[layerIndex] );
  }
  std::stable_sort( tileLayers.begin(), tileLayers.end(), []( AtlasTileLayerRbsp *lhs, AtlasTileLayerRbsp *rhs ) {
    return lhs->getHeader().getId() < rhs->getHeader().getId();
  } );

  PCCGSEncoderConformanceCodec codec;
  PCCContext                   context;
  auto                        &vps        = hls.getVpsList().front();
  auto                        &atgl       = *tileLayers.front();
  auto                        &ath        = atgl.getHeader();
  auto                        &afps       = hls.getAtlasFrameParameterSet( ath.getAtlasFrameParameterSetId() );
  auto                        &asps       = hls.getAtlasSequenceParameterSet( afps.getAtlasSequenceParameterSetId() );
  auto                        &afti       = afps.getAtlasFrameTileInformationRbsp();
  const bool                   singleTile = afti.getSingleTileInAtlasFrameFlag();
  const size_t                 tileCount  = singleTile ? 1 : size_t( afti.getNumTilesInAtlasFrameMinus1() ) + 1;
  if ( tileLayers.size() != tileCount ) {
    std::cerr << user << ": the atlas frame has " << tileLayers.size() << " tile layers but signals " << tileCount
              << " tiles; hashes are not generated." << std::endl;
    return false;
  }
  for ( size_t tileIndex = 0; tileIndex < tileCount; ++tileIndex ) {
    if ( size_t( tileLayers[tileIndex]->getHeader().getId() ) != tileIndex ) {
      std::cerr << user << ": atlas tile IDs are not consecutive; hashes are not generated." << std::endl;
      return false;
    }
  }
  const auto frameIndex  = ath.getFrameIndex();
  const auto frameWidth  = asps.getFrameWidth();
  const auto frameHeight = asps.getFrameHeight();

  static_cast<PCCHighLevelSyntax &>( context ) = hls;
  context.resizeAtlas( vps.getAtlasCountMinus1() + 1 );
  context.setAtlasIndex( 0 );
  context.resize( frameIndex + 1 );
  auto &contextAfps = context.getAtlasFrameParameterSet( ath.getAtlasFrameParameterSetId() );
  auto &contextAsps = context.getAtlasSequenceParameterSet( contextAfps.getAtlasSequenceParameterSetId() );
  codec.deriveTilePartitions( contextAsps, contextAfps );
  auto &contextAfti = contextAfps.getAtlasFrameTileInformationRbsp();
  if ( !singleTile && contextAfti.getSinglePartitionPerTileFlag() ) {
    // Mirror the decoder-side inference: tile i occupies exactly partition i.
    for ( size_t tileIndex = 0; tileIndex < tileCount; ++tileIndex ) {
      contextAfti.setTopLeftPartitionIdx( tileIndex, static_cast<uint32_t>( tileIndex ) );
      contextAfti.setBottomRightPartitionColumnOffset( tileIndex, 0 );
      contextAfti.setBottomRightPartitionRowOffset( tileIndex, 0 );
    }
  }
  context[frameIndex].getPartitionWidth()  = contextAfti.getPartitionWidth();
  context[frameIndex].getPartitionHeight() = contextAfti.getPartitionHeight();
  context[frameIndex].getPartitionPosX()   = contextAfti.getPartitionPosX();
  context[frameIndex].getPartitionPosY()   = contextAfti.getPartitionPosY();

  codec.aspsCommonByteString( data.highLevel, asps );
  codec.aspsApplicationByteString( data.highLevel, asps, afps );
  codec.afpsCommonByteString( data.highLevel, context, ath.getAtlasFrameParameterSetId(), frameIndex );
  codec.afpsApplicationByteString( data.highLevel, asps, afps );
  if ( !hls.getAtlasAdaptationParameterSetList().empty() ) {
    auto &aaps = hls.getAtlasAdaptationParameterSet( ath.getAtlasAdaptationParameterSetId() );
    codec.aapsCommonByteString( data.highLevel, aaps );
    codec.aapsApplicationByteString( data.highLevel, aaps );
  }

  auto &tileRects = data.tileRects;
  tileRects.resize( tileCount );
  if ( singleTile ) {
    tileRects[0] = { 0, 0, size_t( frameWidth ), size_t( frameHeight ) };
  } else {
    const size_t partitionColumns = size_t( contextAfti.getNumPartitionColumnsMinus1() ) + 1;
    for ( size_t tileIndex = 0; tileIndex < tileCount; ++tileIndex ) {
      const size_t topLeftColumn     = contextAfti.getTopLeftPartitionIdx( tileIndex ) % partitionColumns;
      const size_t topLeftRow        = contextAfti.getTopLeftPartitionIdx( tileIndex ) / partitionColumns;
      const size_t bottomRightColumn = topLeftColumn + contextAfti.getBottomRightPartitionColumnOffset( tileIndex );
      const size_t bottomRightRow    = topLeftRow + contextAfti.getBottomRightPartitionRowOffset( tileIndex );
      auto        &rect              = tileRects[tileIndex];
      rect.x                         = contextAfti.getPartitionPosX( topLeftColumn );
      rect.y                         = contextAfti.getPartitionPosY( topLeftRow );
      for ( size_t column = topLeftColumn; column <= bottomRightColumn; ++column ) {
        rect.width += contextAfti.getPartitionWidth( column );
      }
      for ( size_t row = topLeftRow; row <= bottomRightRow; ++row ) {
        rect.height += contextAfti.getPartitionHeight( row );
      }
      rect.width  = std::min( rect.width, size_t( frameWidth ) - rect.x );
      rect.height = std::min( rect.height, size_t( frameHeight ) - rect.y );
    }
  }

  std::vector<PatchParams>              atlasPatchParams;
  std::vector<std::vector<PatchParams>> tilePatchParams( tileCount );
  for ( size_t tileIndex = 0; tileIndex < tileCount; ++tileIndex ) {
    auto        &tileHeader   = tileLayers[tileIndex]->getHeader();
    auto        &tileAtdu     = tileLayers[tileIndex]->getDataUnit();
    const size_t patchCount   = tileAtdu.getPatchCount() > 0 ? tileAtdu.getPatchCount() - 1 : 0;
    const size_t rawShiftBits = afps.getRaw3dOffsetBitCountExplicitModeFlag()
                                    ? asps.getGeometry3dBitdepthMinus1() - tileHeader.getRaw3dOffsetAxisBitCountMinus1()
                                    : asps.getGeometry2dBitdepthMinus1() + 1;
    const bool   gsExtensionPresent =
        !hls.getAtlasAdaptationParameterSetList().empty() &&
        hls.getAtlasAdaptationParameterSet( tileHeader.getAtlasAdaptationParameterSetId() ).getVpccGsExtensionFlag();
    tilePatchParams[tileIndex].reserve( patchCount );
    for ( size_t patchIndex = 0; patchIndex < patchCount; ++patchIndex ) {
      auto       &rawPatch = tileAtdu.getPatchInformationData( patchIndex ).getRawPatchDataUnit();
      PatchParams patch;
      patch.patchType_                      = RAW;
      patch.patchInAuxVideo_                = rawPatch.getPatchInAuxiliaryVideoFlag();
      patch.patch2dPosX_                    = rawPatch.get2dPosX();
      patch.patch2dPosY_                    = rawPatch.get2dPosY();
      patch.patch2dSizeX_                   = rawPatch.get2dSizeXMinus1() + 1;
      patch.patch2dSizeY_                   = rawPatch.get2dSizeYMinus1() + 1;
      patch.patch3dOffsetU_                 = rawPatch.get3dOffsetU() << rawShiftBits;
      patch.patch3dOffsetV_                 = rawPatch.get3dOffsetV() << rawShiftBits;
      patch.patch3dOffsetD_                 = rawPatch.get3dOffsetD() << rawShiftBits;
      patch.patchRawPoints_                 = rawPatch.getRawPointsMinus1() + 1;
      patch.patchQtOffset_                  = rawPatch.getShBitdepthDelta();
      patch.aapsVpccGsExtensionPresentFlag_ = gsExtensionPresent;
      tilePatchParams[tileIndex].push_back( patch );
      patch.patch2dPosX_ += tileRects[tileIndex].x;
      patch.patch2dPosY_ += tileRects[tileIndex].y;
      atlasPatchParams.push_back( patch );
    }
  }

  data.atlasPatchCount = atlasPatchParams.size();
  for ( size_t patchIndex = 0; patchIndex < atlasPatchParams.size(); ++patchIndex ) {
    codec.atlasPatchCommonByteString( data.atlas, patchIndex, atlasPatchParams );
    codec.atlasPatchApplicationByteString( data.atlas, patchIndex, atlasPatchParams );
  }

  // GS raw patches are never carried in auxiliary video, so every block-to-patch entry is unassigned.
  const size_t blockSize  = size_t{ 1 } << asps.getLog2PatchPackingBlockSize();
  const auto   blockCount = [blockSize]( size_t samples ) { return ( samples + blockSize - 1 ) / blockSize; };
  std::vector<std::vector<int64_t>>              atlasB2P( blockCount( frameHeight ),
                                                           std::vector<int64_t>( blockCount( frameWidth ), -1 ) );
  std::vector<std::vector<std::vector<int64_t>>> tileB2P( tileCount );
  for ( size_t tileIndex = 0; tileIndex < tileCount; ++tileIndex ) {
    tileB2P[tileIndex].assign( blockCount( tileRects[tileIndex].height ),
                               std::vector<int64_t>( blockCount( tileRects[tileIndex].width ), -1 ) );
  }
  codec.atlasBlockToPatchByteString( data.atlasB2P, atlasB2P );

  data.tiles.resize( tileCount );
  data.tilesB2P.resize( tileCount );
  for ( size_t tileIndex = 0; tileIndex < tileCount; ++tileIndex ) {
    for ( size_t patchIndex = 0; patchIndex < tilePatchParams[tileIndex].size(); ++patchIndex ) {
      codec.tilePatchCommonByteString( data.tiles[tileIndex], tileIndex, patchIndex, tilePatchParams );
      codec.tilePatchApplicationByteString( data.tiles[tileIndex], tileIndex, patchIndex, tilePatchParams );
    }
    codec.tileBlockToPatchByteString( data.tilesB2P[tileIndex], tileIndex, tileB2P );
  }
  return true;
}

#ifdef CONFORMANCE_TRACE
void generateConformance( PCCHighLevelSyntax &hls, PCCLogger &logger ) {
  GSAtlasHashData data;
  if ( !collectAtlasHashData( hls, "GS conformance trace", data ) ) { return; }

  PCCContext   context;
  auto        &vps         = hls.getVpsList().front();
  auto        &atgl        = *data.tileLayers.front();
  auto        &ath         = atgl.getHeader();
  auto        &afps        = hls.getAtlasFrameParameterSet( ath.getAtlasFrameParameterSetId() );
  auto        &asps        = hls.getAtlasSequenceParameterSet( afps.getAtlasSequenceParameterSetId() );
  auto        &afti        = afps.getAtlasFrameTileInformationRbsp();
  const size_t tileCount   = data.tileLayers.size();
  const auto   frameIndex  = ath.getFrameIndex();
  const auto   frameWidth  = asps.getFrameWidth();
  const auto   frameHeight = asps.getFrameHeight();
  const auto   md5         = [&context]( std::vector<uint8_t> &bytes ) {
    return context.computeMD5( bytes.data(), bytes.size() );
  };

  if ( atgl.getSEI().seiIsPresent( NAL_PREFIX_ESEI, VPCC_REGISTERED ) ) {
    auto *registered = static_cast<SEIVPCCRegistered *>( atgl.getSEI().getSei( NAL_PREFIX_ESEI, VPCC_REGISTERED ) );
    if ( registered->getVpccPayloadType() == GS_CAMERA_MODEL_INFO ) {
      auto *cameraInfo = static_cast<SEIGsCameraModelInfo *>( registered );
      auto &seiData    = cameraInfo->getMD5ByteStrData();
      if ( !seiData.empty() ) {
        const auto digest = md5( seiData );
        logger.traceHLS( "**********GS_CAMERA_MODEL_INFO_ESEI***********\nSEI%02d-%02dMD5 = ",
                         cameraInfo->getPayloadType(), cameraInfo->getVpccPayloadType() );
        for ( auto value : digest ) { logger.traceHLS( "%02x", value ); }
        logger.traceHLS( "\n" );
        seiData.clear();
      }
    }
  }

  auto &lastLayer = hls.getAtlasTileLayerList().back();
  if ( lastLayer.getSEI().seiIsPresent( NAL_SUFFIX_ESEI, DECODED_ATLAS_INFORMATION_HASH ) ) {
    auto *hashSei = static_cast<SEIDecodedAtlasInformationHash *>(
        lastLayer.getSEI().getSei( NAL_SUFFIX_ESEI, DECODED_ATLAS_INFORMATION_HASH ) );
    auto &seiData = hashSei->getMD5ByteStrData();
    if ( !seiData.empty() ) {
      logger.traceHLS( "**********DECODED_ATLAS_INFORMATION_HASH_NSEI***********\nSEI%02dMD5 = ",
                       int( hashSei->getPayloadType() ) );
      for ( auto value : md5( seiData ) ) { logger.traceHLS( "%02x", value ); }
      logger.traceHLS( "\n" );
      seiData.clear();
    }
  }

  logger.traceHLS( "AtlasFrameIndex = %zu\nHLSMD5 = ", frameIndex );
  for ( auto value : md5( data.highLevel ) ) { logger.traceHLS( "%02x", value ); }
  logger.traceHLS( "\n" );

  auto        &attributeInfo      = vps.getAttributeInformation( 0 );
  const size_t attributeCount     = attributeInfo.getAttributeCount();
  size_t       attributeDimension = 0;
  for ( size_t attributeIdx = 0; attributeIdx < attributeCount; ++attributeIdx ) {
    attributeDimension =
        std::max<size_t>( attributeDimension, attributeInfo.getAttributeDimensionMinus1( attributeIdx ) + 1 );
  }

  logger.traceAtlas(
      "AtlasFrameIndex = %zu\nAtlasFrameOrderCntVal = %zu, AtlasFrameWidthMax = %zu, AtlasFrameHeightMax = %zu, "
      "AtlasID = %zu, ASPSFrameSize = %zu, VPSMapCount = %zu, AttributeCount = %zu, AttributeDimension = %zu, "
      "NumTilesAtlasFrame = %zu, AtlasTotalNumProjPatches = 0, AtlasTotalNumRawPatches = %zu, "
      "AtlasTotalNumEomPatches = 0, Atlas MD5 = ",
      size_t( frameIndex ), size_t( atgl.getAtlasFrmOrderCntVal() ), size_t( frameWidth ), size_t( frameHeight ),
      size_t( vps.getAtlasId( 0 ) ), size_t( frameWidth ) * size_t( frameHeight ),
      size_t( vps.getMapCountMinus1( 0 ) ) + 1, size_t( attributeCount ), size_t( attributeDimension ),
      size_t( afti.getNumTilesInAtlasFrameMinus1() ) + 1, data.atlasPatchCount );
  for ( auto value : md5( data.atlas ) ) { logger.traceAtlas( "%02x", value ); }
  logger.traceAtlas( ", Atlas B2P MD5 = " );
  for ( auto value : md5( data.atlasB2P ) ) { logger.traceAtlas( "%02x", value ); }
  logger.traceAtlas( "\n" );

  logger.traceTiles( "AtlasFrameIndex = %zu\n", size_t( frameIndex ) );
  for ( size_t tileIndex = 0; tileIndex < tileCount; ++tileIndex ) {
    auto       &tileLayer = *data.tileLayers[tileIndex];
    const auto &rect      = data.tileRects[tileIndex];
    logger.traceTiles(
        "TileID = %zu, AtlasFrameOrderCntVal = %zu, TileType = %d, TileOffsetX = %zu, TileOffsetY = %zu, "
        "TileWidth = %zu, TileHeight = %zu, Tile MD5 = ",
        size_t( tileLayer.getHeader().getId() ), size_t( tileLayer.getAtlasFrmOrderCntVal() ),
        int( tileLayer.getHeader().getType() ), rect.x, rect.y, rect.width, rect.height );
    for ( auto value : md5( data.tiles[tileIndex] ) ) { logger.traceTiles( "%02x", value ); }
    logger.traceTiles( ", Tile B2P MD5 = " );
    for ( auto value : md5( data.tilesB2P[tileIndex] ) ) { logger.traceTiles( "%02x", value ); }
    logger.traceTiles( "\n" );
  }
}

uint16_t reconstructedMapValue( PCCGSVideoFrames   &videoFrames,
                                PCCHighLevelSyntax &hls,
                                uint8_t             regionType,
                                size_t              attributeIndex,
                                size_t              partitionIndex,
                                uint8_t             lodMask,
                                size_t              tileId,
                                const Pixel2D      &position ) {
  auto &vps = hls.getVpsList().front();
  auto &pve = vps.getVpsPackedVideoExtension();
  if ( pve.isPresent() && pve.getPackedVideoPresentFlag( 0 ) ) {
    auto &pin = pve.getPackingInformation( 0 );
    for ( size_t regionIndex = 0; regionIndex <= pin.getRegionsCountMinus1(); ++regionIndex ) {
      auto &region = pin.getRegion( regionIndex );
      if ( region.getRegionTypeId() != regionType || region.getRegionLodMask() != lodMask ) { continue; }
      if ( region.getTileId() != tileId ) { continue; }
      if ( regionType == V3C_AVD &&
           ( region.getAttrIndex() != attributeIndex || region.getAttrPartitionIndex() != partitionIndex ) ) {
        continue;
      }
      size_t x = position.x + region.getTopLeftX();
      size_t y = position.y + region.getTopLeftY();
      x -= region.getUnpackTopLeftX();
      y -= region.getUnpackTopLeftY();
      return videoFrames.packedReconstructed[region.getPackedMapIndex()]
          .getFrame( region.getConstituentFrameIndex() )
          .getValue( 0, x, y );
    }
  }

  if ( regionType == V3C_GVD ) {
    return videoFrames.geometryReconstructed.getFrame( 0 ).getValue( 0, position.x, position.y );
  }
  return videoFrames.attributesReconstructed[attributeIndex][partitionIndex].getFrame( 0 ).getValue( 0, position.x,
                                                                                                     position.y );
}

bool generateConformancePointCloud( const PCCPointSet3                           &source,
                                    const std::vector<GSEncoderPatchInformation> &patches,
                                    PCCHighLevelSyntax                           &hls,
                                    PCCGSVideoFrames                             &videoFrames,
                                    PCCLogger                                    &logger ) {
  auto          &vps                = hls.getVpsList().front();
  auto          &ath                = hls.getAtlasTileLayerList().back().getHeader();
  auto          &attributeInfo      = vps.getAttributeInformation( 0 );
  auto          &afps               = hls.getAtlasFrameParameterSet( ath.getAtlasFrameParameterSetId() );
  auto          &asps               = hls.getAtlasSequenceParameterSet( afps.getAtlasSequenceParameterSetId() );
  auto          &aaps               = hls.getAtlasAdaptationParameterSet( ath.getAtlasAdaptationParameterSetId() );
  auto          &geometryPrediction = aaps.getAapsVpccGsExtension().getGsGeometryPrediction();
  const bool     predictionEnabled  = geometryPrediction.getGeometryPredictionEnableFlag();
  const uint64_t segmentSize        = geometryPrediction.getGeometryPredictionSegmentSize();
  const uint64_t geometryModulus    = uint64_t{ 1 } << ( asps.getGeometry2dBitdepthMinus1() + 1 );
  const size_t   frameIndex         = ath.getFrameIndex();
  PCCPointSet3   reconstructed      = source;
  size_t         rawPointCount      = 0;

  for ( const auto &patchInfo : patches ) {
    const auto &patch               = patchInfo.patch;
    uint64_t    previousGeometry[3] = {};
    rawPointCount += patch.getNumberOfRawPoints();
    for ( size_t pointOffset = 0; pointOffset < patch.getNumberOfRawPoints(); ++pointOffset ) {
      const size_t pointIndex  = patchInfo.pointsIndicesInPatch[pointOffset];
      const auto   getGeometry = [&]( size_t component ) {
        uint64_t value = reconstructedMapValue( videoFrames, hls, V3C_GVD, 0, 0, patch.getLodMask(), patch.tileIndex_,
                                                patchInfo.pointsPositionsIn2D[component][pointOffset] );
        if ( predictionEnabled && pointOffset % segmentSize != 0 ) {
          value = ( previousGeometry[component] + value + geometryModulus - geometryModulus / 2 ) % geometryModulus;
        }
        previousGeometry[component] = value;
        return value;
      };
      reconstructed.setPosition( pointIndex, PCCPoint3D( getGeometry( 0 ) + patch.u1_, getGeometry( 1 ) + patch.v1_,
                                                         getGeometry( 2 ) + patch.d1_ ) );
    }
  }

  for ( size_t attributeIndex = 0; attributeIndex < attributeInfo.getAttributeCount(); ++attributeIndex ) {
    const auto   attributeType  = attributeInfo.getAttributeTypeId( attributeIndex );
    const size_t partitionCount = attributeInfo.getAttributeDimensionPartitionsMinus1( attributeIndex ) + 1;
    for ( size_t partitionIndex = 0; partitionIndex < partitionCount; ++partitionIndex ) {
      TransferAttributeType transferType = TRAN_OPACITY;
      switch ( attributeType ) {
        case ATTR_TRANSPARENCY: transferType = TRAN_OPACITY; break;
        case ATTR_SPHERICAL_HARMONICS: transferType = TransferAttributeType( TRAN_SH0 + partitionIndex ); break;
        case ATTR_SCALE: transferType = TRAN_SCALE; break;
        case ATTR_ROTATION: transferType = TransferAttributeType( TRAN_ROTATION0 + partitionIndex ); break;
        default: continue;
      }
      const size_t channelCount =
          attributeInfo.getAttributePartitionChannelsMinus1( attributeIndex, partitionIndex ) + 1;
      for ( const auto &patchInfo : patches ) {
        const uint16_t dcOffset = attributeType == ATTR_SPHERICAL_HARMONICS
                                      ? getShDcOffset( attributeInfo.getAttribute2dBitdepthMinus1( attributeIndex ) + 1,
                                                       patchInfo.patch.shBitdepthDelta_ )
                                      : 0;
        for ( size_t pointOffset = 0; pointOffset < patchInfo.patch.getNumberOfRawPoints(); ++pointOffset ) {
          const size_t pointIndex = patchInfo.pointsIndicesInPatch[pointOffset];
          for ( size_t channel = 0; channel < channelCount; ++channel ) {
            const int value = reconstructedMapValue( videoFrames, hls, V3C_AVD, attributeIndex, partitionIndex,
                                                     patchInfo.patch.getLodMask(), patchInfo.patch.tileIndex_,
                                                     patchInfo.pointsPositionsIn2D[channel][pointOffset] );
            reconstructed.getAttribute( transferType, pointIndex )[channel] = std::max( 0, value - dcOffset );
          }
        }
      }
    }
  }

  auto checksum = reconstructed.computeChecksum( true );
  logger.tracePCFrame( "AtlasFrameIndex = %zu\n", frameIndex );
  logger.tracePCFrame( "PointCloudFrameOrderCntVal = %zu, NumProjPoints = 0, NumRawPoints = %zu, NumEomPoints = 0,",
                       frameIndex, rawPointCount );
  logger.tracePCFrame( " MD5 checksum = " );
  for ( auto value : checksum ) { logger.tracePCFrame( "%02x", value ); }
  logger.tracePCFrame( "\n" );
  logger.traceRecFrame( "AtlasFrameIndex = %zu\n MD5 checksum = ", frameIndex );
  for ( auto value : checksum ) { logger.traceRecFrame( "%02x", value ); }
  logger.traceRecFrame( "\n" );
  const auto adaptationParams = PCCAdaptation::deriveParameters( aaps, asps, attributeInfo );
  reconstructed.removeColors();
  if ( !reconstructed.hasOpacities() ) { reconstructed.addOpacities(); }
  if ( !reconstructed.hasSphericalHarmonics() ) { reconstructed.addSphericalHarmonics(); }
  if ( !reconstructed.hasScales() ) { reconstructed.addScales(); }
  if ( !reconstructed.hasRotations() ) { reconstructed.addRotations(); }
  if ( adaptationParams.enableAdaptiveShQuantization_ ) {
    reconstructed.addQuantizationGroupIds();
    auto &deltas = reconstructed.getQuantizationGroupBitDepthDeltas();
    deltas.clear();
    for ( const auto &patchInfo : patches ) {
      const int delta = patchInfo.patch.shBitdepthDelta_;
      auto      group = std::find( deltas.begin(), deltas.end(), delta );
      if ( group == deltas.end() ) {
        deltas.push_back( delta );
        group = deltas.end() - 1;
      }
      const uint16_t groupId = static_cast<uint16_t>( std::distance( deltas.begin(), group ) );
      for ( auto pointIndex : patchInfo.pointsIndicesInPatch ) {
        reconstructed.getQuantizationGroupIds()[pointIndex] = groupId;
      }
    }
  }
  PCCPointSetGS adaptedPointCloud;
  PCCAdaptation adaptation;
  if ( reconstructed.getPointCount() > 0 &&
       !adaptation.inverseAdapt( reconstructed, adaptedPointCloud, adaptationParams ) ) {
    std::cerr << "Inverse adaptation failed for conformance frame " << frameIndex << std::endl;
    return false;
  }
  const auto adaptedChecksum = adaptedPointCloud.computeChecksum( true );
  logger.traceAdaptFrame( "AtlasFrameIndex = %zu\n MD5 checksum = ", frameIndex );
  for ( auto value : adaptedChecksum ) { logger.traceAdaptFrame( "%02x", value ); }
  logger.traceAdaptFrame( "\n" );
  return true;
}
#endif
}  // namespace

bool PCCGSConformance::addDecodedAtlasInformationHashSei( PCCHighLevelSyntax &hls, uint8_t hashType ) {
  if ( hashType > 2 ) {
    std::cerr << "Unsupported decoded atlas information hash type: " << int( hashType ) << std::endl;
    return false;
  }
  GSAtlasHashData data;
  if ( !collectAtlasHashData( hls, "GS decoded atlas information hash SEI", data ) ) { return false; }

  // The reader attaches suffix SEI messages to the preceding tile layer, so use the last one in bitstream order.
  auto &sei = static_cast<SEIDecodedAtlasInformationHash &>(
      hls.getAtlasTileLayerList().back().getSEI().addSeiSuffix( DECODED_ATLAS_INFORMATION_HASH, true ) );
  const size_t tileCount = data.tileLayers.size();
  sei.setCancelFlag( false );
  sei.setPersistenceFlag( true );
  sei.setHashType( hashType );
  sei.setDecodedHighLevelHashPresentFlag( true );
  sei.setDecodedAtlasHashPresentFlag( true );
  sei.setDecodedAtlasB2pHashPresentFlag( true );
  sei.setDecodedAtlasTilesHashPresentFlag( true );
  sei.setDecodedAtlasTilesB2pHashPresentFlag( true );
  sei.allocateAtlasTilesHash( tileCount );
  size_t tileIdBits = 1;
  while ( ( size_t{ 1 } << tileIdBits ) < tileCount ) { ++tileIdBits; }
  sei.setTileIdLenMinus1( static_cast<uint32_t>( tileIdBits - 1 ) );
  for ( size_t tileIndex = 0; tileIndex < tileCount; ++tileIndex ) {
    sei.setTileId( tileIndex, static_cast<uint32_t>( data.tileLayers[tileIndex]->getHeader().getId() ) );
  }

  PCCContext context;
  if ( hashType == 0 ) {
    const auto md5 = [&context]( std::vector<uint8_t> &bytes ) {
      return context.computeMD5( bytes.data(), bytes.size() );
    };
    const auto highLevel = md5( data.highLevel );
    const auto atlas     = md5( data.atlas );
    const auto atlasB2P  = md5( data.atlasB2P );
    for ( size_t i = 0; i < 16; ++i ) {
      sei.setHighLevelMd5( i, highLevel[i] );
      sei.setAtlasMd5( i, atlas[i] );
      sei.setAtlasB2pMd5( i, atlasB2P[i] );
    }
    for ( size_t tileIndex = 0; tileIndex < tileCount; ++tileIndex ) {
      const auto tile    = md5( data.tiles[tileIndex] );
      const auto tileB2P = md5( data.tilesB2P[tileIndex] );
      for ( size_t i = 0; i < 16; ++i ) {
        sei.setAtlasTilesMd5( tileIndex, i, tile[i] );
        sei.setAtlasTilesB2pMd5( tileIndex, i, tileB2P[i] );
      }
    }
  } else if ( hashType == 1 ) {
    const auto crc = [&context]( std::vector<uint8_t> &bytes ) {
      return context.computeCRC( bytes.data(), bytes.size() );
    };
    sei.setHighLevelCrc( crc( data.highLevel ) );
    sei.setAtlasCrc( crc( data.atlas ) );
    sei.setAtlasB2pCrc( crc( data.atlasB2P ) );
    for ( size_t tileIndex = 0; tileIndex < tileCount; ++tileIndex ) {
      sei.setAtlasTilesCrc( tileIndex, crc( data.tiles[tileIndex] ) );
      sei.setAtlasTilesB2pCrc( tileIndex, crc( data.tilesB2P[tileIndex] ) );
    }
  } else {
    const auto checkSum = [&context]( std::vector<uint8_t> &bytes ) {
      return context.computeCheckSum( bytes.data(), bytes.size() );
    };
    sei.setHighLevelCheckSum( checkSum( data.highLevel ) );
    sei.setAtlasCheckSum( checkSum( data.atlas ) );
    sei.setAtlasB2pCheckSum( checkSum( data.atlasB2P ) );
    for ( size_t tileIndex = 0; tileIndex < tileCount; ++tileIndex ) {
      sei.setAtlasTilesCheckSum( tileIndex, checkSum( data.tiles[tileIndex] ) );
      sei.setAtlasTilesB2pCheckSum( tileIndex, checkSum( data.tilesB2P[tileIndex] ) );
    }
  }
  return true;
}

#ifdef CONFORMANCE_TRACE
void PCCGSConformance::traceConformance( PCCHighLevelSyntax &hls, PCCLogger &logger ) {
  generateConformance( hls, logger );
}

bool PCCGSConformance::traceConformancePointCloud( const PCCPointSet3                           &source,
                                                   const std::vector<GSEncoderPatchInformation> &patches,
                                                   PCCHighLevelSyntax                           &hls,
                                                   PCCGSVideoFrames                             &videoFrames,
                                                   PCCLogger                                    &logger ) {
  return generateConformancePointCloud( source, patches, hls, videoFrames, logger );
}
#endif
