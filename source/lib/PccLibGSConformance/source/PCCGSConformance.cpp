#include "PCCGSConformance.h"
#include "PCCConformance.h"
#include "PCCConformanceParameters.h"

#include "PCCCodec.h"
#include "PCCContext.h"
#include "PCCGSMapGenerator.h"
#include "PCCGSPatchInfo.h"

using namespace pcc;

void PCCGSConformance::check( const PCCConformanceParameters &params ) {
  std::cout << "GS conformance: shared V3C log and level checks" << std::endl;
  PCCConformance conformance;
  conformance.check( params );
}
namespace {
#ifdef CONFORMANCE_TRACE
class PCCGSEncoderConformanceCodec : public PCCCodec {
 public:
  using PCCCodec::deriveTilePartitions;
  using PCCCodec::afpsCommonByteString;
  using PCCCodec::afpsApplicationByteString;
  using PCCCodec::aspsApplicationByteString;
  using PCCCodec::aspsCommonByteString;
  using PCCCodec::atlasBlockToPatchByteString;
  using PCCCodec::atlasPatchApplicationByteString;
  using PCCCodec::atlasPatchCommonByteString;
  using PCCCodec::tileBlockToPatchByteString;
  using PCCCodec::tilePatchApplicationByteString;
  using PCCCodec::tilePatchCommonByteString;
};

void generateConformance( PCCHighLevelSyntax &hls, PCCLogger &logger ) {
  if ( hls.getAtlasTileLayerList().empty() ) { return; }

  PCCGSEncoderConformanceCodec codec;
  PCCContext context;
  auto      &vps       = hls.getVpsList().front();
  auto      &atgl      = hls.getAtlasTileLayerList().back();
  auto      &ath       = atgl.getHeader();
  auto      &afps      = hls.getAtlasFrameParameterSet( ath.getAtlasFrameParameterSetId() );
  auto      &asps      = hls.getAtlasSequenceParameterSet( afps.getAtlasSequenceParameterSetId() );
  auto      &afti      = afps.getAtlasFrameTileInformationRbsp();
  auto      &atdu      = atgl.getDataUnit();
  const auto frameIndex = ath.getFrameIndex();
  const auto frameWidth = asps.getFrameWidth();
  const auto frameHeight = asps.getFrameHeight();
  const auto patchCount = atdu.getPatchCount() > 0 ? atdu.getPatchCount() - 1 : 0;
  const size_t rawShiftBits = afps.getRaw3dOffsetBitCountExplicitModeFlag()
                                  ? asps.getGeometry3dBitdepthMinus1() - ath.getRaw3dOffsetAxisBitCountMinus1()
                                  : asps.getGeometry2dBitdepthMinus1() + 1;

  static_cast<PCCHighLevelSyntax &>( context ) = hls;
  context.resizeAtlas( vps.getAtlasCountMinus1() + 1 );
  context.setAtlasIndex( 0 );
  context.resize( frameIndex + 1 );
  auto &contextAfps = context.getAtlasFrameParameterSet( ath.getAtlasFrameParameterSetId() );
  auto &contextAsps = context.getAtlasSequenceParameterSet( contextAfps.getAtlasSequenceParameterSetId() );
  codec.deriveTilePartitions( contextAsps, contextAfps );
  auto &contextAfti = contextAfps.getAtlasFrameTileInformationRbsp();
  context[frameIndex].getPartitionWidth() = contextAfti.getPartitionWidth();
  context[frameIndex].getPartitionHeight() = contextAfti.getPartitionHeight();
  context[frameIndex].getPartitionPosX() = contextAfti.getPartitionPosX();
  context[frameIndex].getPartitionPosY() = contextAfti.getPartitionPosY();

  std::vector<uint8_t> highLevelData;
  codec.aspsCommonByteString( highLevelData, asps );
  codec.aspsApplicationByteString( highLevelData, asps, afps );
  codec.afpsCommonByteString( highLevelData, context, ath.getAtlasFrameParameterSetId(), frameIndex );
  codec.afpsApplicationByteString( highLevelData, asps, afps );
  const auto highLevelDigest = context.computeMD5( highLevelData.data(), highLevelData.size() );

  if ( atgl.getSEI().seiIsPresent( NAL_PREFIX_ESEI, VPCC_REGISTERED ) ) {
    auto *registered = static_cast<SEIVPCCRegistered *>( atgl.getSEI().getSei( NAL_PREFIX_ESEI, VPCC_REGISTERED ) );
    if ( registered->getVpccPayloadType() == GS_CAMERA_MODEL_INFO ) {
      auto *cameraInfo = static_cast<SEIGsCameraModelInfo *>( registered );
      auto &seiData    = cameraInfo->getMD5ByteStrData();
      if ( !seiData.empty() ) {
        const auto digest = context.computeMD5( seiData.data(), seiData.size() );
        logger.traceHLS( "**********GS_CAMERA_MODEL_INFO_ESEI***********\nSEI%02dMD5 = ", cameraInfo->getPayloadType() );
        for ( auto value : digest ) { logger.traceHLS( "%02x", value ); }
        logger.traceHLS( "\n" );
        seiData.clear();
      }
    }
  }

  logger.traceHLS( "AtlasFrameIndex = %zu\nHLSMD5 = ", frameIndex );
  for ( auto value : highLevelDigest ) { logger.traceHLS( "%02x", value ); }
  logger.traceHLS( "\n" );

  std::vector<PatchParams>              atlasPatchParams;
  std::vector<std::vector<PatchParams>> tilePatchParams( 1 );
  atlasPatchParams.reserve( patchCount );
  tilePatchParams[0].reserve( patchCount );
  for ( size_t patchIndex = 0; patchIndex < patchCount; ++patchIndex ) {
    auto &rawPatch = atdu.getPatchInformationData( patchIndex ).getRawPatchDataUnit();
    PatchParams patch;
    patch.patchType_             = RAW;
    patch.patchInAuxVideo_       = rawPatch.getPatchInAuxiliaryVideoFlag();
    patch.patch2dPosX_           = rawPatch.get2dPosX();
    patch.patch2dPosY_           = rawPatch.get2dPosY();
    patch.patch2dSizeX_          = rawPatch.get2dSizeXMinus1() + 1;
    patch.patch2dSizeY_          = rawPatch.get2dSizeYMinus1() + 1;
    patch.patch3dOffsetU_        = rawPatch.get3dOffsetU() << rawShiftBits;
    patch.patch3dOffsetV_        = rawPatch.get3dOffsetV() << rawShiftBits;
    patch.patch3dOffsetD_        = rawPatch.get3dOffsetD() << rawShiftBits;
    patch.patchRawPoints_        = rawPatch.getRawPointsMinus1() + 1;
    atlasPatchParams.push_back( patch );
    tilePatchParams[0].push_back( patch );
  }

  auto &attributeInfo = vps.getAttributeInformation( 0 );
  const size_t attributeCount = attributeInfo.getAttributeCount();
  const size_t attributeDimension = attributeCount > 0 ? attributeInfo.getAttributeDimensionMinus1( 0 ) + 1 : 0;
  std::vector<uint8_t> atlasData;
  for ( size_t patchIndex = 0; patchIndex < atlasPatchParams.size(); ++patchIndex ) {
    codec.atlasPatchCommonByteString( atlasData, patchIndex, atlasPatchParams );
    codec.atlasPatchApplicationByteString( atlasData, patchIndex, atlasPatchParams );
  }
  const auto atlasDigest = context.computeMD5( atlasData.data(), atlasData.size() );

  // bacause we only have one tile the size of the frame, there is no current loop over tiles
  const size_t tileWidth = frameWidth;
  const size_t tileHeight = frameHeight;
  std::vector<uint8_t> tileData;
  for ( size_t patchIndex = 0; patchIndex < tilePatchParams[0].size(); ++patchIndex ) {
    codec.tilePatchCommonByteString( tileData, 0, patchIndex, tilePatchParams );
    codec.tilePatchApplicationByteString( tileData, 0, patchIndex, tilePatchParams );
  }
  const auto tileDigest = context.computeMD5( tileData.data(), tileData.size() );

  const size_t blockSize = size_t{ 1 } << asps.getLog2PatchPackingBlockSize();
  const size_t atlasBlockWidth = ( frameWidth + blockSize - 1 ) / blockSize;
  const size_t atlasBlockHeight = ( frameHeight + blockSize - 1 ) / blockSize;
  std::vector<std::vector<int64_t>> atlasB2P( atlasBlockHeight, std::vector<int64_t>( atlasBlockWidth, -1 ) );
  std::vector<std::vector<std::vector<int64_t>>> tileB2P(
      1, std::vector<std::vector<int64_t>>( atlasBlockHeight, std::vector<int64_t>( atlasBlockWidth, -1 ) ) );
  std::vector<uint8_t> b2pData;
  codec.atlasBlockToPatchByteString( b2pData, atlasB2P );
  const auto atlasB2PDigest = context.computeMD5( b2pData.data(), b2pData.size() );
  b2pData.clear();
  codec.tileBlockToPatchByteString( b2pData, 0, tileB2P );
  const auto tileB2PDigest = context.computeMD5( b2pData.data(), b2pData.size() );

  logger.traceAtlas(
      "AtlasFrameIndex = %zu\nAtlasFrameOrderCntVal = %zu, AtlasFrameWidthMax = %zu, AtlasFrameHeightMax = %zu, "
      "AtlasID = %zu, ASPSFrameSize = %zu, VPSMapCount = %zu, AttributeCount = %zu, AttributeDimension = %zu, "
      "NumTilesAtlasFrame = %zu, AtlasTotalNumProjPatches = 0, AtlasTotalNumRawPatches = %zu, "
      "AtlasTotalNumEomPatches = 0, Atlas MD5 = ",
      frameIndex, atgl.getAtlasFrmOrderCntVal(), frameWidth, frameHeight, vps.getAtlasId( 0 ), frameWidth * frameHeight,
      vps.getMapCountMinus1( 0 ) + 1, attributeCount, attributeDimension, afti.getNumTilesInAtlasFrameMinus1() + 1,
      patchCount );
  for ( auto value : atlasDigest ) { logger.traceAtlas( "%02x", value ); }
  logger.traceAtlas( ", Atlas B2P MD5 = " );
  for ( auto value : atlasB2PDigest ) { logger.traceAtlas( "%02x", value ); }
  logger.traceAtlas( "\n" );

  logger.traceTiles(
      "AtlasFrameIndex = %zu\nTileID = %zu, AtlasFrameOrderCntVal = %zu, TileType = %d, TileOffsetX = 0, "
      "TileOffsetY = 0, TileWidth = %zu, TileHeight = %zu, Tile MD5 = ",
      frameIndex, ath.getId(), atgl.getAtlasFrmOrderCntVal(), ath.getType(), tileWidth, tileHeight );
  for ( auto value : tileDigest ) { logger.traceTiles( "%02x", value ); }
  logger.traceTiles( ", Tile B2P MD5 = " );
  for ( auto value : tileB2PDigest ) { logger.traceTiles( "%02x", value ); }
  logger.traceTiles( "\n" );
}

uint16_t reconstructedMapValue( PCCGSVideoFrames     &videoFrames,
                                PCCHighLevelSyntax   &hls,
                                uint8_t               regionType,
                                size_t                attributeIndex,
                                size_t                partitionIndex,
                                uint8_t               lodMask,
                                const Pixel2D        &position ) {
  auto &vps = hls.getVpsList().front();
  auto &pve = vps.getVpsPackedVideoExtension();
  if ( pve.isPresent() && pve.getPackedVideoPresentFlag( 0 ) ) {
    auto &pin = pve.getPackingInformation( 0 );
    for ( size_t regionIndex = 0; regionIndex <= pin.getRegionsCountMinus1(); ++regionIndex ) {
      auto &region = pin.getRegion( regionIndex );
      if ( region.getRegionTypeId() != regionType || region.getRegionLodMask() != lodMask ) { continue; }
      if ( regionType == V3C_AVD &&
           ( region.getAttrIndex() != attributeIndex || region.getAttrPartitionIndex() != partitionIndex ) ) {
        continue;
      }
      size_t x = position.x + region.getTopLeftX();
      size_t y = position.y + region.getTopLeftY();
      if ( lodMask != 0 ) {
        x -= region.getUnpackTopLeftX();
        y -= region.getUnpackTopLeftY();
      }
      return videoFrames.packedReconstructed[region.getPackedMapIndex()]
          .getFrame( region.getConstituentFrameIndex() )
          .getValue( 0, x, y );
    }
  }

  if ( regionType == V3C_GVD ) { return videoFrames.geometryReconstructed.getFrame( 0 ).getValue( 0, position.x, position.y ); }
  return videoFrames.attributesReconstructed[attributeIndex][partitionIndex].getFrame( 0 ).getValue(
        0, position.x, position.y );
}

void generateConformancePointCloud( const PCCPointSet3                       &source,
                                 const std::vector<GSEncoderPatchInformation> &patches,
                                 PCCHighLevelSyntax                         &hls,
                                 PCCGSVideoFrames                           &videoFrames,
                                 PCCLogger                                  &logger ) {
  auto &vps = hls.getVpsList().front();
  auto &ath = hls.getAtlasTileLayerList().back().getHeader();
  auto &attributeInfo = vps.getAttributeInformation( 0 );
  const size_t frameIndex = ath.getFrameIndex();
  PCCPointSet3 reconstructed = source;
  size_t rawPointCount = 0;

  for ( const auto &patchInfo : patches ) {
    const auto &patch = patchInfo.patch;
    rawPointCount += patch.getNumberOfRawPoints();
    for ( size_t pointOffset = 0; pointOffset < patch.getNumberOfRawPoints(); ++pointOffset ) {
      const size_t pointIndex = patchInfo.pointsIndicesInPatch[pointOffset];
      const auto   getGeometry = [&]( size_t component ) {
        return reconstructedMapValue( videoFrames, hls, V3C_GVD, 0, 0, patch.getLodMask(),
                                      patchInfo.pointsPositionsIn2D[component][pointOffset] );
      };
      reconstructed.setPosition(
          pointIndex,
          PCCPoint3D( getGeometry( 0 ) + patch.u1_, getGeometry( 1 ) + patch.v1_, getGeometry( 2 ) + patch.d1_ ) );
    }
  }

  for ( size_t attributeIndex = 0; attributeIndex < attributeInfo.getAttributeCount(); ++attributeIndex ) {
    const auto attributeType = attributeInfo.getAttributeTypeId( attributeIndex );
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
      const size_t channelCount = attributeInfo.getAttributePartitionChannelsMinus1( attributeIndex, partitionIndex ) + 1;
      for ( const auto &patchInfo : patches ) {
        for ( size_t pointOffset = 0; pointOffset < patchInfo.patch.getNumberOfRawPoints(); ++pointOffset ) {
          const size_t pointIndex = patchInfo.pointsIndicesInPatch[pointOffset];
          for ( size_t channel = 0; channel < channelCount; ++channel ) {
            reconstructed.getAttribute( transferType, pointIndex )[channel] = reconstructedMapValue(
                videoFrames, hls, V3C_AVD, attributeIndex, partitionIndex, patchInfo.patch.getLodMask(),
              patchInfo.pointsPositionsIn2D[channel][pointOffset] );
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
}
#endif
}  // namespace

#ifdef CONFORMANCE_TRACE
void PCCGSConformance::traceConformance( PCCHighLevelSyntax &hls, PCCLogger &logger ) {
  generateConformance( hls, logger );
}

void PCCGSConformance::traceConformancePointCloud( const PCCPointSet3 &source,
                                                  const std::vector<GSEncoderPatchInformation> &patches,
                                                  PCCHighLevelSyntax &hls,
                                                  PCCGSVideoFrames &videoFrames,
                                                  PCCLogger &logger ) {
  generateConformancePointCloud( source, patches, hls, videoFrames, logger );
}
#endif
