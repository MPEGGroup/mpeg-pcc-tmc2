#include "PCCGSConformance.h"
#include "PCCConformance.h"
#include "PCCConformanceParameters.h"

#include "PCCCodec.h"
#include "PCCAdaptation.h"
#include "PCCContext.h"
#include "PCCGSMapGenerator.h"
#include "PCCGSPatchInfo.h"
#include "PCCConfigurationFileParser.h"
#include <cstdint>

using namespace pcc;

void PCCGSConformance::check( const PCCConformanceParameters &params ) {
  std::cout << "GS conformance: shared V3C log and level checks" << std::endl;
  PCCConformance conformance;
  conformance.check( params, 3 );
}

uint8_t PCCGSConformance::closestLevelIdc( size_t requestedLevelIdc ) {
  if ( requestedLevelIdc == 180 ) { return 180; }
  const size_t levelCount = sizeof( GSLevelIdcTable ) / sizeof( GSLevelIdcTable[0] );
  uint8_t      closestIdc = GSLevelIdcTable[0];
  size_t       closestDistance = requestedLevelIdc > closestIdc ? requestedLevelIdc - closestIdc
                                                                 : closestIdc - requestedLevelIdc;
  for ( size_t levelIndex = 1; levelIndex < levelCount; ++levelIndex ) {
    const uint8_t candidateIdc = GSLevelIdcTable[levelIndex];
    const size_t distance = requestedLevelIdc > candidateIdc ? requestedLevelIdc - candidateIdc
                                                               : candidateIdc - requestedLevelIdc;
    if ( distance < closestDistance ) {
      closestIdc = candidateIdc;
      closestDistance = distance;
    }
  }
  return closestIdc;
}

uint8_t PCCGSConformance::determineLevelIdc( PCCHighLevelSyntax &hls,
                                             PCCGSVideoFrames &videoFrames,
                                             size_t frameRate,
                                             int &tierFlag ) {
  constexpr uint8_t fallbackLevelIdc = 180;
  if ( frameRate == 0 || hls.getAtlasTileLayerList().empty() || hls.getVpsList().empty() ) {
    std::cout << "GS level selection unavailable: frameRate=" << frameRate
              << ", atlasFrames=" << hls.getAtlasTileLayerList().size() << ", VPSs=" << hls.getVpsList().size()
              << "; using legacy levelIdc=" << static_cast<size_t>( fallbackLevelIdc ) << std::endl;
    if ( tierFlag == 2 ) { tierFlag = 0; }
    return fallbackLevelIdc;
  }
  const bool autoTier = tierFlag == 2;
  if ( tierFlag < 0 || tierFlag > 2 ) {
    std::cerr << "GS level selection received invalid tierFlag=" << tierFlag << "; using tier 0.\n";
    tierFlag = 0;
  }
  std::cout << "Determining GS level for frameRate=" << frameRate << ", atlasFrames=" << hls.getAtlasTileLayerList().size() << ", VPSs=" << hls.getVpsList().size() << std::endl;
  const size_t atlasIndex = 0;
  auto         &vps       = hls.getVpsList().front();
  // Table H.13: Level limits for V-PCC GS and V-PCC GS Still profiles
  auto& atglList = hls.getAtlasTileLayerList();
  int maxFrameIndex = -1;
  for (size_t i = 0; i < atglList.size(); i++) {
    maxFrameIndex = std::max(maxFrameIndex, static_cast<int>(atglList[i].getHeader().getFrameIndex()));
  }
  int frameCount = maxFrameIndex + 1;
  std::cout << "maxFrameIndex=" << maxFrameIndex << ", frameCount=" << frameCount << std::endl;
  int maxGSPerFrame = 0;
  int totalRawPatches = 0;
  int totalGS = 0;
  for(int frIdx = 0; frIdx <= maxFrameIndex; frIdx++) {
    bool frameExists = false;
    int GSPerFrame = 0;
    int rawPatchesPerFrame = 0;
    for (auto& atgl : atglList) {
    auto        &ath        = atgl.getHeader();
     if (static_cast<int>(ath.getFrameIndex()) == frIdx) {
        frameExists = true;
        auto& dataUnit = atgl.getDataUnit();
        for(int p=0; p< dataUnit.getPatchCount(); p++) {
          auto& patch = dataUnit.getPatchInformationData( p );
          if ( getPatchType( ath.getType(), patch.getPatchMode() ) == RAW_PATCH ) {
            GSPerFrame += patch.getRawPatchDataUnit().getRawPointsMinus1() + 1;
            rawPatchesPerFrame++;
          }
        }
      }
    }
    if (!frameExists) {
      frameCount--;
    } else {
      std::cout << "Frame " << frIdx << ": GSPerFrame=" << GSPerFrame << ", rawPatchesPerFrame=" << rawPatchesPerFrame << std::endl;
      maxGSPerFrame = std::max(maxGSPerFrame, GSPerFrame);
      totalGS += GSPerFrame;
      totalRawPatches += rawPatchesPerFrame;
    }
  }
  int maxGSPerSecond = (totalGS / frameCount) * frameRate;
  int maxRawPatchesPerSecond = (totalRawPatches / frameCount) * frameRate;
  // Table H.14 - Video bitstream level limits for V-PCC GS and V-PCC GS Still profiles
  auto        &ai         = vps.getAttributeInformation( atlasIndex );
  int maxPictureSize = 0;
  int totalLumaSamples = 0;
  uint64_t aggregateBitrateKbps = 0;
  const size_t levelCount = sizeof( GSLevelTable ) / sizeof( GSLevelTable[0] );
  if ( vps.getVpsPackedVideoExtension().getPackedVideoPresentFlag( atlasIndex ) ) {
    auto &packingInfo = vps.getVpsPackedVideoExtension().getPackingInformation( atlasIndex );
    for ( uint8_t packedMapIndex = 0; packedMapIndex <= packingInfo.getPackedMapCountMinus1(); ++packedMapIndex ) {
      auto& packedVideo = videoFrames.packedReconstructed[packedMapIndex];
      int maxPictureSizePacked = 0;
      for(auto &img : packedVideo) {
        totalLumaSamples += static_cast<int>(img.getWidth() * img.getHeight());
        maxPictureSizePacked = std::max(maxPictureSizePacked, static_cast<int>(img.getWidth() * img.getHeight()));
      }
      auto  videoType      = PCCVideoType( VIDEO_PACKED + packedMapIndex );
      auto &videoBitstream = hls.getVideoBitstream( videoType );
      const uint64_t bitrate = ( static_cast<uint64_t>( videoBitstream.size() ) * 8 / (double)frameCount ) * (frameRate / 1000.0);
      std::cout << "Processing packed video bitstream for packedMapIndex=" << static_cast<int>(packedMapIndex)
            << ", videoBitstream.size()=" << videoBitstream.size()
            << " (" << bitrate
                << " kbps), maxPictureSize=" << maxPictureSizePacked << std::endl;
      maxPictureSize = std::max(maxPictureSize, maxPictureSizePacked);
    }
  }
  if ( vps.getGeometryVideoPresentFlag( atlasIndex ) ) {
    int maxPictureSizeGeo = 0;
    for ( auto &img : videoFrames.geometryReconstructed ) {
      totalLumaSamples += static_cast<int>(img.getWidth() * img.getHeight());
      maxPictureSizeGeo = std::max(maxPictureSizeGeo, static_cast<int>(img.getWidth() * img.getHeight()));
    }
    auto  videoType      = PCCVideoType( VIDEO_GEOMETRY );
    auto &videoBitstream = hls.getVideoBitstream( videoType );
    const uint64_t bitrate = ( static_cast<uint64_t>( videoBitstream.size() ) * 8.0 / (double)frameCount ) * ((double)frameRate / 1000.0);
    std::cout << "Processing geometry video bitstream, videoBitstream.size()=" << videoBitstream.size()
              << " (" << bitrate << " kbps), maxPictureSize=" << maxPictureSizeGeo << std::endl;
    maxPictureSize = std::max(maxPictureSize, maxPictureSizeGeo);
  }
  for ( size_t attributeIdx = 0; attributeIdx < ai.getAttributeCount(); ++attributeIdx ) {
    const size_t partitionCount = ai.getAttributeDimensionPartitionsMinus1( attributeIdx );
    for ( size_t partitionIdx = 0; partitionIdx <= partitionCount; ++partitionIdx ) {
      if ( vps.getAttributeVideoPresentFlag( atlasIndex ) ) {
        int maxPictureSizeAttr = 0;
        for ( auto &img : videoFrames.attributesReconstructed[attributeIdx][partitionIdx] ) {
          totalLumaSamples += static_cast<int>(img.getWidth() * img.getHeight());
          maxPictureSizeAttr = std::max(maxPictureSizeAttr, static_cast<int>(img.getWidth() * img.getHeight()));
        }
        auto  videoType      = PCCVideoType( VIDEO_ATTRIBUTE + attributeIdx );
        auto &videoBitstream = hls.getVideoBitstream( videoType );
        const uint64_t bitrate = ( static_cast<uint64_t>( videoBitstream.size() ) * 8.0 / (double)frameCount ) * ((double)frameRate / 1000.0);
        std::cout << "Processing attribute video bitstream for attributeIdx=" << attributeIdx
            << ", partitionIdx=" << partitionIdx
            << ", videoBitstream.size()=" << videoBitstream.size()
            << " (" << bitrate
                  << " kbps), maxPictureSize=" << maxPictureSizeAttr << std::endl;
        maxPictureSize = std::max(maxPictureSize, maxPictureSizeAttr);
      }
    }
  }
  uint64_t totalVideoBytes = 0;
  for ( size_t videoIndex = 0; videoIndex < hls.getVideoBitstreamCount(); ++videoIndex ) {
    totalVideoBytes += hls.getVideoBitstream( videoIndex ).size();
  }
  const uint64_t bitrateDenominator = static_cast<uint64_t>( frameCount ) * 1000;
  if ( bitrateDenominator > 0 ) {
    const uint64_t bitrateNumerator = totalVideoBytes * 8 * frameRate;
    aggregateBitrateKbps = ( bitrateNumerator + bitrateDenominator - 1 ) / bitrateDenominator;
  }
  std::cout << "Aggregate video bitrate: " << aggregateBitrateKbps << " kbps from " << totalVideoBytes
            << " bytes across " << hls.getVideoBitstreamCount() << " streams" << std::endl;
  int aggregateLumaSampleRate = ( ( totalLumaSamples / frameCount ) * frameRate );
  std::cout << "Aggregate luma sample rate: " << aggregateLumaSampleRate << " samples/sec" << std::endl;
  // Table H.15 - Level limits for V-PCC GS and V-PCC GS Still profiles
  const size_t mapCount = vps.getMapCountMinus1( atlasIndex ) + 1;
  const size_t attributeCount = ai.getAttributeCount();
  int attributeDimension = 0;
  for(int a=0; a < ai.getAttributeCount(); a++) {
    attributeDimension = std::max(attributeDimension, ai.getAttributeDimensionMinus1( a ) + 1);
  }
  std::cout << "GS level selection inputs: frameRate=" << frameRate << ", GS/frame=" << maxGSPerFrame
            << ", GS/sec=" << maxGSPerSecond << ", rawPatches/sec=" << maxRawPatchesPerSecond << ", maps=" << mapCount << ", attributes="
            << attributeCount << ", attributeDimension=" << attributeDimension << std::endl;

  for ( size_t levelIndex = 0; levelIndex < levelCount; ++levelIndex ) {
    const uint8_t candidateLevelIdc = GSLevelIdcTable[levelIndex];
    // Table H.13
    const bool maxGSFits = maxGSPerFrame <= GSLevelTable[levelIndex][MaxGSSize];
    const bool maxGSPerSecondFits = maxGSPerSecond <= GSLevelTable[levelIndex][MaxGSPerSec];
    const bool maxRawPatchesPerSecondFits = maxRawPatchesPerSecond <= GSLevelTable[levelIndex][MaxGSRawPatchesPerSec];
    bool h13Fits = maxGSFits && maxGSPerSecondFits && maxRawPatchesPerSecondFits;
    // Table H.14
    const bool maxPictureSizeFits = maxPictureSize <= GSLevelTable[levelIndex][MaxGSPictureSize];
    const bool maxAggregateLumaRateFits = aggregateLumaSampleRate <= GSLevelTable[levelIndex][MaxGSAggregateLumaSr];
    const bool h14PictureLimitsFit = maxPictureSizeFits && maxAggregateLumaRateFits;
    // Table H.15
    const bool mapCountFits = mapCount <= GSLevelTable[levelIndex][LevelMapCountGS];
    const bool attributeCountFits = attributeCount <= GSLevelTable[levelIndex][MaxGSNumAttributeCount];
    const bool attributeDimensionFits = attributeDimension <= GSLevelTable[levelIndex][MaxGSNumAttributeDims];
    bool h15Fits = mapCountFits && attributeCountFits && attributeDimensionFits;

    std::cout << "Candidate levelIdc=" << static_cast<size_t>( candidateLevelIdc ) << "(" << (float)candidateLevelIdc/30.0 << ")" << std::endl
              << " maxGSPerFrame=" << maxGSPerFrame << "<=" << GSLevelTable[levelIndex][MaxGSSize] << " " << ( maxGSFits ? "PASS" : "FAIL" )<< std::endl
              << " maxGSPerSecond=" << maxGSPerSecond << "<=" << GSLevelTable[levelIndex][MaxGSPerSec] << " " << ( maxGSPerSecondFits ? "PASS" : "FAIL" )<< std::endl
              << " maxRawPatchesPerSecond=" << maxRawPatchesPerSecond << "<=" << GSLevelTable[levelIndex][MaxGSRawPatchesPerSec] << " " << ( maxRawPatchesPerSecondFits ? "PASS" : "FAIL" )<< std::endl
              << " maxPictureSize=" << maxPictureSize << "<=" << GSLevelTable[levelIndex][MaxGSPictureSize] << " " << ( maxPictureSizeFits ? "PASS" : "FAIL" )<< std::endl
              << " aggregateLumaSampleRate=" << aggregateLumaSampleRate << "<=" << GSLevelTable[levelIndex][MaxGSAggregateLumaSr] << " " << ( maxAggregateLumaRateFits ? "PASS" : "FAIL" )<< std::endl
              << " mapCount=" << mapCount << "<=" << GSLevelTable[levelIndex][LevelMapCountGS]  << " " << ( mapCountFits ? "PASS" : "FAIL" )<< std::endl
              << " attributeCount=" << attributeCount << "<=" << GSLevelTable[levelIndex][MaxGSNumAttributeCount] << " " << ( attributeCountFits ? "PASS" : "FAIL" )<< std::endl
              << " attributeDimension=" << attributeDimension << "<=" << GSLevelTable[levelIndex][MaxGSNumAttributeDims] << " " << ( attributeDimensionFits ? "PASS" : "FAIL" )<< std::endl
              << std::endl;
    if ( h13Fits && h14PictureLimitsFit && h15Fits ) {
      const int firstTier = autoTier ? 0 : tierFlag;
      const int lastTier = autoTier ? 1 : tierFlag;
      for ( int candidateTier = firstTier; candidateTier <= lastTier; ++candidateTier ) {
        const size_t bitrateLimitIndex =
            candidateTier == 1 ? MaxGSAggregateBitRateTier1 : MaxGSAggregateBitRateTier0;
        const bool bitrateFits = aggregateBitrateKbps <= GSLevelTable[levelIndex][bitrateLimitIndex];
        std::cout << "  tierFlag=" << candidateTier << ", aggregateBitrate=" << aggregateBitrateKbps << "<="
                  << GSLevelTable[levelIndex][bitrateLimitIndex] << " " << ( bitrateFits ? "PASS" : "FAIL" )
                  << std::endl;
        if ( bitrateFits ) {
          tierFlag = candidateTier;
          std::cout << "GS level selection: selected levelIdc=" << static_cast<size_t>( candidateLevelIdc )
                    << ", tierFlag=" << tierFlag << std::endl;
          return candidateLevelIdc;
        }
      }
    }
  }
  std::cout << "GS level selection failed: no supported level satisfies the measured limits; using legacy levelIdc="
            << static_cast<size_t>( fallbackLevelIdc ) << std::endl;
  if ( autoTier ) { tierFlag = 0; }
  return fallbackLevelIdc;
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
  using PCCCodec::aapsCommonByteString;
  using PCCCodec::aapsApplicationByteString;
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
  if ( !hls.getAtlasAdaptationParameterSetList().empty() ) {
    auto &aaps = hls.getAtlasAdaptationParameterSet( ath.getAtlasAdaptationParameterSetId() );
    codec.aapsCommonByteString( highLevelData, aaps );
    codec.aapsApplicationByteString( highLevelData, aaps );
  }
  const auto highLevelDigest = context.computeMD5( highLevelData.data(), highLevelData.size() );

  if ( atgl.getSEI().seiIsPresent( NAL_PREFIX_ESEI, VPCC_REGISTERED ) ) {
    auto *registered = static_cast<SEIVPCCRegistered *>( atgl.getSEI().getSei( NAL_PREFIX_ESEI, VPCC_REGISTERED ) );
    if ( registered->getVpccPayloadType() == GS_CAMERA_MODEL_INFO ) {
      auto *cameraInfo = static_cast<SEIGsCameraModelInfo *>( registered );
      auto &seiData    = cameraInfo->getMD5ByteStrData();
      if ( !seiData.empty() ) {
        const auto digest = context.computeMD5( seiData.data(), seiData.size() );
        logger.traceHLS( "**********GS_CAMERA_MODEL_INFO_ESEI***********\nSEI%02d-%02dMD5 = ", cameraInfo->getPayloadType(),
             cameraInfo->getVpccPayloadType() );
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
  const bool gsExtensionPresent = !hls.getAtlasAdaptationParameterSetList().empty() &&
      hls.getAtlasAdaptationParameterSet( ath.getAtlasAdaptationParameterSetId() ).getVpccGsExtensionFlag();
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
    patch.patchQtOffset_         = rawPatch.getShBitdepthDelta();
    patch.aapsVpccGsExtensionPresentFlag_ = gsExtensionPresent;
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
      size_t( frameIndex ), size_t( atgl.getAtlasFrmOrderCntVal() ), size_t( frameWidth ), size_t( frameHeight ),
      size_t( vps.getAtlasId( 0 ) ), size_t( frameWidth ) * size_t( frameHeight ),
      size_t( vps.getMapCountMinus1( 0 ) ) + 1, size_t( attributeCount ), size_t( attributeDimension ),
      size_t( afti.getNumTilesInAtlasFrameMinus1() ) + 1, size_t( patchCount ) );
  for ( auto value : atlasDigest ) { logger.traceAtlas( "%02x", value ); }
  logger.traceAtlas( ", Atlas B2P MD5 = " );
  for ( auto value : atlasB2PDigest ) { logger.traceAtlas( "%02x", value ); }
  logger.traceAtlas( "\n" );

  logger.traceTiles(
      "AtlasFrameIndex = %zu\nTileID = %zu, AtlasFrameOrderCntVal = %zu, TileType = %d, TileOffsetX = 0, "
      "TileOffsetY = 0, TileWidth = %zu, TileHeight = %zu, Tile MD5 = ",
      size_t( frameIndex ), size_t( ath.getId() ), size_t( atgl.getAtlasFrmOrderCntVal() ), int( ath.getType() ),
      size_t( tileWidth ), size_t( tileHeight ) );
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

bool generateConformancePointCloud( const PCCPointSet3                       &source,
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
  auto &afps = hls.getAtlasFrameParameterSet( ath.getAtlasFrameParameterSetId() );
  auto &asps = hls.getAtlasSequenceParameterSet( afps.getAtlasSequenceParameterSetId() );
  auto &aaps = hls.getAtlasAdaptationParameterSet( ath.getAtlasAdaptationParameterSetId() );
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
      auto group = std::find( deltas.begin(), deltas.end(), delta );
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
  if ( reconstructed.getPointCount() > 0 && !adaptation.inverseAdapt( reconstructed, adaptedPointCloud, adaptationParams ) ) {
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

#ifdef CONFORMANCE_TRACE
void PCCGSConformance::traceConformance( PCCHighLevelSyntax &hls, PCCLogger &logger ) {
  generateConformance( hls, logger );
}

bool PCCGSConformance::traceConformancePointCloud( const PCCPointSet3 &source,
                                                  const std::vector<GSEncoderPatchInformation> &patches,
                                                  PCCHighLevelSyntax &hls,
                                                  PCCGSVideoFrames &videoFrames,
                                                  PCCLogger &logger ) {
  return generateConformancePointCloud( source, patches, hls, videoFrames, logger );
}
#endif
