#include "PCCGSConformance.h"
#include "PCCConformance.h"
#include "PCCV3CParameterSet.h"

#include <limits>
#include <stdexcept>

using namespace pcc;

namespace {
void require( bool condition ) {
  if ( !condition ) { throw std::runtime_error( "GS PTL regression check failed." ); }
}
}  // namespace

int main() {
  require( PCCConformance::maxGsBitrateKbps( { 1000 }, 30 ) == 8 );
  require( PCCConformance::maxGsBitrateKbps( { 1001 }, 30 ) == 9 );
  std::vector<uint64_t> videoBytes( 30, 1000 );
  require( PCCConformance::maxGsBitrateKbps( videoBytes, 30 ) == 240 );
  videoBytes.push_back( 2000 );
  require( PCCConformance::maxGsBitrateKbps( videoBytes, 30 ) == 248 );
  videoBytes.assign( 30, 2000 );
  videoBytes.resize( 60, 1000 );
  require( PCCConformance::maxGsBitrateKbps( videoBytes, 30 ) == 480 );
  require( PCCConformance::maxGsBitrateKbps( {}, 30 ) == 0 );
  require( PCCConformance::maxGsBitrateKbps( { 1000 }, 0 ) == 0 );
  PCCGSLevelMetrics metrics;
  uint8_t           groupIdc = 0;
  ProfileTierLevel  defaultPtl;
  require( defaultPtl.getMaxDecodesIdc() == 15 );

  V3CParameterSet vps;
  vps.allocateAtlas();
  vps.setGeometryVideoPresentFlag( 0, true );
  vps.updateMaxDecodesIdc();
  require( vps.getNumDecodes() == 1 );
  require( vps.getProfileTierLevel().getMaxDecodesIdc() == 0 );
  vps.setMapCountMinus1( 0, 1 );
  vps.setMultipleMapStreamsPresentFlag( 0, true );
  vps.updateMaxDecodesIdc();
  require( vps.getNumDecodes() == 2 );
  require( vps.getProfileTierLevel().getMaxDecodesIdc() == 1 );
  vps.setMapCountMinus1( 0, 0 );
  vps.setMultipleMapStreamsPresentFlag( 0, false );
  vps.setAttributeVideoPresentFlag( 0, true );
  auto &attributeInfo = vps.getAttributeInformation( 0 );
  attributeInfo.setAttributeCount( 4 );
  attributeInfo.allocate();
  attributeInfo.setAttributeDimensionPartitionsMinus1( 0, 0 );
  attributeInfo.setAttributeDimensionPartitionsMinus1( 1, 15 );
  attributeInfo.setAttributeDimensionPartitionsMinus1( 2, 0 );
  attributeInfo.setAttributeDimensionPartitionsMinus1( 3, 1 );
  vps.updateMaxDecodesIdc();
  require( vps.getNumDecodes() == 21 );
  require( vps.getProfileTierLevel().getMaxDecodesIdc() == 8 );
  attributeInfo.setAttributeDimensionPartitionsMinus1( 1, 26 );
  vps.updateMaxDecodesIdc();
  require( vps.getNumDecodes() == 32 );
  require( vps.getProfileTierLevel().getMaxDecodesIdc() == 9 );
  auto &packingInfo = vps.getVpsPackedVideoExtension().getPackingInformation( 0 );
  packingInfo.setPackedMapCountMinus1( 1 );
  vps.updateMaxDecodesIdc();
  require( vps.getNumDecodes() == 34 );
  require( vps.getProfileTierLevel().getMaxDecodesIdc() == 15 );

  require( PCCGSConformance::isSupportedLevelIdc( 30 ) );
  require( !PCCGSConformance::isSupportedLevelIdc( 31 ) );
  require( !PCCGSConformance::isSupportedLevelIdc( 180 ) );

  metrics.maxGSSize               = 262144;
  metrics.maxGSPerSecond          = 983040;
  metrics.maxRawPatchesPerSecond  = 61440;
  metrics.maxPictureSize          = 2097152;
  metrics.aggregateLumaSampleRate = 62914560;
  metrics.aggregateBitrateKbps    = 20000;
  metrics.mapCount                = 1;
  metrics.attributeCount          = 5;
  metrics.maxAttributeDimension   = 48;
  require( PCCGSConformance::levelFits( metrics, 30, false ) );
  metrics.maxGSSize++;
  require( !PCCGSConformance::levelFits( metrics, 30, false ) );
  metrics.maxGSSize--;

  metrics.aggregateBitrateKbps++;
  require( !PCCGSConformance::levelFits( metrics, 30, false ) );
  require( PCCGSConformance::levelFits( metrics, 30, true ) );
  uint8_t selectedLevel = 0;
  bool    selectedTier  = false;
  require( PCCGSConformance::selectLevelIdc( metrics, 2, selectedLevel, selectedTier ) );
  require( selectedLevel == 30 && selectedTier );
  require( !PCCGSConformance::selectLevelIdc( metrics, -1, selectedLevel, selectedTier ) );
  metrics.maxGSSize++;
  require( PCCGSConformance::selectLevelIdc( metrics, 2, selectedLevel, selectedTier ) );
  require( selectedLevel == 33 && selectedTier );
  metrics.maxGSSize = std::numeric_limits<uint64_t>::max();
  require( !PCCGSConformance::selectLevelIdc( metrics, 2, selectedLevel, selectedTier ) );
  require( !PCCGSConformance::deriveProfileCodecGroupIdc( UNKNOWN_CODEC, {}, groupIdc ) );

  std::vector<PCCGSFrameMetrics> frames( 2 );
  frames[0].gsPointCount          = 2;
  frames[0].rawPatchCount         = 1;
  frames[0].maxPictureSize        = 100;
  frames[0].lumaSampleCount       = 300;
  frames[0].videoBytes            = 1000;
  frames[0].mapCount              = 1;
  frames[0].attributeCount        = 2;
  frames[0].maxAttributeDimension = 3;
  frames[1]                       = frames[0];
  frames[1].gsPointCount          = 4;
  frames[1].rawPatchCount         = 2;
  frames[1].maxPictureSize        = 200;
  frames[1].lumaSampleCount       = 500;
  frames[1].videoBytes            = 2000;
  PCCGSLevelMetrics aggregate;
  require( PCCGSConformance::aggregateFrameMetrics( frames, 30, aggregate ) );
  require( aggregate.maxGSSize == 4 );
  require( aggregate.maxGSPerSecond == 6 );
  require( aggregate.maxRawPatchesPerSecond == 3 );
  require( aggregate.maxPictureSize == 200 );
  require( aggregate.aggregateLumaSampleRate == 800 );
  require( aggregate.aggregateBitrateKbps == 24 );
  require( aggregate.mapCount == 1 && aggregate.attributeCount == 2 && aggregate.maxAttributeDimension == 3 );
  frames.resize( 1 );
  require( PCCGSConformance::aggregateFrameMetrics( frames, 30, aggregate ) );
  require( aggregate.maxGSPerSecond == 2 && aggregate.maxRawPatchesPerSecond == 1 );
  require( aggregate.aggregateLumaSampleRate == 300 && aggregate.aggregateBitrateKbps == 8 );
  frames.resize( 30, frames[0] );
  require( PCCGSConformance::aggregateFrameMetrics( frames, 30, aggregate ) );
  require( aggregate.maxGSPerSecond == 60 && aggregate.maxRawPatchesPerSecond == 30 );
  require( aggregate.aggregateLumaSampleRate == 9000 && aggregate.aggregateBitrateKbps == 240 );
  frames.push_back( frames[0] );
  require( !PCCGSConformance::aggregateFrameMetrics( frames, 30, aggregate ) );
  require( !PCCGSConformance::aggregateFrameMetrics( {}, 30, aggregate ) );

#ifdef USE_HMLIB_VIDEO_CODEC
  require( PCCGSConformance::deriveProfileCodecGroupIdc( HMLIB, { "main" }, groupIdc ) );
  require( groupIdc == 4 );
  require( PCCGSConformance::deriveProfileCodecGroupIdc( HMLIB, { "main10" }, groupIdc ) );
  require( groupIdc == CODEC_GROUP_HEVC_MAIN10 );
  require( !PCCGSConformance::deriveProfileCodecGroupIdc( HMLIB, { "main", "main10" }, groupIdc ) );
  require( !PCCGSConformance::deriveProfileCodecGroupIdc( HMLIB, { "main-SCC" }, groupIdc ) );
#endif
#ifdef USE_JMLIB_VIDEO_CODEC
  require( PCCGSConformance::deriveProfileCodecGroupIdc( JMLIB, { "100" }, groupIdc ) );
  require( groupIdc == CODEC_GROUP_AVC_PROGRESSIVE_HIGH );
  require( !PCCGSConformance::deriveProfileCodecGroupIdc( JMLIB, { "244" }, groupIdc ) );
#endif
#ifdef USE_VTMLIB_VIDEO_CODEC
  require( !PCCGSConformance::deriveProfileCodecGroupIdc( VTMLIB, {}, groupIdc ) );
  require( PCCGSConformance::deriveProfileCodecGroupIdc( VTMLIB, { "auto" }, groupIdc ) );
  require( groupIdc == CODEC_GROUP_VVC_MAIN10 );
#endif
#ifdef USE_FFMPEG_VIDEO_CODEC
  require( PCCGSConformance::deriveProfileCodecGroupIdc( FFMPEG, {}, groupIdc ) );
  require( groupIdc == CODEC_GROUP_HEVC_MAIN10 );
#endif
  return 0;
}
