#ifndef PCC_GS_CONFORMANCE_H
#define PCC_GS_CONFORMANCE_H

#include "PCCCommon.h"
#include <cstdint>
#include <string>
#include <vector>

namespace pcc {

class PCCConformanceParameters;
class PCCHighLevelSyntax;
class PCCPointSet3;
class PCCLogger;
struct PCCGSVideoFrames;
struct GSEncoderPatchInformation;

struct PCCGSFrameMetrics {
  uint64_t gsPointCount{};
  uint64_t rawPatchCount{};
  uint64_t maxPictureSize{};
  uint64_t lumaSampleCount{};
  uint64_t videoBytes{};
  uint64_t mapCount{};
  uint64_t attributeCount{};
  uint64_t maxAttributeDimension{};
};

struct PCCGSLevelMetrics {
  uint64_t maxGSSize{};
  uint64_t maxGSPerSecond{};
  uint64_t maxRawPatchesPerSecond{};
  uint64_t maxPictureSize{};
  uint64_t aggregateLumaSampleRate{};
  uint64_t aggregateBitrateKbps{};
  uint64_t mapCount{};
  uint64_t attributeCount{};
  uint64_t maxAttributeDimension{};
};

class PCCGSConformance {
 public:
  void        check( const PCCConformanceParameters &params );
  static bool deriveProfileCodecGroupIdc( PCCCodecId                      codecId,
                                          const std::vector<std::string> &profiles,
                                          uint8_t                        &profileCodecGroupIdc );
  static bool aggregateFrameMetrics( const std::vector<PCCGSFrameMetrics> &frames,
                                     uint64_t                              frameRate,
                                     PCCGSLevelMetrics                    &metrics );
  static bool isSupportedLevelIdc( uint8_t levelIdc );
  static bool levelFits( const PCCGSLevelMetrics &metrics, uint8_t levelIdc, bool tierFlag );
  static bool selectLevelIdc( const PCCGSLevelMetrics &metrics,
                              int                      requestedTierFlag,
                              uint8_t                 &levelIdc,
                              bool                    &tierFlag );
  // Attaches a decoded atlas information hash SEI (hashType 0: MD5, 1: CRC, 2: checksum) to the last tile layer
  // of the most recently added atlas frame.
  static bool addDecodedAtlasInformationHashSei( PCCHighLevelSyntax &hls, uint8_t hashType );
#ifdef CONFORMANCE_TRACE
  static void traceConformance( PCCHighLevelSyntax &hls, PCCLogger &logger );
  static bool traceConformancePointCloud( const PCCPointSet3                           &source,
                                          const std::vector<GSEncoderPatchInformation> &patches,
                                          PCCHighLevelSyntax                           &hls,
                                          PCCGSVideoFrames                             &videoFrames,
                                          PCCLogger                                    &logger );
#endif
};

}  // namespace pcc

#endif