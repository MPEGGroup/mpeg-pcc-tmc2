#ifndef PCC_GS_CONFORMANCE_H
#define PCC_GS_CONFORMANCE_H

#include "PCCCommon.h"
#include <vector>

namespace pcc {

class PCCConformanceParameters;
class PCCHighLevelSyntax;
class PCCPointSet3;
class PCCLogger;
struct PCCGSVideoFrames;
struct GSEncoderPatchInformation;

class PCCGSConformance {
 public:
  void check( const PCCConformanceParameters &params );
  static uint8_t closestLevelIdc( size_t requestedLevelIdc );
  static uint8_t determineLevelIdc( PCCHighLevelSyntax &hls,
                                    PCCGSVideoFrames &videoFrames,
                                    size_t frameRate,
                                    int &tierFlag );
#ifdef CONFORMANCE_TRACE
  static void traceConformance( PCCHighLevelSyntax &hls, PCCLogger &logger );
  static bool traceConformancePointCloud( const PCCPointSet3 &source,
                                         const std::vector<GSEncoderPatchInformation> &patches,
                                         PCCHighLevelSyntax &hls,
                                         PCCGSVideoFrames &videoFrames,
                                         PCCLogger &logger );
#endif
};

}  // namespace pcc

#endif