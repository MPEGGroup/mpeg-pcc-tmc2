/* The copyright in this software is being made available under the BSD
 * License, included below. This software may be subject to other third party
 * and contributor rights, including patent rights, and no such rights are
 * granted under this license.
 *
 * Copyright (c) 2026, ISO/IEC
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 *  * Redistributions of source code must retain the above copyright notice,
 *    this list of conditions and the following disclaimer.
 *  * Redistributions in binary form must reproduce the above copyright notice,
 *    this list of conditions and the following disclaimer in the documentation
 *    and/or other materials provided with the distribution.
 *  * Neither the name of the ISO/IEC nor the names of its contributors may
 *    be used to endorse or promote products derived from this software without
 *    specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS
 * BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF
 * THE POSSIBILITY OF SUCH DAMAGE.
 */

#ifndef PCC_GS_VIDEO_ENCODER_H
#define PCC_GS_VIDEO_ENCODER_H

#include "PCCCommon.h"
#include "PCCHighLevelSyntax.h"
#include "PCCVideo.h"
#include "PCCGSEncoderParameters.h"
#include "PCCGSMapGenerator.h"

namespace pcc {

/**
 * @brief Encoder class for video compression
 *
 * This class handles the encoding of geometry and attribute maps
 * into compressed video bitstreams.
 */
class PCCGSVideoEncoder {
 public:
  PCCGSVideoEncoder()  = default;
  ~PCCGSVideoEncoder() = default;

  /**
   * @brief Encode all video frames
   * @param frames Video frames to encode (geometry, attributes, packed)
   * @param hls High-level syntax for bitstream creation
   * @param params Encoder parameters
   */
  void encode( PCCGSVideoFrames             &frames,
               PCCHighLevelSyntax           &hls,
               const PCCGSEncoderParameters &params,
               PCCLogger                    &logger );

 private:
  /**
   * @brief Encode a single video
   */
  void encodeVideo( PCCVideo<uint16_t, 3>        &videoFrames,
                    PCCVideoType                  videoType,
                    PCCHighLevelSyntax           &hls,
                    const PCCGSEncoderParameters &params,
                    PCCVideo<uint16_t, 3>        &reconstructedVideo,
                    int32_t                       videoQP,
                    uint8_t                       bitDepth,
                    const std::string            &encoderConfig );
  /**
   * @brief Get video type for an attribute type
   */
  PCCVideoType getVideoTypeByAttributeType( AttributeTypeId attributeType, size_t partitionIdx );
  int32_t      getVideoQPByAttributeType( AttributeTypeId attributeType, const PCCGSEncoderParameters &params );
  int32_t      getPackedVideoQP( size_t packedMapIndex, const PCCGSEncoderParameters &params );
};

}  // namespace pcc

#endif  // PCC_GS_VIDEO_ENCODER_H
