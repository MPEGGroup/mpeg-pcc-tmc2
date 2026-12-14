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

#include "PCCGSVideoEncoder.h"
#include "PCCGSEncoderConstant.h"
#include "PCCGSPackedMap.h"
#include "PCCVideoBitstream.h"
#include "PCCVirtualVideoEncoder.h"
#include <iostream>

using namespace pcc;

namespace {
constexpr size_t ATLAS_INDEX = 0;

#ifdef CONFORMANCE_TRACE
void tracePictureVideo( PCCLogger &logger, PCCVideo<uint16_t, 3> &video ) {
  size_t frameIndex = 0;
  for ( auto &image : video ) {
    logger.tracePicture( " IdxOutOrderCntVal = %zu, ", frameIndex++ );
    logger.tracePicture( " MD5checksumChan0 = %s, ", image.computeMD5( 0 ).c_str() );
    logger.tracePicture( " MD5checksumChan1 = %s, ", image.computeMD5( 1 ).c_str() );
    logger.tracePicture( " MD5checksumChan2 = %s \n", image.computeMD5( 2 ).c_str() );
  }
  logger.tracePicture( "Width = %zu, Height = %zu \n", video.getWidth(), video.getHeight() );
}
#endif
}  // namespace

void PCCGSVideoEncoder::encode( PCCGSVideoFrames             &frames,
                                PCCHighLevelSyntax           &hls,
                                const PCCGSEncoderParameters &params,
                                PCCLogger                    &logger ) {
  auto vps = hls.getVpsList().front();

  const uint8_t geometryBitDepth  = static_cast<uint8_t>( params.geometryBitDepth2D_ );
  const uint8_t attributeBitDepth = static_cast<uint8_t>( params.attributeBitDepth2D_ );
  const uint8_t packedBitDepth =
      static_cast<uint8_t>( params.geometryBitDepth2D_ > params.attributeBitDepth2D_ ? params.geometryBitDepth2D_
                                                                                     : params.attributeBitDepth2D_ );

  if ( vps.getGeometryVideoPresentFlag( ATLAS_INDEX ) ) {
    encodeVideo( frames.geometry, PCCVideoType::VIDEO_GEOMETRY, hls, params,
           frames.geometryReconstructed, params.geometryQP_, geometryBitDepth,
           params.geometryVideoEncoderConfig_ );
  }

  if ( vps.getAttributeVideoPresentFlag( ATLAS_INDEX ) ) {
    auto  &ai             = vps.getAttributeInformation( ATLAS_INDEX );
    size_t attributeCount = ai.getAttributeCount();
    frames.attributesReconstructed.resize( attributeCount );
    for ( size_t attributeIdx = 0; attributeIdx < attributeCount; ++attributeIdx ) {
      frames.attributesReconstructed[attributeIdx].resize( ai.getAttributeDimensionPartitionsMinus1( attributeIdx ) + 1 );
    }

    for ( size_t attributeIdx = 0; attributeIdx < attributeCount; attributeIdx++ ) {
      auto   attributeType  = ai.getAttributeTypeId( attributeIdx );
      size_t partitionCount = ai.getAttributeDimensionPartitionsMinus1( attributeIdx );

      for ( size_t partitionIdx = 0; partitionIdx <= partitionCount; partitionIdx++ ) {
        PCCVideoType videoType = getVideoTypeByAttributeType( attributeType, partitionIdx );
  encodeVideo( frames.attributes[attributeIdx][partitionIdx], videoType, hls, params,
               frames.attributesReconstructed[attributeIdx][partitionIdx],
                     getVideoQPByAttributeType( attributeType, params ), attributeBitDepth,
               params.attributeVideoEncoderConfig_ );
      }
    }
  }

  if ( vps.getVpsPackedVideoExtension().getPackedVideoPresentFlag( ATLAS_INDEX ) ) {
    auto &pin       = vps.getVpsPackedVideoExtension().getPackingInformation( ATLAS_INDEX );
    auto  mapsCount = pin.getPackedMapCountMinus1() + 1;
    frames.packedReconstructed.resize( mapsCount );

    for ( size_t packedMapIndex = 0; packedMapIndex < mapsCount; packedMapIndex++ ) {
      bool geometryMap = false;
      if ( params.automaticPackedMaps_ && params.packGeometry_ ) {
        for ( size_t i = 0; i <= pin.getRegionsCountMinus1(); ++i ) {
          const auto &region = pin.getRegion( i );
          if ( region.getPackedMapIndex() == packedMapIndex && region.getRegionTypeId() == V3C_GVD ) {
            geometryMap = true;
          }
        }
        if ( geometryMap ) {
          for ( size_t i = 0; i <= pin.getRegionsCountMinus1(); ++i ) {
            const auto &region = pin.getRegion( i );
            if ( region.getPackedMapIndex() == packedMapIndex && region.getRegionTypeId() != V3C_GVD ) {
              throw std::invalid_argument( "Automatic geometry maps cannot contain attribute regions" );
            }
          }
        }
      }
      const auto qp = geometryMap ? params.geometryQP_
                      : params.automaticPackedMapsCtcQpGroups_
                          ? getCtcPackedMapQP( packedMapIndex, pin, vps.getAttributeInformation( ATLAS_INDEX ),
                                               params.packQP_ )
                          : getPackedVideoQP( packedMapIndex, params );
      if ( params.automaticPackedMaps_ ) {
        std::cout << "automatic packed map " << packedMapIndex
                  << ": QP=" << qp << std::endl;
      }
      encodeVideo( frames.packed[packedMapIndex],
                   static_cast<PCCVideoType>( PCCVideoType::VIDEO_PACKED + packedMapIndex ), hls, params,
                   frames.packedReconstructed[packedMapIndex], qp,
                   geometryMap ? geometryBitDepth : packedBitDepth,
                   geometryMap ? params.geometryVideoEncoderConfig_ : params.packedVideoEncoderConfig_ );
    }

  }

#ifdef CONFORMANCE_TRACE
  if ( vps.getVpsPackedVideoExtension().getPackedVideoPresentFlag( ATLAS_INDEX ) ) {
    for ( auto &video : frames.packedReconstructed ) { tracePictureVideo( logger, video ); }
  }

  if ( vps.getGeometryVideoPresentFlag( ATLAS_INDEX ) ) {
    logger.tracePicture( "Geometry\nMapIdx = 0, AuxiliaryVideoFlag = 0\n" );
    tracePictureVideo( logger, frames.geometryReconstructed );
  }

  if ( vps.getAttributeVideoPresentFlag( ATLAS_INDEX ) ) {
    auto &ai = vps.getAttributeInformation( ATLAS_INDEX );
    for ( size_t attributeIdx = 0; attributeIdx < ai.getAttributeCount(); ++attributeIdx ) {
      const size_t partitionCount = ai.getAttributeDimensionPartitionsMinus1( attributeIdx );
      for ( size_t partitionIdx = 0; partitionIdx <= partitionCount; ++partitionIdx ) {
        logger.tracePicture( "Attribute\n" );
        logger.tracePicture( "AttrIdx = %zu, AttrPartIdx = %zu, AttrTypeID = %d, MapIdx = 0, AuxiliaryVideoFlag = 0\n",
                             attributeIdx, partitionIdx, ai.getAttributeTypeId( attributeIdx ) );
        tracePictureVideo( logger, frames.attributesReconstructed[attributeIdx][partitionIdx] );
      }
    }
  }
#endif
}

void PCCGSVideoEncoder::encodeVideo( PCCVideo<uint16_t, 3>        &videoFrames,
                                     PCCVideoType                  videoType,
                                     PCCHighLevelSyntax           &hls,
                                     const PCCGSEncoderParameters &params,
                                     PCCVideo<uint16_t, 3>        &reconstructedVideo,
                                     const int32_t                 videoQP,
                                     const uint8_t                 bitDepth,
                                     const std::string            &encoderConfig ) {
  PCCVideoBitstream &bitstream = hls.createVideoBitstream( videoType );
  if ( bitDepth != 8 && bitDepth != 10 ) {
    std::cerr << "Error: unsupported GS video bit depth " << int( bitDepth ) << " (expected 8 or 10)." << std::endl;
    exit( -1 );
  }
  const int nbyte = bitDepth == 8 ? 1 : 2;
  // Check if encoder config file exists
  FILE *file = fopen( encoderConfig.c_str(), "r" );
  if ( !file ) {
    std::cerr << "Error: encoder config file " << encoderConfig << " does not exist." << std::endl;
    exit( -1 );
  } else {
    fclose( file );
  }

  int width  = videoFrames.getWidth();
  int height = videoFrames.getHeight();

  const std::string type         = bitstream.getExtension();
  const std::string baseFileName = params.debugPath_ + "/" + params.frameNameBase_ + "_" + type;
  const std::string binFileName  = baseFileName + ".bin";
  const char       *bitdepth     = bitDepth == 8 ? "8" : "10";

  const std::string srcYuvFileName = addVideoFormat( baseFileName, width, height, true, true, bitdepth );
  const std::string recYuvFileName = addVideoFormat( baseFileName + "_rec", width, height, true, true, bitdepth );

  if ( params.keepIntermediateFiles_ ) { videoFrames.write( srcYuvFileName, nbyte ); }

  // Encode video
  PCCVideoEncoderParameters encParams;
  encParams.encoderPath_                 = "";
  encParams.srcYuvFileName_              = srcYuvFileName;
  encParams.binFileName_                 = binFileName;
  encParams.recYuvFileName_              = recYuvFileName;
  encParams.encoderConfig_               = encoderConfig;
  encParams.qp_                          = videoQP;
  encParams.inputBitDepth_               = bitDepth;
  encParams.internalBitDepth_            = bitDepth;
  encParams.outputBitDepth_              = bitDepth;
  if ( params.automaticPackedMaps_ && videoType >= VIDEO_PACKED &&
       videoType < VIDEO_PACKED + MAX_NUM_ATTR_PARTITIONS ) {
    encParams.maxCodedWidth_  = static_cast<size_t>( params.maxPackedMapWidth_ );
    encParams.maxCodedHeight_ = static_cast<size_t>( params.maxPackedMapHeight_ );
  }
  encParams.use444CodecIo_               = false;
  encParams.usePccMotionEstimation_      = false;
  encParams.blockToPatchFile_            = "";
  encParams.occupancyMapFile_            = "";
  encParams.patchInfoFile_               = "";
  encParams.cuTransquantBypassFlagForce_ = false;
  encParams.transquantBypassEnable_      = false;
  encParams.inputColourSpaceConvert_     = false;
  encParams.usePccRDO_                   = false;
  encParams.shvcLayerIndex_              = 0;
  encParams.shvcRateX_                   = 0;
  encParams.shvcRateY_                   = 0;

  printf( "Encode: video size = %zu x %zu num frames = %zu \n", videoFrames.getWidth(), videoFrames.getHeight(),
          videoFrames.getFrameCount() );
  fflush( stdout );

  PCCVideo<uint16_t, 3> videoRec;
  auto                  encoder = PCCVirtualVideoEncoder<uint16_t>::create( params.videoCodecId_ );
  encoder->encode( videoFrames, encParams, bitstream, videoRec );
  reconstructedVideo = videoRec;
  if ( params.keepIntermediateFiles_ ) { bitstream.write( binFileName ); }
  bitstream.byteStreamToSampleStream();
  if ( params.keepIntermediateFiles_ ) { videoRec.write( recYuvFileName, nbyte ); }
}

PCCVideoType PCCGSVideoEncoder::getVideoTypeByAttributeType( AttributeTypeId attributeType, size_t partitionIdx ) {
  PCCVideoType videoType = PCCVideoType::VIDEO_ATTRIBUTE;
  switch ( attributeType ) {
    case ATTR_TRANSPARENCY: videoType = PCCVideoType::VIDEO_OPACITY_T0; break;
    case ATTR_SPHERICAL_HARMONICS: videoType = PCCVideoType::VIDEO_SPHERICAL_HARMONIC_T0; break;
    case ATTR_SCALE: videoType = PCCVideoType::VIDEO_SCALE_T0; break;
    case ATTR_ROTATION: videoType = PCCVideoType::VIDEO_ROTATION_T0; break;
    default: break;
  }
  return static_cast<PCCVideoType>( static_cast<int>( videoType ) + static_cast<int>( partitionIdx * 64 ) );
}

int32_t PCCGSVideoEncoder::getVideoQPByAttributeType( AttributeTypeId               attributeType,
                                                      const PCCGSEncoderParameters &params ) {
  switch ( attributeType ) {
    case ATTR_TRANSPARENCY: return params.attributeOpacityQP_;
    case ATTR_SPHERICAL_HARMONICS: return params.attributeColorQP_;
    case ATTR_SCALE: return params.attributeScaleQP_;
    case ATTR_ROTATION: return params.attributeRotationQP_;
    default: break;
  }
  std::cerr << "Error: invalid attribute type." << std::endl;
  exit( -1 );
}

int32_t PCCGSVideoEncoder::getPackedVideoQP( size_t packedMapIndex, const PCCGSEncoderParameters &params ) {
  if ( params.packQP_.empty() ) {
    std::cerr << "Error: packed video requires at least one packQP value." << std::endl;
    exit( -1 );
  }
  if ( params.packQP_.size() == 1 ) {
    return params.packQP_[0];
  } else if ( params.automaticPackedMaps_ ) {
    return params.packQP_[std::min( packedMapIndex, params.packQP_.size() - 1 )];
  } else {
    assert( packedMapIndex < params.packQP_.size() );
    return params.packQP_[packedMapIndex];
  }
}
