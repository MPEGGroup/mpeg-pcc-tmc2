#include <sstream>

#define private public
#include "PCCHMLibVideoEncoderImpl.h"
#undef private

#include <iostream>

int main( int argc, char *argv[] ) {
  if ( argc != 2 ) return 1;
#if SEI_ENCODER_CONTROL
  pcc::PCCHMLibVideoEncoderImpl<uint16_t> encoder;
  encoder.m_cTEncTop.setCLLSEIEnabled( true );
  encoder.m_cTEncTop.setCLLSEIMaxContentLightLevel( 123 );
  encoder.m_cTEncTop.setCLLSEIMaxPicAvgLightLevel( 456 );
  encoder.m_cTEncTop.setAmbientViewingEnvironmentSEIEnabled( true );
  encoder.m_cTEncTop.setAmbientViewingEnvironmentSEIIlluminance( 42 );
  encoder.m_cTEncTop.setAmbientViewingEnvironmentSEIAmbientLightX( 42 );
  encoder.m_cTEncTop.setAmbientViewingEnvironmentSEIAmbientLightY( 42 );

  pcc::PCCVideo<uint16_t, 3> input, output;
  input.resize( 1 );
  input.getFrame( 0 ).resize( 64, 64, pcc::PCCCOLORFORMAT::YUV420 );
  pcc::PCCVideoBitstream bitstream( pcc::VIDEO_OCCUPANCY );
  const std::string      args = std::string( "HMEncoder -c " ) + argv[1] +
                                " --InputFile=unused.yuv --InputBitDepth=8 --InputChromaFormat=420"
                                " --OutputBitDepth=10 --OutputBitDepthC=10 --FrameRate=30 --FrameSkip=0"
                                " --SourceWidth=64 --SourceHeight=64 --ConformanceWindowMode=1 --FramesToBeEncoded=1"
                                " --BitstreamFile=unused.bin --ReconFile=unused_rec.yuv --QP=0"
                                " --InternalBitDepth=10 --InternalBitDepthC=10";
  encoder.encode( input, args, bitstream, output, 0, 0 );
  auto &cfg = encoder.m_cTEncTop;
  if ( output.getFrameCount() != 1 || cfg.getCLLSEIEnabled() || cfg.getCLLSEIMaxContentLightLevel() != 0 ||
       cfg.getCLLSEIMaxPicAvgLightLevel() != 0 || cfg.getAmbientViewingEnvironmentSEIEnabled() ||
       cfg.getAmbientViewingEnvironmentSEIIlluminance() != 100000 ||
       cfg.getAmbientViewingEnvironmentSEIAmbientLightX() != 15635 ||
       cfg.getAmbientViewingEnvironmentSEIAmbientLightY() != 16450 ) {
    std::cerr << "HM optional SEI controls were not initialized to their disabled defaults\n";
    return 1;
  }
#endif
  return 0;
}
