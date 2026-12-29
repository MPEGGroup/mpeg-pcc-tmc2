#include "PCCAdaptation.h"

#include <cmath>
#include <iostream>

int main() {
  const int        values[]   = { 0, 2, 3, 4, 9, 10, 11, 15 };
  const float      expected[] = { -2.0f, -1.0f, -0.5f, 0.5f, 5.5f, 6.5f, 7.2f, 10.0f };
  constexpr size_t count      = sizeof( values ) / sizeof( values[0] );

  pcc::PCCPointSet3 input;
  input.addOpacities();
  input.resize( count );
  pcc::PCCPointSetGS output;
  output.addOpacities();
  output.resize( count );
  for ( size_t i = 0; i < count; ++i ) { input.getOpacity( i )[0] = values[i]; }

  pcc::PCCAdaptationParameters params;
  params.opacityBitDepth_                     = 4;
  params.enableOpacityNonUniformQuantization_ = true;
  params.opacityNumRegionsMinus1_             = 2;
  params.computedOpacityMin_                  = -2.0;
  params.computedOpacityMax_                  = 10.0;
  params.opacityTransitionPoints_             = { 3, 10 };
  params.opacityStepSizes_                    = { 0.5f, 1.0f };

  pcc::PCCAdaptation adaptation;
  if ( !adaptation.dequantizeOpacities( input, output, params ) ) {
    std::cerr << "Opacity dequantization failed\n";
    return 1;
  }
  for ( size_t i = 0; i < count; ++i ) {
    if ( std::fabs( output.getOpacity( i ) - expected[i] ) > 1e-5f ) {
      std::cerr << "Incorrect opacity for quantized value " << values[i] << '\n';
      return 1;
    }
  }

  params.opacityNumRegionsMinus1_ = 0;
  if ( !adaptation.dequantizeOpacities( input, output, params ) || std::fabs( output.getOpacity( 0 ) + 2.0f ) > 1e-5f ||
       std::fabs( output.getOpacity( count - 1 ) - 10.0f ) > 1e-5f ) {
    std::cerr << "Uniform opacity dequantization failed\n";
    return 1;
  }
  return 0;
}
