#include "PCCPointSet.h"

#include <iostream>

using namespace pcc;

static std::vector<uint8_t> originalReorderedChecksum( PCCPointSet3 &source ) {
  PCCPointSet3 reordered;
  if ( source.hasColors() ) { reordered.addColors(); }
  if ( source.hasReflectances() ) { reordered.addReflectances(); }
  if ( source.hasSphericalHarmonics() ) { reordered.addSphericalHarmonics(); }
  if ( source.hasRotations() ) { reordered.addRotations(); }
  if ( source.hasScales() ) { reordered.addScales(); }
  if ( source.hasOpacities() ) { reordered.addOpacities(); }
  source.reorder( reordered, true );
  return reordered.computeChecksum();
}

static bool testChecksum( unsigned attributes, bool colors, bool reflectances, bool empty ) {
  PCCPointSet3 source;
  if ( colors ) { source.addColors(); }
  if ( reflectances ) { source.addReflectances(); }
  if ( attributes & 1 ) { source.addSphericalHarmonics(); }
  if ( attributes & 2 ) { source.addRotations(); }
  if ( attributes & 4 ) { source.addScales(); }
  if ( attributes & 8 ) { source.addOpacities(); }
  if ( !empty ) {
    source.resize( 4 );
    source[0] = PCCPoint3D( 2, 1, 1 );
    source[1] = PCCPoint3D( 1, 1, 1 );
    source[2] = PCCPoint3D( 2, 1, 1 );
    source[3] = PCCPoint3D( 0, 3, 2 );
    for ( size_t i = 0; i < source.getPointCount(); ++i ) {
      if ( colors ) { source.setColor( i, PCCColor3B( 10 + i, 20 + i, 30 + i ) ); }
      if ( reflectances ) { source.setReflectance( i, 100 + i ); }
      if ( attributes & 1 ) { source.setSphericalHarmonic( i, 0, PCCAttribute16bit( 1 + i, 2, 3 ) ); }
      if ( attributes & 2 ) { source.setRotation( i, 0, PCCAttribute16bit( 4 + i, 5, 6 ) ); }
      if ( attributes & 4 ) { source.setScale( i, PCCAttribute16bit( 7 + i, 8, 9 ) ); }
      if ( attributes & 8 ) { source.setOpacity( i, PCCAttribute16bit( 10 + i, 11, 12 ) ); }
    }
  }

  PCCPointSet3 before            = source;
  const auto   originalUnordered = source.computeChecksum( false );
  const auto   expected          = originalReorderedChecksum( source );
  const auto   actual            = source.computeChecksum( true );

  PCCPointSet3 sorted;
  if ( colors ) { sorted.addColors(); }
  if ( reflectances ) { sorted.addReflectances(); }
  if ( !empty ) {
    sorted.addPoint( PCCPoint3D( 0, 3, 2 ) );
    sorted.addPoint( PCCPoint3D( 1, 1, 1 ) );
    sorted.addPoint( PCCPoint3D( 2, 1, 1 ) );
    if ( colors ) {
      sorted.setColor( 0, PCCColor3B( 13, 23, 33 ) );
      sorted.setColor( 1, PCCColor3B( 11, 21, 31 ) );
      sorted.setColor( 2, PCCColor3B( 11, 21, 31 ) );
    } else {
      sorted.addPoint( PCCPoint3D( 2, 1, 1 ) );
    }
  }
  const bool unchanged =
      source.computeChecksum( false ) == originalUnordered && source.getPositions() == before.getPositions() &&
      source.getColors() == before.getColors() && source.getReflectances() == before.getReflectances() &&
      source.getSphericalHarmonics() == before.getSphericalHarmonics() &&
      source.getRotations() == before.getRotations() && source.getScales() == before.getScales() &&
      source.getOpacities() == before.getOpacities() && source.getAttributesCount() == before.getAttributesCount();
  if ( actual != expected || actual != sorted.computeChecksum() || !unchanged ) {
    std::cerr << "Checksum mismatch or input modified: attributes=" << attributes << " colors=" << colors
              << " reflectances=" << reflectances << " empty=" << empty << std::endl;
    return false;
  }
  return true;
}

int main() {
  for ( unsigned attributes = 0; attributes < 16; ++attributes ) {
    for ( unsigned flags = 0; flags < 8; ++flags ) {
      if ( !testChecksum( attributes, flags & 1, flags & 2, flags & 4 ) ) { return 1; }
    }
  }
  return 0;
}
