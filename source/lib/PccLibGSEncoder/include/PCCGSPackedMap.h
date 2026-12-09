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
 *  * Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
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

#ifndef PCC_GS_PACKED_MAP_H
#define PCC_GS_PACKED_MAP_H

#include "PCCAttributeInformation.h"
#include "PCCPackedVideoExtension.h"
#include <stdexcept>
#include <vector>

namespace pcc {

enum class CtcPackedMapGroup { geometry, nonSh, sh };

inline CtcPackedMapGroup getCtcPackedRegionGroup( const PackedRegion &region, AttributeInformation &attributes ) {
  if ( region.getRegionTypeId() == V3C_GVD ) { return CtcPackedMapGroup::geometry; }
  if ( region.getRegionTypeId() != V3C_AVD || region.getAttrIndex() >= attributes.getAttributeCount() ) {
    throw std::invalid_argument( "Automatic packed-map groups require valid geometry or attribute regions" );
  }
  return attributes.getAttributeTypeId( region.getAttrIndex() ) == ATTR_SPHERICAL_HARMONICS ? CtcPackedMapGroup::sh
                                                                                            : CtcPackedMapGroup::nonSh;
}

inline CtcPackedMapGroup getCtcPackedMapGroup( size_t                packedMapIndex,
                                               PackingInformation   &packing,
                                               AttributeInformation &attributes ) {
  bool              found = false;
  CtcPackedMapGroup group = CtcPackedMapGroup::nonSh;
  for ( size_t i = 0; i <= packing.getRegionsCountMinus1(); ++i ) {
    const auto &region = packing.getRegion( i );
    if ( region.getPackedMapIndex() != packedMapIndex ) { continue; }
    const auto regionGroup = getCtcPackedRegionGroup( region, attributes );
    if ( found && regionGroup != group ) {
      throw std::invalid_argument( "An automatic packed map contains incompatible component groups" );
    }
    group = regionGroup;
    found = true;
  }
  if ( !found ) { throw std::invalid_argument( "CTC packed map contains no regions" ); }
  return group;
}

inline int32_t getCtcPackedMapQP( size_t                      packedMapIndex,
                                  PackingInformation         &packing,
                                  AttributeInformation       &attributes,
                                  const std::vector<int32_t> &qps ) {
  if ( qps.empty() || qps.size() > 2 ) {
    throw std::invalid_argument( "CTC packed-map groups require one or two packQP values" );
  }
  const auto group = getCtcPackedMapGroup( packedMapIndex, packing, attributes );
  if ( group == CtcPackedMapGroup::geometry ) {
    throw std::invalid_argument( "A geometry packed map requires geometryQP" );
  }
  return qps[group == CtcPackedMapGroup::sh && qps.size() == 2 ? 1 : 0];
}

}  // namespace pcc

#endif
