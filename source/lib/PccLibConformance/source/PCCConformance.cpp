/* The copyright in this software is being made available under the BSD
 * License, included below. This software may be subject to other third party
 * and contributor rights, including patent rights, and no such rights are
 * granted under this license.
 *
 * Copyright (c) 2010-2017, ITU/ISO/IEC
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
 *  * Neither the name of the ITU/ISO/IEC nor the names of its contributors may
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
#include "PCCConformance.h"
#include "PCCConfigurationFileParser.h"
#include "PCCConformanceParameters.h"
#include <cmath>
#include <limits>

using namespace std;
using namespace pcc;

namespace {
uint64_t maxOneSecondRate( const std::vector<uint64_t> &frameValues, uint64_t frameRate ) {
  if ( frameValues.empty() || frameRate == 0 ) { return 0; }
  const auto addSaturated = []( uint64_t lhs, uint64_t rhs ) {
    return rhs > std::numeric_limits<uint64_t>::max() - lhs ? std::numeric_limits<uint64_t>::max() : lhs + rhs;
  };
  const size_t windowSize = static_cast<size_t>( std::min<uint64_t>( frameRate, frameValues.size() ) );
  uint64_t     windowSum  = 0;
  for ( size_t idx = 0; idx < windowSize; ++idx ) { windowSum = addSaturated( windowSum, frameValues[idx] ); }

  uint64_t maxRate = windowSum;
  for ( size_t idx = windowSize; idx < frameValues.size(); ++idx ) {
    windowSum -= frameValues[idx - windowSize];
    windowSum = addSaturated( windowSum, frameValues[idx] );
    maxRate   = std::max( maxRate, windowSum );
  }
  return maxRate;
}
}  // namespace

PCCConformance::PCCConformance() :
    logFilesCount_( 0 ), logFilesMatchCount_( 0 ), logFileTestsMatch_( true ), levelLimitTestsMatch_( true ) {}
PCCConformance::~PCCConformance() {}

uint64_t PCCConformance::maxGsBitrateKbps( const std::vector<uint64_t> &frameVideoBytes, uint64_t frameRate ) {
  const uint64_t bytes = maxOneSecondRate( frameVideoBytes, frameRate );
  return bytes / 125 + ( bytes % 125 != 0 );
}

void PCCConformance::check( const PCCConformanceParameters &params,
                            uint8_t                         profileReconstructionIdc,
                            uint64_t                        gsAggregateBitrateKbps,
                            bool                            gsBitrateAvailable,
                            bool                            gsTierFlag ) {
  PCCErrorMessage errMsg;
  double          aR = 1. / (double)params.fps_;
  KeyValMaps      key_val_decA, key_val_decB;
  KeyValMaps      gsAtlasLevelData;
  logFilesCount_               = 0;
  logFilesMatchCount_          = 0;
  size_t levelLimitTestsPassed = 0;
  cout << "\n MPEG PCC Conformance v" << TMC2_VERSION_MAJOR << "." << TMC2_VERSION_MINOR << endl;

  std::string fileDecA = params.path_ + "enc_bitstream_md5.txt";
  std::string fileDecB = params.path_ + "dec_bitstream_md5.txt";
  cout << "\n ^^^^^^Checking Bitstream MD5^^^^^^ \n";
  logFileTestsMatch_ = true;
  if ( !compareLogFiles( fileDecA, fileDecB, bitStrMD5Keys, key_val_decA, key_val_decB ) ) {
    std::string tmp = fileDecA + " with " + fileDecB;
    errMsg.warn( "\n ******* Please Check ******* \n", tmp );
  }
  cout << "^^^^^^ BitStream MD5 : " << ( logFileTestsMatch_ ? "MATCH" : "DIFF" ) << std::endl;

  fileDecA = params.path_ + "enc_hls_md5.txt";
  fileDecB = params.path_ + "dec_hls_md5.txt";
  key_val_decA.clear();
  key_val_decB.clear();

  cout << "\n ^^^^^^Checking High Level Syntax MD5^^^^^^ \n";
  logFileTestsMatch_ = true;
  if ( !compareLogFiles( fileDecA, fileDecB, hlsKeys, key_val_decA, key_val_decB ) ) {
    std::string tmp = fileDecA + " with " + fileDecB;
    errMsg.warn( "\n ******* Please Check ******* \n", tmp );
  }
  cout << "^^^^^^ High Level Syntax MD5 : " << ( logFileTestsMatch_ ? "MATCH" : "DIFF" ) << std::endl;

  fileDecA = params.path_ + "enc_atlas_log.txt";
  fileDecB = params.path_ + "dec_atlas_log.txt";
  key_val_decA.clear();
  key_val_decB.clear();
  cout << "\n ^^^^^^ Atlas Log Files Check ^^^^^^ \n";
  logFileTestsMatch_ = true;
  if ( !compareLogFiles( fileDecA, fileDecB, atlasKeys, key_val_decA, key_val_decB ) ) {
    std::string tmp = fileDecA + " with " + fileDecB;
    errMsg.warn( "\n ******* Please Check ******* \n", tmp );
  }
  if ( profileReconstructionIdc == 3 ) { gsAtlasLevelData = key_val_decB; }
  cout << "^^^^^^ Atlas Log Files " << ( logFileTestsMatch_ ? "MATCH" : "DIFF" ) << std::endl;

  cout << "\n ^^^^^^ Atlas Level Limits Test  ^^^^^^ \n";
  levelLimitTestsMatch_ = true;
  if ( profileReconstructionIdc == 3 )
    checkGsLevelLimits( params.levelIdc_, aR, key_val_decB, true );
  else
    checkLevelLimits( params.levelIdc_, aR, key_val_decB, true );
  if ( levelLimitTestsMatch_ ) { levelLimitTestsPassed++; }
  cout << "^^^^^^ Atlas Level Limits: " << ( levelLimitTestsMatch_ ? "MATCH" : "DIFF" ) << std::endl;

  key_val_decA.clear();
  key_val_decB.clear();
  cout << "\n ^^^^^^ Tile Log Files Check ^^^^^^\n";
  logFileTestsMatch_ = true;
  fileDecA           = params.path_ + "enc_tile_log.txt";
  fileDecB           = params.path_ + "dec_tile_log.txt";
  if ( !compareLogFiles( fileDecA, fileDecB, tileKeys, key_val_decA, key_val_decB ) ) {
    std::string tmp = fileDecA + " with " + fileDecB;
    errMsg.warn( "\n ******* Please Check ******* \n", tmp );
  }
  cout << "^^^^^^ Tile Logs: " << ( logFileTestsMatch_ ? "MATCH" : "DIFF" ) << std::endl;

  key_val_decA.clear();
  key_val_decB.clear();
  cout << "\n ^^^^^^ Point Cloud Frame Log Files Check ^^^^^^ \n";
  logFileTestsMatch_ = true;
  fileDecA           = params.path_ + "enc_pcframe_log.txt";
  fileDecB           = params.path_ + "dec_pcframe_log.txt";
  logFileTestsMatch_ = true;
  if ( !compareLogFiles( fileDecA, fileDecB, pcframeKeys, key_val_decA, key_val_decB ) ) {
    std::string tmp = fileDecA + " with " + fileDecB;
    errMsg.warn( "\n ******* Please Check  ******* \n", tmp );
  }
  cout << "^^^^^^ Point Cloud Frame Log Files : " << ( logFileTestsMatch_ ? "MATCH" : "DIFF" ) << std::endl;

  cout << "\n ^^^^^^ Point Cloud Frame Level Limits Test  ^^^^^^\n";
  levelLimitTestsMatch_ = true;
  if ( profileReconstructionIdc == 3 )
    checkGsLevelLimits( params.levelIdc_, aR, key_val_decB, false );
  else
    checkLevelLimits( params.levelIdc_, aR, key_val_decB, false );
  if ( levelLimitTestsMatch_ ) { levelLimitTestsPassed++; }
  cout << "^^^^^^ Point Cloud Frame Level Limits: " << ( levelLimitTestsMatch_ ? "MATCH" : "DIFF" ) << std::endl;

  key_val_decA.clear();
  key_val_decB.clear();
  logFileTestsMatch_ = true;
  cout << "\n ^^^^^^ Post Reconstruction Point Cloud Frame Log Files Check ^^^^^^ \n";
  fileDecA = params.path_ + "enc_rec_pcframe_log.txt";
  fileDecB = params.path_ + "dec_rec_pcframe_log.txt";
  if ( !compareLogFiles( fileDecA, fileDecB, recPcframeKeys, key_val_decA, key_val_decB ) ) {
    std::string tmp = fileDecA + " with " + fileDecB;
    errMsg.warn( "\n ******* Please Check ******* \n", tmp );
  }
  cout << "^^^^^^ Post Reconstruction Point Cloud Frame Log Files: " << ( logFileTestsMatch_ ? "MATCH" : "DIFF" )
       << std::endl;

  if ( profileReconstructionIdc == 3 ) {
    key_val_decA.clear();
    key_val_decB.clear();
    logFileTestsMatch_ = true;
    cout << "\n ^^^^^^ Post Adaptation Point Cloud Frame Log Files Check ^^^^^^ \n";
    fileDecA = params.path_ + "enc_adapt_pcframe_log.txt";
    fileDecB = params.path_ + "dec_adapt_pcframe_log.txt";
    if ( !compareLogFiles( fileDecA, fileDecB, recPcframeKeys, key_val_decA, key_val_decB ) ) {
      std::string tmp = fileDecA + " with " + fileDecB;
      errMsg.warn( "\n ******* Please Check ******* \n", tmp );
    }
    cout << "^^^^^^ Post Adaptation Point Cloud Frame Log Files: " << ( logFileTestsMatch_ ? "MATCH" : "DIFF" )
         << std::endl;
  }

  key_val_decA.clear();
  key_val_decB.clear();
  logFileTestsMatch_ = true;
  cout << "\n ^^^^^^ Picture Log Files Check ^^^^^^";
  fileDecA = params.path_ + "enc_picture_log.txt";
  fileDecB = params.path_ + "dec_picture_log.txt";
  if ( !compareLogFiles( fileDecA, fileDecB, pictureKeys, key_val_decA, key_val_decB ) ) {
    std::string tmp = fileDecA + " with " + fileDecB;
    errMsg.warn( "\n ******* Please Check ******* \n", tmp );
  }
  cout << "^^^^^^  Picture Log Files: " << ( logFileTestsMatch_ ? "MATCH" : "DIFF" ) << std::endl;

  size_t levelLimitTestsTotal = 2;
  if ( profileReconstructionIdc == 3 ) {
    cout << "\n ^^^^^^ Picture Level Limits Test (GS H.13/H.14) ^^^^^^\n";
    levelLimitTestsMatch_ = true;
    checkGsPictureLevelLimits( params.levelIdc_, aR, gsAtlasLevelData, key_val_decB, gsAggregateBitrateKbps,
                               gsBitrateAvailable, gsTierFlag );
    if ( levelLimitTestsMatch_ ) { levelLimitTestsPassed++; }
    cout << "^^^^^^ Picture Level Limits: " << ( levelLimitTestsMatch_ ? "MATCH" : "DIFF" ) << std::endl;
    levelLimitTestsTotal++;
  }

  cout << "\n File Check Tests (matched / total): " << logFilesMatchCount_ << " / " << logFilesCount_ << std::endl;
  cout << "\n Level Limits Tests ( passed / total): " << levelLimitTestsPassed << " / " << levelLimitTestsTotal
       << std::endl;
}

bool PCCConformance::compareLogFiles( std::string                    &fNameEnc,
                                      std::string                    &fNameDec,
                                      const std::vector<std::string> &keyList,
                                      KeyValMaps                     &key_val_enc,
                                      KeyValMaps                     &key_val_dec ) {
  PCCConfigurationFileParser cfr( keyList );
  if ( !cfr.parseFile( fNameEnc, key_val_enc ) ) {
    cout << " Encoder File " << fNameEnc << " not exist \n";
    logFileTestsMatch_ = false;
    logFilesCount_++;
    return false;
  }
  if ( !cfr.parseFile( fNameDec, key_val_dec ) ) {
    cout << " Decoder File " << fNameDec << " not exist \n";
    logFileTestsMatch_ = false;
    logFilesCount_++;
    return false;
  }
  if ( key_val_enc.size() != key_val_dec.size() ) {
    cout << " Encoder File Has " << key_val_enc.size() << " Lines \n";
    cout << " Decoder File Has " << key_val_dec.size() << " Lines \n";
    logFileTestsMatch_ = false;
    logFilesCount_++;
    return false;
  }
  size_t index = 0;
  for ( auto &key_val : key_val_enc ) {
    StringStringMap          &dec = key_val_dec[index++];
    StringStringMap::iterator it;
    for ( it = key_val.begin(); it != key_val.end(); ++it ) {
      if ( !dec[it->first].compare( it->second ) ) {
        if ( it->first == "Occupancy" || it->first == "Geometry" || it->first == "Attribute" ) {
          cout << "\n-------" << it->first << "-------\n" << endl;
          continue;
        }
        if ( it->first == "AtlasFrameIndex" ) cout << "\n";
        cout << "(Enc: " << left << setw( 30 ) << it->first << ", " << setw( 32 ) << it->second << " )"
             << " **MATCH** ";
        cout << "(Dec: " << left << setw( 30 ) << it->first << ", " << setw( 32 ) << dec[it->first] << " )" << endl;
        logFilesMatchCount_++;
      } else {
        cout << "(Enc: " << left << setw( 30 ) << it->first << ", " << setw( 32 ) << it->second << " )"
             << " **DIFF**  ";
        cout << "(Dec: " << left << setw( 30 ) << it->first << ", " << setw( 32 ) << dec[it->first] << " )" << endl;
        logFileTestsMatch_ = false;
      }
      logFilesCount_++;
    }
  }
  return true;
}

void PCCConformance::checkGsLevelLimits( uint8_t levelIdc, double aR, KeyValMaps &key_val_map, bool atlasFlag ) {
  const size_t levelCount = sizeof( GSLevelTable ) / sizeof( GSLevelTable[0] );
  size_t       levelIdx   = 0;
  while ( levelIdx < levelCount && GSLevelIdcTable[levelIdx] != levelIdc ) { levelIdx++; }
  const uint64_t frameRate = aR > 0.0 ? static_cast<uint64_t>( 1.0 / aR + 0.5 ) : 0;
  cout << "\nGS level-limit check: levelIdc=" << static_cast<size_t>( levelIdc )
       << ", tableIndex=" << static_cast<size_t>( levelIdx ) << ", scope=" << ( atlasFlag ? "Atlas" : "PointCloud" )
       << ", fps=" << frameRate << ", records=" << key_val_map.size() << endl;
  if ( levelIdx >= levelCount || frameRate == 0 ) {
    cout << "GS dynamic conformance check cannot be done for this level or frame rate." << endl;
    levelLimitTestsMatch_ = false;
    return;
  }

  const auto checkGsMetric = [&]( const std::string &name, uint64_t value, uint64_t limit ) {
    const bool withinLimit = value <= limit;
    cout << "  " << name << ": actual=" << value << ", limit=" << limit << " => " << ( withinLimit ? "PASS" : "FAIL" )
         << endl;
    if ( !withinLimit ) {
      cout << "  " << name << " exceeds the GS level limit." << endl;
      levelLimitTestsMatch_ = false;
    }
  };

  std::vector<uint64_t> gsValues;
  bool                  hasCurrentFrameIndex = false;
  const char           *perFrameMetric       = atlasFlag ? "AtlasTotalNumRawPatches" : "NumRawPoints";
  for ( const auto &record : key_val_map ) {
    const auto frameIndexEntry = record.find( "AtlasFrameIndex" );
    if ( frameIndexEntry != record.end() ) { hasCurrentFrameIndex = true; }
    for ( const auto &entry : record ) {
      if ( entry.first == "AtlasFrameIndex" ) { continue; }
      size_t value = 0;
      if ( atlasFlag ) {
        if ( entry.first == "VPSMapCount" ) {
          convertString( entry.second, value );
          checkGsMetric( entry.first, value, GSLevelTable[levelIdx][LevelMapCountGS] );
        } else if ( entry.first == "AttributeCount" ) {
          convertString( entry.second, value );
          checkGsMetric( entry.first, value, GSLevelTable[levelIdx][MaxGSNumAttributeCount] );
        } else if ( entry.first == "AttributeDimension" ) {
          convertString( entry.second, value );
          checkGsMetric( entry.first, value, GSLevelTable[levelIdx][MaxGSNumAttributeDims] );
        }
      }
      if ( entry.first == perFrameMetric && hasCurrentFrameIndex ) {
        convertString( entry.second, value );
        gsValues.push_back( value );
        if ( !atlasFlag ) { checkGsMetric( entry.first, value, GSLevelTable[levelIdx][MaxGSSize] ); }
      }
    }
  }
  if ( !gsValues.empty() ) {
    const auto limitIndex = atlasFlag ? MaxGSRawPatchesPerSec : MaxGSPerSec;
    checkGsMetric( atlasFlag ? "AtlasTotalNumRawPatchesPerSecond" : "NumRawPointsPerSecond",
                   maxOneSecondRate( gsValues, frameRate ), GSLevelTable[levelIdx][limitIndex] );
  } else {
    cout << "  GS per-frame values unavailable in the conformance log." << endl;
    levelLimitTestsMatch_ = false;
  }
}

void PCCConformance::checkGsPictureLevelLimits( uint8_t           levelIdc,
                                                double            aR,
                                                const KeyValMaps &atlasRecords,
                                                const KeyValMaps &pictureRecords,
                                                uint64_t          aggregateBitrateKbps,
                                                bool              bitrateAvailable,
                                                bool              tierFlag ) {
  const size_t levelCount = sizeof( GSLevelTable ) / sizeof( GSLevelTable[0] );
  size_t       levelIdx   = 0;
  while ( levelIdx < levelCount && GSLevelIdcTable[levelIdx] != levelIdc ) { levelIdx++; }
  const uint64_t frameRate = aR > 0.0 ? static_cast<uint64_t>( 1.0 / aR + 0.5 ) : 0;
  cout << "GS picture-level check: levelIdc=" << static_cast<size_t>( levelIdc ) << ", tableIndex=" << levelIdx
       << ", fps=" << frameRate << ", pictures=" << pictureRecords.size() << endl;
  if ( levelIdx >= levelCount || frameRate == 0 ) {
    cout << "GS picture conformance check cannot be done for this level or frame rate." << endl;
    levelLimitTestsMatch_ = false;
    return;
  }

  const auto checkGsMetric = [&]( const std::string &name, uint64_t value, uint64_t limit ) {
    const bool withinLimit = value <= limit;
    cout << "  " << name << ": actual=" << value << ", limit=" << limit << " => " << ( withinLimit ? "PASS" : "FAIL" )
         << endl;
    if ( !withinLimit ) {
      cout << "  " << name << " exceeds the GS level limit." << endl;
      levelLimitTestsMatch_ = false;
    }
  };

  uint64_t              maxPictureSize = 0;
  std::vector<uint64_t> pictureSizes;
  for ( const auto &record : pictureRecords ) {
    const auto widthEntry  = record.find( "Width" );
    const auto heightEntry = record.find( "Height" );
    if ( widthEntry == record.end() || heightEntry == record.end() ) { continue; }
    size_t width  = 0;
    size_t height = 0;
    convertString( widthEntry->second, width );
    convertString( heightEntry->second, height );
    const uint64_t pictureSize = static_cast<uint64_t>( width ) * height;
    maxPictureSize             = std::max( maxPictureSize, pictureSize );
    pictureSizes.push_back( pictureSize );
  }
  if ( maxPictureSize == 0 ) {
    cout << "  Picture dimensions unavailable in picture log." << endl;
    levelLimitTestsMatch_ = false;
  } else {
    checkGsMetric( "MaxPictureSize", maxPictureSize, GSLevelTable[levelIdx][MaxGSPictureSize] );
    size_t frameCount = 0;
    for ( const auto &record : atlasRecords ) {
      if ( record.find( "AtlasFrameIndex" ) != record.end() ) { ++frameCount; }
    }
    if ( frameCount == 0 || pictureSizes.size() % frameCount != 0 ) {
      cout << "  Cannot group picture dimensions by atlas frame." << endl;
      levelLimitTestsMatch_ = false;
    } else {
      const size_t          picturesPerFrame = pictureSizes.size() / frameCount;
      std::vector<uint64_t> lumaSamplesPerFrame( frameCount, 0 );
      for ( size_t idx = 0; idx < pictureSizes.size(); ++idx ) {
        auto &total = lumaSamplesPerFrame[idx / picturesPerFrame];
        total = pictureSizes[idx] > std::numeric_limits<uint64_t>::max() - total ? std::numeric_limits<uint64_t>::max()
                                                                                 : total + pictureSizes[idx];
      }
      checkGsMetric( "AggregateLumaSampleRate", maxOneSecondRate( lumaSamplesPerFrame, frameRate ),
                     GSLevelTable[levelIdx][MaxGSAggregateLumaSr] );
    }
  }
  if ( bitrateAvailable ) {
    const size_t bitrateLimitIndex = tierFlag ? MaxGSAggregateBitRateTier1 : MaxGSAggregateBitRateTier0;
    checkGsMetric( "MaxAggregateBitrateKbps", aggregateBitrateKbps, GSLevelTable[levelIdx][bitrateLimitIndex] );
  } else {
    cout << "  MaxAggregateBitrateKbps: unavailable from this conformance invocation." << endl;
    levelLimitTestsMatch_ = false;
  }
}

void PCCConformance::checkLevelLimits( uint8_t levelIdc, double aR, KeyValMaps &key_val_map, bool atlasFlag ) {
  std::map<std::string, size_t> maxLevelLimit;
  std::map<std::string, size_t> maxLevelLimitPerSecond;
  std::deque<PCCDynamicData>    dataWindow;
  std::vector<std::string>      agrData;
  PCCErrorMessage               error_rep;
  agrData.resize( 3 );

  int64_t clockTick     = -1;
  int64_t frmPerSecMin1 = (int64_t)( 1 / aR ) - 1;
  uint8_t levelIdx      = (uint8_t)( 2 * ( levelIdc / 30.0 - 1 ) );
  cout << "\nLevel-limit check: levelIdc=" << static_cast<size_t>( levelIdc )
       << ", tableIndex=" << static_cast<size_t>( levelIdx ) << ", scope=" << ( atlasFlag ? "Atlas" : "PointCloud" )
       << ", fps=" << ( aR > 0.0 ? 1.0 / aR : 0.0 ) << ", records=" << key_val_map.size() << endl;
  if ( levelIdx >= 10 ) {
    error_rep.error(
        " Dynamic Conformance Check Cannot Be Done: level indicator should be in multiples of 30 i.e. 30 - 135 for "
        "levels 1 to 4.5 \n" );
    levelLimitTestsMatch_ = false;
    return;
  }

  if ( atlasFlag ) {
    maxLevelLimit.emplace( "VPSMapCount", V3CLevelTable[levelIdx][LevelMapCount] );
    maxLevelLimit.emplace( "AttributeCount", V3CLevelTable[levelIdx][MaxNumAttributeCount] );
    maxLevelLimit.emplace( "AttributeDimension", V3CLevelTable[levelIdx][MaxNumAttributeDims] );
    maxLevelLimit.emplace( "ASPSFrameSize", ASPSLevelTable[levelIdx][MaxAtlasSize] );
    maxLevelLimit.emplace( "NumTilesAtlasFrame", ASPSLevelTable[levelIdx][MaxNumTiles] );
    maxLevelLimit.emplace( "AtlasTotalNumProjPatches", ASPSLevelTable[levelIdx][MaxNumProjPatches] );
    maxLevelLimit.emplace( "AtlasTotalNumRawPatches", ASPSLevelTable[levelIdx][MaxNumRawPatches] );
    maxLevelLimit.emplace( "AtlasTotalNumEomPatches", ASPSLevelTable[levelIdx][MaxNumEomPatches] );
    maxLevelLimitPerSecond.emplace( "AtlasTotalNumProjPatches", ASPSLevelTable[levelIdx][MaxProjPatchesPerSec] );
    maxLevelLimitPerSecond.emplace( "AtlasTotalNumRawPatches", ASPSLevelTable[levelIdx][MaxRawPatchesPerSec] );
    maxLevelLimitPerSecond.emplace( "AtlasTotalNumEomPatches", ASPSLevelTable[levelIdx][MaxEomPatchesPerSec] );
    agrData[0] = "AtlasTotalNumProjPatches";
    agrData[1] = "AtlasTotalNumRawPatches";
    agrData[2] = "AtlasTotalNumEomPatches";
  } else {
    maxLevelLimit.emplace( "NumProjPoints", V3CLevelTable[levelIdx][MaxNumProjPoints] );
    maxLevelLimit.emplace( "NumEomPoints", V3CLevelTable[levelIdx][MaxNumEomPoints] );
    maxLevelLimit.emplace( "NumRawPoints", V3CLevelTable[levelIdx][MaxNumRawPoints] );
    maxLevelLimitPerSecond.emplace( "NumProjPoints", V3CLevelTable[levelIdx][MaxNumProjPointsPerSec] );
    maxLevelLimitPerSecond.emplace( "NumEomPoints", V3CLevelTable[levelIdx][MaxNumEomPointsPerSec] );
    maxLevelLimitPerSecond.emplace( "NumRawPoints", V3CLevelTable[levelIdx][MaxNumRawPointsPerSec] );
    agrData[0] = "NumProjPoints";
    agrData[1] = "NumRawPoints";
    agrData[2] = "NumEomPoints";
  }

  // check general tier level limits A.6.1 & A.6.2
  size_t         frmIdx, value, maxValue;
  PCCDynamicData totalPerSec{};
  for ( auto &key_val_pair : key_val_map ) {
    PCCDynamicData tmp;
    bool           skipLineFlag = false;
    for ( auto &kvp : key_val_pair ) {
      if ( kvp.first == "AtlasFrameIndex" ) {
        convertString( kvp.second, frmIdx );
        skipLineFlag = true;
        clockTick++;
      }
      if ( !maxLevelLimit.count( kvp.first ) ) continue;
      const bool withinLimit = checkLimit( kvp.second, maxLevelLimit[kvp.first], value );
      cout << "  " << kvp.first << ": actual=" << value << ", limit=" << maxLevelLimit[kvp.first] << " => "
           << ( withinLimit ? "PASS" : "FAIL" ) << endl;
      if ( !withinLimit ) {
        cout << "\n" << kvp.first << " Value : " << value << " Exceeds Max. Limit " << maxLevelLimit[kvp.first] << endl;
        levelLimitTestsMatch_ = false;
      }
      if ( kvp.first == agrData[0] || kvp.first == agrData[1] || kvp.first == agrData[2] ) {
        for ( int n = 0; n < 3; n++ ) {
          if ( kvp.first == agrData[n] ) {
            convertString( kvp.second, tmp.data_[n] );
            break;
          }
        }
      }
    }
    if ( !skipLineFlag ) {
      totalPerSec += tmp;
      dataWindow.push_back( tmp );
      if ( clockTick >= frmPerSecMin1 ) {
        // cout << " \nAggregate Data @ clockTick = " << clockTick << "\n";
        for ( int n = 0; n < 3; n++ ) {
          maxValue               = maxLevelLimitPerSecond[agrData[n]];
          const bool withinLimit = totalPerSec.data_[n] <= maxValue;
          cout << "  " << agrData[n] << " per-second window: actual=" << totalPerSec.data_[n] << ", limit=" << maxValue
               << " => " << ( withinLimit ? "PASS" : "FAIL" ) << endl;
          if ( !withinLimit ) {
            printf( " %s MaxPerSec %zu Exceeds Table A-6 Specified Limit %zu \n", agrData[n].c_str(),
                    totalPerSec.data_[n], maxValue );
            levelLimitTestsMatch_ = false;
          }
        }
        totalPerSec -= dataWindow.front();
        dataWindow.pop_front();
      }
    }
  }
}

template <typename T>
inline bool PCCConformance::checkLimit( const std::string &keyValue, T &maxVal, T &val ) {
  bool               error = true;
  std::istringstream keyVal_ss( keyValue, std::istringstream::in );
  keyVal_ss.exceptions( std::ios::failbit );
  keyVal_ss >> val;
  if ( val > maxVal ) { error = false; }
  return error;
}

template <typename T>
inline void PCCConformance::convertString( const std::string &keyValue, T &val ) {
  std::istringstream keyVal_ss( keyValue, std::istringstream::in );
  keyVal_ss.exceptions( std::ios::failbit );
  keyVal_ss >> val;
  return;
}
