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

#ifndef PCC_ADAPTATION_H
#define PCC_ADAPTATION_H

#include "PCCCommon.h"
#include "PCCPointSet.h"
#include "PCCPointSetGS.h"

#include <array>
#include <string>
#include <vector>

namespace pcc {

class AtlasAdaptationParameterSetRbsp;
class AtlasSequenceParameterSetRbsp;
class AttributeInformation;
class GsDequantization;

// ==================== Spherical Harmonics Constants ====================
/// Max number of SH coefficient sets (bands); SH degree 3.
/// Alias of GSSphericalHarmonics::MAX_SH_COEFFS (the common-layer source of truth).
static constexpr int kMaxShCoefficientCount = static_cast<int>( GSSphericalHarmonics::MAX_SH_COEFFS );
/// Max number of flattened SH components (coefficient sets x RGB).
/// Equal to GsSphericalHarmonicsProperty::NUM_SH_COMPONENTS (bitstream-common), kept local
/// to avoid coupling the adaptation layer to the bitstream-common library.
static constexpr int    kMaxShComponentCount       = kMaxShCoefficientCount * 3;
static constexpr size_t kMaxGsShTransformGroupSize = 3;
/**
 * @struct PCCAdaptationParameters
 * @brief Parameters for GS point cloud adaptation (quantization/dequantization).
 *
 * This structure stores:
 * - Input configuration (bit depths, limits)
 * - Computed parameters during adaptation (actual min/max values used)
 * - Flags for enabling/disabling specific operations
 *
 * Based on gs_pre_process.py and gs_quantize.py logic.
 */
struct PCCAdaptationParameters {
  // ==================== Position Parameters ====================
  /// Bit depth for position quantization (default: 18)
  uint32_t positionBitDepth_ = 18;

  /// Position limits [min, max] for each axis - input configuration
  std::array<double, 3> positionLimitMin_ = { 0.0, 0.0, 0.0 };
  std::array<double, 3> positionLimitMax_ = { 256.0, 256.0, 256.0 };

  /// Auto-compute position limits from point cloud bounding box
  bool autoComputePositionLimits_ = true;

  /// Computed position limits (stored during adaptation)
  std::array<double, 3> computedPositionMin_ = { 0.0, 0.0, 0.0 };
  std::array<double, 3> computedPositionMax_ = { 0.0, 0.0, 0.0 };

  // ==================== Spherical Harmonics Parameters ====================
  /// Bit depth for SH quantization (default: 10)
  uint32_t shBitDepth_ = 10;

  /// Number of SH coefficient sets (1-kMaxShCoefficientCount, typically max for degree 3)
  size_t shCoefficientCount_ = kMaxShCoefficientCount;

  /// SH limits per coefficient [kMaxShCoefficientCount][3] - input configuration
  /// Default: [-4, 4] for all coefficients
  std::array<std::array<double, 3>, kMaxShCoefficientCount> shLimitMin_;
  std::array<std::array<double, 3>, kMaxShCoefficientCount> shLimitMax_;

  /// Enable RGB to YUV conversion for SH (better compression)
  bool shConvertToYUV_ = true;

  /// Computed SH limits (stored during adaptation)
  std::array<std::array<double, 3>, kMaxShCoefficientCount> computedShMin_;
  std::array<std::array<double, 3>, kMaxShCoefficientCount> computedShMax_;

  //===============SH property syntax ======================
  bool                                  shExplicitMappingFlag_ = 1;
  std::array<int, kMaxShComponentCount> shMappingTable_;
  /// Total retained components across all groups (K for M4)
  int shTotalRetainedComponents_ = kMaxShComponentCount;
  /// Indicate whether mapping mode is planar
  bool isPlanar_ = false;
  //========================================

  // ==================== SH 2D Transform Parameters ====================
  /// Enable 2D transform for SH (m75038 or m75790)
  bool gsdTransform2dPresentFlag_ = false;

  /// Enable data adaptive SH transform (m75790)
  bool dataAdaptiveShTransformEnabled_ = false;

  // Enable adaptive global/group PCA selection (m76164)
  bool adaptivePcaEnabled_ = false;

  /// Enable PCA for DC component of SH (m76858)
  bool gsdPcaDcFlag_ = false;

  /// Enable merging of duplicate positions (m76602)
  bool enableDuplicateMerging_ = false;

  /// Column Transform type
  std::vector<int> shTrTypeCol_;

  /// Row transform groups
  std::vector<std::vector<int>> shTrGrpRow_;

  /// Row Transform type
  std::vector<int> shTrTypeRow_;

  /// KLT flag for each group
  std::vector<int> shKltFlag_;

  /// KLT parameters for each group
  struct PCCKltParameters {
    std::vector<std::vector<double>> eigvec;  // Inverse matrix stored as [input][output]
    std::vector<double>              mean;
    std::vector<double>              sigma;
    double                           scaleFactor = 1.0;        // DC PCA scale factor (m76858)
    std::vector<double>              eigvals;                  // sorted eigenvalues (descending)
    int                              retainedComponents_ = 0;  // number of components to retain (0 = keep all)
  };
  std::vector<PCCKltParameters> shKltParams_;

  // ==================== SH Linear Prediction Parameters ====================
  /// Enable SH linear prediction (m76155)
  bool shPredictionEnabled_ = false;

  // ==================== Geometric Prediction Residual Parameters ====================
  /// Enable Geometric residual prediction (m78255)
  bool     enableGeometryPrediction_     = false;
  uint64_t geometryPredictionSegmentVal_ = 256;

  /// Prediction entry for one component in the flattened 48-dim space
  struct PCCShPredictionEntry {
    bool                 usePrediction    = false;
    uint8_t              numPredSrcMinus1 = 0;
    std::vector<uint8_t> predSrcIdx;  // source indices in 0..47
    std::vector<double>  predCoeff;   // prediction coefficients
  };
  std::vector<PCCShPredictionEntry> shPredictionEntries_;

  // ==================== SH Dimensional Reduction ====================
  /// Enable dimension reduction for SH (m76859)
  bool enableShDimensionReduction_ = false;

  /// Number of retained components per KLT group (99.5% variance threshold)
  std::vector<int> shNumRetainComponents_;

  // ==================== SH Non-Uniform Quantization ====================
  /// Enable non-uniform quantization for SH (m75025)
  bool enableShNonUniformQuantization_ = false;

  /// Number of regions minus 1 for each SH coefficient and channel [16*3]
  std::vector<int> shNumRegionsMinus1_;

  /// Transition points for multi-region quantization (quantized integer values)
  std::vector<int> shTransitionPoints_;

  /// Step sizes for each region
  std::vector<double> shStepSizes_;

  /// Number of bits used for transition points
  std::vector<int> shNumBitsForTransitionPoint_;

  // ==================== SH Adaptive Quantization =======================
  /// Enable adaptive quantization for SH (m75039)
  bool enableAdaptiveShQuantization_ = true;

  /// Adaptive quantization mode: 0=log, 1=percentile
  uint32_t adaptiveQuantizationMode_ = 1;

  /// Retain Gaussians assigned 0 SH bits, using the largest bit depth delta of the non-prunable groups.
  bool disableAdaptiveShPruning_ = false;

  /// List of bitshifts for each adaptive quantization group index
  std::vector<int> adaptiveShBitshifts_;

  /// Path to file containing per-gaussian importance scores
  std::string importanceScoresPath_;

  /// Used by mode 1
  struct ImportanceStats {
    double cv         = 0.0;  // σ/μ of non-zero scores
    double p80OverP20 = 0.0;  // ratio of p80 to p20 of non-zero scores
    size_t n          = 0;    // total gaussian count (logged only; not used in derivation)
    bool   computed   = false;
  };
  ImportanceStats cachedImportanceStats_;

  /// Bitshifts come from CV alone; thresholds come from p80/p20 alone.
  static constexpr double kStatsCvConcentratedThreshold = 2.5;
  static constexpr double kStatsCvHeavyTailThreshold    = 5.0;
  static constexpr double kStatsPRatioFlatThreshold     = 30.0;
  static constexpr double kStatsPRatioSpreadThreshold   = 300.0;

  // ==================== Opacity Parameters ====================
  /// Bit depth for opacity quantization (default: 10)
  uint32_t opacityBitDepth_ = 10;

  /// Opacity limits [min, max] - input configuration
  /// Note: opacity in 3DGS is often in logit space, typical range [-7, 18]
  double opacityLimitMin_ = -7.0;
  double opacityLimitMax_ = 18.0;

  /// Auto-compute opacity limits from data
  bool autoComputeOpacityLimits_ = false;

  /// If true, convert logit opacity to linear before quantization
  bool encodeLinearOpacity_ = false;

  /// Computed opacity limits (stored during adaptation)
  double computedOpacityMin_ = 0.0;
  double computedOpacityMax_ = 0.0;

  // ==================== Opacity Non-Uniform Quantization ====================
  /// Enable non-uniform quantization for opacity (m76122)
  bool enableOpacityNonUniformQuantization_ = false;
  /// Number of regions minus 1 for opacity
  uint32_t opacityNumRegionsMinus1_;
  /// Transition points for multi-region quantization (quantized integer values)
  std::vector<int> opacityTransitionPoints_;
  /// Step sizes for each region
  std::vector<double> opacityStepSizes_;

  // ==================== Scale Parameters ====================
  /// Bit depth for scale quantization (default: 10)
  uint32_t scaleBitDepth_ = 10;

  /// Scale limits [min, max] for each axis - input configuration
  /// Note: scale in 3DGS is often in log space, typical range [-26, 4]
  std::array<double, 3> scaleLimitMin_ = { -26.0, -26.0, -26.0 };
  std::array<double, 3> scaleLimitMax_ = { 4.0, 4.0, 4.0 };

  /// Auto-compute scale limits from data
  bool autoComputeScaleLimits_ = false;

  /// Computed scale limits (stored during adaptation)
  std::array<double, 3> computedScaleMin_ = { 0.0, 0.0, 0.0 };
  std::array<double, 3> computedScaleMax_ = { 0.0, 0.0, 0.0 };

  // ==================== Scale Power Transform ====================
  /// Enable power transform + 2-segment PLS for scale (m76151)
  bool enableScalePowerTransform_ = false;

  /// Computed power values per axis (set by encoder via R-D search, read from bitstream by decoder)
  std::array<double, 3> computedScalePower_ = { 1.0, 1.0, 1.0 };

  /// Scaling factor applied after power transform (gsst_scale_scaling, typically 1.0)
  std::array<double, 3> computedScaleScalingFactor_ = { 1.0, 1.0, 1.0 };

  // ==================== Scale Non-Uniform Quantization ====================
  /// Enable non-uniform quantization for Scale
  bool enableScaleNonUniformQuantization_ = false;

  /// Number of regions minus 1 for each Scale channel
  std::vector<int> scaleNumRegionsMinus1_;

  /// Transition points for multi-region quantization (quantized integer values)
  std::vector<int> scaleTransitionPoints_;

  /// Step sizes for each region
  std::vector<double> scaleStepSizes_;

  // ==================== Rotation Parameters ====================
  /// Bit depth for rotation quantization (default: 10)
  uint32_t rotationBitDepth_ = 10;

  /// Rotation limits (quaternion components w,x,y,z) - input configuration
  /// Quaternions are normalized, so range is [-1, 1]
  std::array<double, 4> rotationLimitMin_ = { -1.0, -1.0, -1.0, -1.0 };
  std::array<double, 4> rotationLimitMax_ = { 1.0, 1.0, 1.0, 1.0 };

  /// Enable quaternion canonicalization (ensure w >= 0)
  bool enableRotationCanonicalization_ = true;

  /// false = 3-component tangent-space (x/w, y/w, z/w); true = 4-component (w, x, y, z)
  bool rotQuaternionRepresentationType_ = false;

  /// Computed rotation limits: w,x,y,z for 4 components; x/w,y/w,z/w for 3 components.
  std::array<double, 4> computedRotationMin_ = { 0.0, 0.0, 0.0, 0.0 };
  std::array<double, 4> computedRotationMax_ = { 0.0, 0.0, 0.0, 0.0 };

  // Four-component coded dimensions are x,y,z,w, unlike the internal w,x,y,z ranges.
  size_t rotationRangeIndex( size_t attributeDimension ) const {
    return rotQuaternionRepresentationType_ ? ( attributeDimension + 1 ) % 4 : attributeDimension;
  }

  // ==================== Raw patch data arrangement (m76580) ====================
  uint32_t rawPatchDataArrangementMethod_ = 0;

  // ==================== Enable Flags ====================
  bool enablePositionQuantization_ = true;
  bool enableShQuantization_       = true;
  bool enableOpacityQuantization_  = true;
  bool enableScaleQuantization_    = true;
  bool enableRotationQuantization_ = true;

  // Column width matches PCCApplicationParameters::print() / PCCGSEncoderParameters::print()
  // so that the three reported sections line up.
  static std::string field( const std::string &label ) {
    std::string s = label + ":";
    if ( s.size() < 38 ) { s.resize( 38, ' ' ); }
    return s;
  }

  void print() const {
    auto printVec = []( const auto &vec ) {
      std::string s;
      for ( size_t i = 0; i < vec.size(); ++i ) {
        if ( i ) { s += ","; }
        s += std::to_string( vec[i] );
      }
      return s;
    };
    std::cout << "Adaptation parameters: \n";
    std::cout << "  " << field( "enableDuplicateMerging" ) << enableDuplicateMerging_ << "\n";
    std::cout << "  " << field( "rotQuaternionRepresentationType" ) << rotQuaternionRepresentationType_ << "\n";
    std::cout << "  " << field( "shExplicitMappingFlag" ) << shExplicitMappingFlag_ << "\n";
    std::cout << "  " << field( "isPlanar" ) << isPlanar_ << "\n";
    std::cout << "  " << field( "adaptiveQuantizationMode" ) << adaptiveQuantizationMode_ << "\n";
    std::cout << "  " << field( "enableAdaptiveShQuantization" ) << enableAdaptiveShQuantization_ << "\n";
    std::cout << "  " << field( "disableAdaptiveShPruning" ) << disableAdaptiveShPruning_ << "\n";
    std::cout << "  " << field( "adaptiveShBitshifts" ) << printVec( adaptiveShBitshifts_ ) << "\n";
    std::cout << "  " << field( "importanceScoresPath" ) << importanceScoresPath_ << "\n";
    std::cout << "  " << field( "enableShDimensionReduction" ) << enableShDimensionReduction_ << "\n";
  }

  // ==================== Constructor ====================
  PCCAdaptationParameters() {
    for ( size_t i = 0; i < kMaxShComponentCount; ++i ) { shMappingTable_[i] = static_cast<int>( i ); }
    // Initialize SH limits to default [-4, 4]
    for ( size_t i = 0; i < kMaxShCoefficientCount; ++i ) {
      for ( size_t c = 0; c < 3; ++c ) {
        shLimitMin_[i][c]    = -4.0;
        shLimitMax_[i][c]    = 4.0;
        computedShMin_[i][c] = 0.0;
        computedShMax_[i][c] = 0.0;
      }
    }
  }

  // ==================== Serialization ====================
  /// Write parameters to JSON config file (for decoder)
  bool writeConfig( const std::string &filename ) const;

  /// Read parameters from JSON config file
  bool readConfig( const std::string &filename );
};

/**
 * @class PCCAdaptation
 * @brief Adapts Gaussian Splatting point clouds from float to quantized integer representation.
 *
 * This class implements the preprocessing pipeline for 3D Gaussian Splatting point clouds:
 * 1. Takes PCCPointSetGS (float) as input
 * 2. Applies quantization to positions, SH, opacity, scale, rotation
 * 3. Returns PCCPointSet3 (int) for encoding
 *
 * Based on gs_pre_process.py and gs_quantize.py algorithms.
 */
class PCCAdaptation {
 public:
  PCCAdaptation();
  ~PCCAdaptation();
  static PCCAdaptationParameters deriveParameters( AtlasAdaptationParameterSetRbsp &aaps,
                                                   AtlasSequenceParameterSetRbsp   &asps,
                                                   AttributeInformation            &attributeInfo );
  static void loadRotationDequantizationParameters( GsDequantization &dequant, PCCAdaptationParameters &params );

  /**
   * @brief Main adaptation function - converts float point cloud to quantized int point cloud.
   *
   * @param inputPointCloud  Input point cloud with float values (PCCPointSetGS)
   * @param outputPointCloud Output point cloud with quantized int values (PCCPointSet3)
   * @param params           Adaptation parameters (input config + computed values stored)
   * @return true on success, false on failure
   */
  bool adapt( const PCCPointSetGS &inputPointCloud, PCCPointSet3 &outputPointCloud, PCCAdaptationParameters &params );

  /**
   * @brief Inverse adaptation - converts reconstructed int point cloud to float.
   * SH values are dequantized only when enabled; otherwise their numeric values are preserved before prediction
   * and inverse transform.
   *
   * @param inputPointCloud  Input point cloud with quantized int values (PCCPointSet3)
   * @param outputPointCloud Output point cloud with reconstructed float values (PCCPointSetGS)
   * @param params           Adaptation parameters (must contain values from adapt())
   * @return true on success, false on failure
   */
  bool inverseAdapt( const PCCPointSet3            &inputPointCloud,
                     PCCPointSetGS                 &outputPointCloud,
                     const PCCAdaptationParameters &params );

  /// Prune gaussians with 0 SH bits and assign quantization groups for adaptive SH quantization.
  bool pruneAndGroupAdaptiveQuantization( const PCCPointSetGS     &inputPointCloud,
                                          PCCPointSetGS           &outputPointCloud,
                                          PCCAdaptationParameters &params,
                                          uint32_t                 frameNumber ) const;

  // ==================== Individual Operations ====================

  bool              mergeDuplicatePoints( PCCPointSet3                  &output,
                                          PCCPointSetGS                 &mergedPointCloud,
                                          const PCCAdaptationParameters &params );
  void              greedyMergeDuplicateSplats( PCCPointSetGS       &mergedCloud,
                                                std::vector<size_t> &indices,
                                                std::vector<double> &weights,
                                                std::vector<size_t> &toDelete );
  void              averageRotationScale( GSRotation       &rot1,
                                          GSScale          &scale1,
                                          const double     &weight1,
                                          const GSRotation &rot2,
                                          const GSScale    &scale2,
                                          const double     &weight2 );
  bool              findSimilarGaussians( const PCCPointSetGS       &mergedCloud,
                                          const std::vector<size_t> &indices,
                                          const std::vector<double> &weights,
                                          size_t                    &idx1,
                                          size_t                    &idx2 );
  double            gaussianSimilarityMetric( const PCCPointSetGS       &input,
                                              const std::vector<size_t> &indices,
                                              const std::vector<double> &weights,
                                              const size_t               i,
                                              const size_t               j );
  PCCMatrix3<float> computeCovariance3D( GSRotation quat, GSScale scale );
  PCCMatrix3<float> quatToRotation( GSRotation q );
  double            importanceWeight( const float &opacity, const GSScale &scale );
  double            sigmoid( double x );

  /// Quantize positions from float to int
  bool quantizePositions( const PCCPointSetGS &input, PCCPointSet3 &output, PCCAdaptationParameters &params );

  /// Quantize spherical harmonics (with optional RGB->YUV conversion)
  /// Values saturate to each point's assigned bit depth, including non-uniform quantization.
  bool quantizeSphericalHarmonics( const PCCPointSetGS &input, PCCPointSet3 &output, PCCAdaptationParameters &params );

  /// Quantize opacity values
  bool quantizeOpacities( const PCCPointSetGS &input, PCCPointSet3 &output, PCCAdaptationParameters &params );

  /// Quantize scale values
  bool quantizeScales( const PCCPointSetGS &input, PCCPointSet3 &output, PCCAdaptationParameters &params );

  /// Quantize rotation quaternions (with canonicalization)
  bool quantizeRotations( const PCCPointSetGS &input, PCCPointSet3 &output, PCCAdaptationParameters &params );

  /// Apply canonical orientation (m75790) - optimizes axes for compression
  bool applyCanonicalOrientation( PCCPointSetGS &pointCloud );

  /// Transform SH coefficients from RGB to YUV
  bool scalePowerTransform( PCCPointSetGS &pointCloud, PCCAdaptationParameters &params );

  /// Transform SH coefficients from YUV to RGB
  bool scalePowerInvTransform( PCCPointSetGS &pointCloud, const PCCAdaptationParameters &params );

  /// Initialize SH 2D transform parameters
  void initializeShTransformParams( PCCAdaptationParameters &params );
  /// Transform SH coefficients from RGB to YUV
  bool sphericalHarmonicsTransform( PCCPointSetGS &pointCloud, PCCAdaptationParameters &params );

  /// Transform SH coefficients from YUV to RGB
  bool sphericalHarmonicsInvTransform( PCCPointSetGS &pointCloud, const PCCAdaptationParameters &params );

  /// 2D SH transform logic (forward)
  bool sphericalHarmonicsTransform2D( PCCPointSetGS &pointCloud, PCCAdaptationParameters &params );

  /// 2D SH transform logic (inverse)
  bool sphericalHarmonicsInvTransform2D( PCCPointSetGS &pointCloud, const PCCAdaptationParameters &params );

  /// Compute KLT parameters for a group of SH coefficients
  bool computeShKlt( const PCCPointSetGS                       &pointCloud,
                     const std::vector<int>                    &groupidx,
                     PCCAdaptationParameters::PCCKltParameters &klt );

  // Compute mean absolute correlation across default SH groups
  double computeGroupCorr( const PCCPointSetGS &pointCloud );

  /// Compute KLT parameters for DC component (SH index 0) with adaptive scale factor
  bool computeShDcPca( const PCCPointSetGS                       &pointCloud,
                       double                                     top10corr,
                       PCCAdaptationParameters::PCCKltParameters &klt );

  /// Compute top-10 absolute correlation metric from AC SH coefficients
  double computeShAcTop10Correlation( const PCCPointSetGS &pointCloud ) const;

  // ==================== SH Dimensional Reduction ====================

  /// Compute retain count per KLT group using 99.5% variance threshold
  void computeDimensionReductionParams( const PCCPointSetGS &pointCloud, PCCAdaptationParameters &params );

  /// Forward dimension reduction on quantized uint16 data: pack retained components contiguously
  void applyDimensionReductionQuantized( PCCPointSet3 &pointCloud, const PCCAdaptationParameters &params );

  /// Inverse dimension reduction on quantized uint16 data: unpack retained components to original positions,
  /// setting non-retained positions to the uint16 value that dequantizes to 0.0f
  void removeDimensionReductionQuantized( PCCPointSet3 &pointCloud, const PCCAdaptationParameters &params );

  /// Build retained component map (shared between apply/remove on quantized data)
  std::vector<std::pair<int, int>> buildRetainedMap( const PCCAdaptationParameters &params ) const;

  /// Extract SH quantization regions for non-uniform quantization
  bool extractSHQuantRegions( const PCCPointSetGS &input, PCCAdaptationParameters &params );
  /// Extract opacity quantization regions for non-uniform quantization, m76122
  bool extractOpacityQuantRegions( const PCCPointSetGS &input, PCCAdaptationParameters &params );
  /// Extract Scale quantization regions for non-uniform quantization
  bool extractScaleQuantRegions( const PCCPointSetGS &input, PCCAdaptationParameters &params );
  /// Extract Scale power transform parameters for m76151
  bool extractScalePowerTransformParameters( const PCCPointSetGS &input, PCCAdaptationParameters &params );
  /// Adjust the min max values according to the input point cloud and the parameters
  bool adjustScaleLimits( const PCCPointSetGS &input, PCCAdaptationParameters &params );
  /// Compute and apply SH linear prediction (encoder side, after 2D transform)
  bool sphericalHarmonicsLinearPrediction( PCCPointSetGS &pointCloud, PCCAdaptationParameters &params );

  /// Apply inverse SH linear prediction (decoder side, before inverse 2D transform)
  bool sphericalHarmonicsInvLinearPrediction( PCCPointSetGS &pointCloud, const PCCAdaptationParameters &params );

  // ==================== Inverse Operations ====================

  /// Dequantize positions from int to float
  bool dequantizePositions( const PCCPointSet3 &input, PCCPointSetGS &output, const PCCAdaptationParameters &params );

  /// Dequantize spherical harmonics (with optional YUV->RGB conversion)
  bool dequantizeSphericalHarmonics( const PCCPointSet3            &input,
                                     PCCPointSetGS                 &output,
                                     const PCCAdaptationParameters &params );

  /// Dequantize opacity values
  bool dequantizeOpacities( const PCCPointSet3 &input, PCCPointSetGS &output, const PCCAdaptationParameters &params );

  /// Dequantize scale values
  bool dequantizeScales( const PCCPointSet3 &input, PCCPointSetGS &output, const PCCAdaptationParameters &params );

  /// Dequantize rotation quaternions
  bool dequantizeRotations( const PCCPointSet3 &input, PCCPointSetGS &output, const PCCAdaptationParameters &params );

  // ==================== Spherical Harmonics Reordering ====================

  /**
   * @brief Reorder AC coefficients between interleaved and non-interleaved layouts.
   *
   * Non-interleaved (toInterleaved=false): Partition 1 has R,G,B; Partition 2 has R,G,B, etc.
   *   - sh[0] = DC(R,G,B), sh[1] = AC1(R,G,B), sh[2] = AC2(R,G,B), ...
   *
   * Interleaved (toInterleaved=true): Partitions 1-5 all red, 6-10 all green, 11-15 all blue
   *   - sh[0] = DC(R,G,B), sh[1-5] = AC_R, sh[6-10] = AC_G, sh[11-15] = AC_B
   *
   * @param pointCloud Point cloud to reorder (modified in place)
   * @param toInterleaved If true, converts to interleaved (color-grouped) layout.
   *                      If false, converts to non-interleaved (coefficient-per-partition) layout.
   * @return true on success, false if point cloud has no spherical harmonics
   */
  static bool reorderSphericalHarmonicsAC( PCCPointSetGS &pointCloud, bool toInterleaved );

  /**
   * @brief Reorder AC coefficients between interleaved and non-interleaved layouts.
   *
   * Non-interleaved (toInterleaved=false): Partition 1 has R,G,B; Partition 2 has R,G,B, etc.
   *   - sh[0] = DC(R,G,B), sh[1] = AC1(R,G,B), sh[2] = AC2(R,G,B), ...
   *
   * Interleaved (toInterleaved=true): Partitions 1-5 all red, 6-10 all green, 11-15 all blue
   *   - sh[0] = DC(R,G,B), sh[1-5] = AC_R, sh[6-10] = AC_G, sh[11-15] = AC_B
   *
   * @param pointCloud Point cloud to reorder (modified in place)
   * @param toInterleaved If true, converts to interleaved (color-grouped) layout.
   *                      If false, converts to non-interleaved (coefficient-per-partition) layout.
   * @return true on success, false if point cloud has no spherical harmonics
   */
  static bool reorderSphericalHarmonicsAC( PCCPointSet3 &pointCloud, bool toInterleaved, size_t shCoeffCount );

  static bool reorderSphericalHarmonicsAdaptive( PCCPointSet3                  &pointCloud,
                                                 const PCCAdaptationParameters &params,
                                                 bool                           toInterleaved );
  static bool reorderSphericalHarmonicsAdaptive( PCCPointSetGS                 &pointCloud,
                                                 const PCCAdaptationParameters &params,
                                                 bool                           toInterleaved );

 private:
  // ==================== Helper Functions ====================

  /// Normalize value from [min, max] to [0, 1], with clamping
  static double normalizeToUnit( double value, double min, double max );

  /// Denormalize value from [0, 1] to [min, max]
  static double denormalizeFromUnit( double value, double min, double max );

  /// Quantize a normalized [0, 1] value to integer with given bit depth
  static uint32_t quantizeValue( double normalizedValue, uint32_t bitDepth );

  /// Dequantize integer value back to normalized [0, 1]
  static double dequantizeValue( uint32_t quantizedValue, uint32_t bitDepth );

  /// Canonicalize quaternion (ensure w >= 0, normalize)
  static void canonicalizeQuaternion( float &w, float &x, float &y, float &z );

  /// Convert quaternion [w, x, y, z] to 3x3 rotation matrix
  static void quatToRotMat( const GSRotation &q, PCCMatrix3D &R );

  /// Convert 3x3 rotation matrix to quaternion [w, x, y, z]
  static void rotMatToQuat( const PCCMatrix3D &R, GSRotation &q );

  /// Convert RGB to YCbCr (BT.709)
  static void rgbToYuv( double r, double g, double b, double &y, double &u, double &v );

  /// Convert YCbCr to RGB (BT.709)
  static void yuvToRgb( double y, double u, double v, double &r, double &g, double &b );

  /// Compute bounding box from double point cloud
  static void computeBoundingBox( const PCCPointSetGS   &pointCloud,
                                  std::array<double, 3> &minPoint,
                                  std::array<double, 3> &maxPoint );

  /// Compute min/max range from double vector
  static void computeRange( const std::vector<double> &values, double &minVal, double &maxVal );

  /// Convert logit opacity to linear opacity in-place for all points
  static void logitToLinearOpacity( PCCPointSetGS &pointCloud );

  /// Convert linear opacity to logit opacity in-place for all points
  static void linearToLogitOpacity( PCCPointSetGS &pointCloud );
};

}  // namespace pcc

#endif  // PCC_ADAPTATION_H
