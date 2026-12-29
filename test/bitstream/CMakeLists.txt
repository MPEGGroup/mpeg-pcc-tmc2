add_executable(test_gs_sh_mapping gs_sh_mapping.cpp)
target_include_directories(
  test_gs_sh_mapping
  PRIVATE ${CMAKE_SOURCE_DIR}/source/lib/PccLibBitstreamCommon/include
          ${CMAKE_SOURCE_DIR}/source/lib/PccLibBitstreamReader/include
          ${CMAKE_SOURCE_DIR}/source/lib/PccLibBitstreamWriter/include)
target_link_libraries(test_gs_sh_mapping PRIVATE PccLibBitstreamReader
                                                 PccLibBitstreamWriter)

add_test(NAME gs_sh_mapping COMMAND test_gs_sh_mapping)
foreach(
  mode IN
  ITEMS zero-reader
        zero-writer
        reserved-writer
        reserved-truncated
        reserved-length-truncated
        reserved-length-overflow
        bands-recgs
        bands-general
        channels-limit
        channels-multiple
        shared-empty-reader
        shared-empty-writer)
  add_test(
    NAME gs_sh_mapping_${mode}
    COMMAND ${CMAKE_COMMAND} -DPROGRAM=$<TARGET_FILE:test_gs_sh_mapping>
            -DMODE=${mode} -P ${CMAKE_CURRENT_SOURCE_DIR}/check_invalid.cmake)
endforeach()
set_tests_properties(gs_sh_mapping PROPERTIES TIMEOUT 10)

add_executable(test_vui_syntax vui_syntax.cpp)
target_include_directories(
  test_vui_syntax
  PRIVATE ${CMAKE_SOURCE_DIR}/source/lib/PccLibCommon/include
          ${CMAKE_SOURCE_DIR}/source/lib/PccLibBitstreamCommon/include
          ${CMAKE_SOURCE_DIR}/source/lib/PccLibBitstreamReader/include
          ${CMAKE_SOURCE_DIR}/source/lib/PccLibBitstreamWriter/include
          ${CMAKE_SOURCE_DIR}/source/lib/PccLibAdaptation/include
          ${CMAKE_SOURCE_DIR}/source/lib/PccLibVideoEncoder/include
          ${CMAKE_SOURCE_DIR}/source/lib/PccLibGSEncoder/include)
target_link_libraries(
  test_vui_syntax PRIVATE PccLibGSEncoder PccLibBitstreamReader
                          PccLibBitstreamWriter)
add_test(NAME vui_syntax COMMAND test_vui_syntax)
foreach(mode IN
        ITEMS hrd-duration-reader hrd-duration-writer hrd-cab-reader
              hrd-cab-writer hrd-missing-nal-writer hrd-missing-acl-writer)
  add_test(
    NAME vui_${mode}
    COMMAND ${CMAKE_COMMAND} -DPROGRAM=$<TARGET_FILE:test_vui_syntax>
            -DMODE=${mode} -P ${CMAKE_CURRENT_SOURCE_DIR}/check_invalid.cmake)
endforeach()

if(USE_HMLIB_VIDEO_CODEC AND HM_VERSION MATCHES "^HM-18\\.0")
  find_package(
    Python3
    COMPONENTS Interpreter
    REQUIRED)
  add_executable(test_hm_sei_init hm_sei_init.cpp)
  target_include_directories(
    test_hm_sei_init
    PRIVATE ${CMAKE_SOURCE_DIR}/source/lib/PccLibCommon/include
            ${CMAKE_SOURCE_DIR}/source/lib/PccLibBitstreamCommon/include
            ${CMAKE_SOURCE_DIR}/source/lib/PccLibVideoEncoder/include
            ${HM_LIB_SOURCE_DIR})
  target_link_libraries(test_hm_sei_init PRIVATE PccLibVideoEncoder)
  add_test(NAME hm_sei_init
           COMMAND test_hm_sei_init
                   ${CMAKE_SOURCE_DIR}/cfg/gs4/hm-main10/gs-main10-geometry.cfg)
  add_test(
    NAME hm_unrequested_sei
    COMMAND
      ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/hm_unrequested_sei.py
      $<TARGET_FILE:PccAppVideoEncoder>
      ${CMAKE_SOURCE_DIR}/cfg/gs4/hm-main10/gs-main10-geometry.cfg)
  set_tests_properties(hm_unrequested_sei PROPERTIES TIMEOUT 120)
endif()

add_executable(test_gs_sh_point_set gs_sh_point_set.cpp)
target_include_directories(
  test_gs_sh_point_set
  PRIVATE ${CMAKE_SOURCE_DIR}/source/lib/PccLibCommon/include
          ${CMAKE_SOURCE_DIR}/source/lib/PccLibBitstreamCommon/include
          ${CMAKE_SOURCE_DIR}/source/lib/PccLibAdaptation/include
          ${CMAKE_SOURCE_DIR}/source/lib/PccLibDecoder/include)
target_link_libraries(test_gs_sh_point_set
                      PRIVATE PccLibDecoder PccLibAdaptation PccLibCommon)
add_test(NAME gs_sh_point_set COMMAND test_gs_sh_point_set)
add_test(NAME gs_adaptive_sh_pruning COMMAND test_gs_sh_point_set
                                             adaptive-sh-pruning)
add_test(NAME gs_sh_reduction_ungrouped COMMAND test_gs_sh_point_set
                                                reduction-ungrouped)
add_test(NAME gs_packed_regions COMMAND test_gs_sh_point_set packed-regions)
add_test(NAME gs_adaptive_nonuniform_sh COMMAND test_gs_sh_point_set
                                                adaptive-nonuniform-sh)
add_test(NAME gs_conformance_dequantization COMMAND test_gs_sh_point_set
                                                    conformance-dequantization)
add_test(NAME gs_sh_prediction_residual COMMAND test_gs_sh_point_set
                                                prediction-residual)

add_executable(test_gs_opacity_dequantization gs_opacity_dequantization.cpp)
target_include_directories(
  test_gs_opacity_dequantization
  PRIVATE ${CMAKE_SOURCE_DIR}/source/lib/PccLibCommon/include
          ${CMAKE_SOURCE_DIR}/source/lib/PccLibBitstreamCommon/include
          ${CMAKE_SOURCE_DIR}/source/lib/PccLibAdaptation/include)
target_link_libraries(test_gs_opacity_dequantization PRIVATE PccLibAdaptation
                                                             PccLibCommon)
add_test(NAME gs_opacity_dequantization COMMAND test_gs_opacity_dequantization)

add_executable(test_gs_geometry_segment gs_geometry_segment.cpp)
target_include_directories(
  test_gs_geometry_segment
  PRIVATE ${CMAKE_SOURCE_DIR}/source/lib/PccLibCommon/include
          ${CMAKE_SOURCE_DIR}/source/lib/PccLibBitstreamCommon/include
          ${CMAKE_SOURCE_DIR}/source/lib/PccLibBitstreamReader/include
          ${CMAKE_SOURCE_DIR}/source/lib/PccLibBitstreamWriter/include
          ${CMAKE_SOURCE_DIR}/source/lib/PccLibAdaptation/include
          ${CMAKE_SOURCE_DIR}/source/lib/PccLibVideoEncoder/include
          ${CMAKE_SOURCE_DIR}/source/lib/PccLibGSEncoder/include)
target_link_libraries(test_gs_geometry_segment PRIVATE PccLibGSEncoder
                                                       PccLibBitstreamReader)
add_test(NAME gs_geometry_segment COMMAND test_gs_geometry_segment)

add_executable(test_gs_rotation_ranges gs_rotation_ranges.cpp)
target_include_directories(
  test_gs_rotation_ranges
  PRIVATE ${CMAKE_SOURCE_DIR}/source/lib/PccLibCommon/include
          ${CMAKE_SOURCE_DIR}/source/lib/PccLibBitstreamCommon/include
          ${CMAKE_SOURCE_DIR}/source/lib/PccLibBitstreamReader/include
          ${CMAKE_SOURCE_DIR}/source/lib/PccLibBitstreamWriter/include
          ${CMAKE_SOURCE_DIR}/source/lib/PccLibAdaptation/include
          ${CMAKE_SOURCE_DIR}/source/lib/PccLibVideoEncoder/include
          ${CMAKE_SOURCE_DIR}/source/lib/PccLibGSEncoder/include)
target_link_libraries(test_gs_rotation_ranges PRIVATE PccLibGSEncoder
                                                      PccLibBitstreamReader)
add_test(NAME gs_rotation_ranges COMMAND test_gs_rotation_ranges)

add_executable(test_gs_sh_packing gs_sh_packing.cpp)
target_include_directories(
  test_gs_sh_packing
  PRIVATE ${CMAKE_SOURCE_DIR}/source/lib/PccLibCommon/include
          ${CMAKE_SOURCE_DIR}/source/lib/PccLibBitstreamCommon/include
          ${CMAKE_SOURCE_DIR}/source/lib/PccLibBitstreamReader/include
          ${CMAKE_SOURCE_DIR}/source/lib/PccLibBitstreamWriter/include
          ${CMAKE_SOURCE_DIR}/source/lib/PccLibAdaptation/include
          ${CMAKE_SOURCE_DIR}/source/lib/PccLibVideoEncoder/include
          ${CMAKE_SOURCE_DIR}/source/lib/PccLibGSEncoder/include)
target_link_libraries(test_gs_sh_packing PRIVATE PccLibGSEncoder
                                                 PccLibBitstreamReader)
add_test(NAME gs_sh_packing COMMAND test_gs_sh_packing)

add_executable(test_gs_ptl gs_ptl.cpp)
target_include_directories(
  test_gs_ptl
  PRIVATE ${CMAKE_SOURCE_DIR}/source/lib/PccLibGSConformance/include
          ${CMAKE_SOURCE_DIR}/source/lib/PccLibConformance/include
          ${CMAKE_SOURCE_DIR}/source/lib/PccLibCommon/include
          ${CMAKE_SOURCE_DIR}/source/lib/PccLibBitstreamCommon/include)
target_link_libraries(test_gs_ptl PRIVATE PccLibGSConformance)
add_test(NAME gs_ptl COMMAND test_gs_ptl)

add_executable(test_decoded_hash_bytes decoded_hash_bytes.cpp)
target_include_directories(
  test_decoded_hash_bytes
  PRIVATE ${CMAKE_SOURCE_DIR}/source/lib/PccLibCommon/include
          ${CMAKE_SOURCE_DIR}/source/lib/PccLibBitstreamCommon/include)
target_link_libraries(test_decoded_hash_bytes PRIVATE PccLibCommon)
add_test(NAME decoded_hash_bytes COMMAND test_decoded_hash_bytes)

add_executable(test_point_set_checksum point_set_checksum.cpp)
target_include_directories(
  test_point_set_checksum
  PRIVATE ${CMAKE_SOURCE_DIR}/source/lib/PccLibCommon/include
          ${CMAKE_SOURCE_DIR}/source/lib/PccLibBitstreamCommon/include)
target_link_libraries(test_point_set_checksum PRIVATE PccLibCommon)
add_test(NAME point_set_checksum COMMAND test_point_set_checksum)
