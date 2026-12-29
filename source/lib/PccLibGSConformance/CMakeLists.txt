cmake_minimum_required(VERSION 3.5)

get_filename_component(MYNAME ${CMAKE_CURRENT_LIST_DIR} NAME)
project(${MYNAME} C CXX)

file(GLOB SRC include/*.h source/*.cpp)
add_library(${MYNAME} ${LINKER} ${SRC})
target_include_directories(
  ${MYNAME}
  PUBLIC include ${CMAKE_SOURCE_DIR}/source/lib/PccLibConformance/include
         ${CMAKE_SOURCE_DIR}/source/lib/PccLibCommon/include
         ${CMAKE_SOURCE_DIR}/source/lib/PccLibBitstreamCommon/include)
target_include_directories(
  ${MYNAME}
  PRIVATE ${CMAKE_SOURCE_DIR}/source/lib/PccLibGSEncoder/include
          ${CMAKE_SOURCE_DIR}/source/lib/PccLibVideoEncoder/include
          ${CMAKE_SOURCE_DIR}/source/lib/PccLibAdaptation/include)
target_link_libraries(${MYNAME} PccLibConformance PccLibCommon
                      PccLibBitstreamCommon PccLibAdaptation)
set_target_properties(${MYNAME} PROPERTIES LINKER_LANGUAGE CXX)
