find_package(OpenCV 4.4 REQUIRED COMPONENTS core imgproc features2d calib3d highgui imgcodecs)
find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(Boost REQUIRED COMPONENTS serialization)
find_package(OpenSSL REQUIRED)
find_package(Threads REQUIRED)

function(add_bundled_pangolin)
  # These settings apply only while configuring the vendored Pangolin project.
  set(CMAKE_POLICY_DEFAULT_CMP0077 NEW)
  set(BUILD_SHARED_LIBS OFF)
  set(BUILD_TESTS OFF)
  set(BUILD_TOOLS OFF)
  set(BUILD_EXAMPLES OFF)
  set(BUILD_EXTERN_GLEW OFF)
  set(BUILD_EXTERN_LIBPNG OFF)
  set(BUILD_EXTERN_LIBJPEG OFF)
  set(BUILD_PANGOLIN_VIDEO OFF)
  set(BUILD_PANGOLIN_PYTHON OFF)
  set(BUILD_PANGOLIN_LIBOPENEXR OFF)
  set(BUILD_PANGOLIN_LIBTIFF OFF)
  set(BUILD_PANGOLIN_TOON OFF)
  set(EXPORT_Pangolin OFF)
  add_subdirectory(third_party/pangolin pangolin EXCLUDE_FROM_ALL)
endfunction()

add_bundled_pangolin()

set(orb_source "${CMAKE_CURRENT_SOURCE_DIR}/orb_slam3")
set(orb_generated "${CMAKE_CURRENT_BINARY_DIR}/generated")
configure_file("${orb_source}/Thirdparty/g2o/config.h.in"
  "${orb_generated}/orb_slam3_g2o_config.h")

file(GLOB g2o_sources CONFIGURE_DEPENDS
  "${orb_source}/Thirdparty/g2o/g2o/core/*.cpp"
  "${orb_source}/Thirdparty/g2o/g2o/stuff/*.cpp"
  "${orb_source}/Thirdparty/g2o/g2o/stuff/*.c"
  "${orb_source}/Thirdparty/g2o/g2o/types/*.cpp")
# Match the source selection of the upstream g2o target.
list(FILTER g2o_sources EXCLUDE REGEX "/(optimization_algorithm_dogleg|sparse_block_matrix_test|se3mat)\\.cpp$")
file(GLOB dbow_sources CONFIGURE_DEPENDS
  "${orb_source}/Thirdparty/DBoW2/DBoW2/*.cpp"
  "${orb_source}/Thirdparty/DBoW2/DUtils/*.cpp")
file(GLOB core_sources CONFIGURE_DEPENDS
  "${orb_source}/src/*.cc" "${orb_source}/src/*.cpp" "${orb_source}/src/CameraModels/*.cpp")

add_library(orb_slam3_g2o STATIC ${g2o_sources})
target_compile_definitions(orb_slam3_g2o PRIVATE UNIX)
target_include_directories(orb_slam3_g2o PUBLIC "${orb_generated}")
target_link_libraries(orb_slam3_g2o PUBLIC Eigen3::Eigen)

add_library(orb_slam3_dbow2 STATIC ${dbow_sources})
target_link_libraries(orb_slam3_dbow2 PUBLIC ${OpenCV_LIBS})

add_library(orb_slam3_core STATIC ${core_sources})
target_include_directories(orb_slam3_core SYSTEM PUBLIC
  "${orb_source}" "${orb_source}/include" "${orb_source}/include/CameraModels"
  "${orb_source}/Thirdparty/Sophus")
target_link_libraries(orb_slam3_core PUBLIC orb_slam3_g2o orb_slam3_dbow2 pangolin Eigen3::Eigen
  ${OpenCV_LIBS} Boost::serialization OpenSSL::Crypto Threads::Threads)
target_compile_options(orb_slam3_core PRIVATE -Wno-deprecated-declarations)

set(vocabulary_archive "${orb_source}/Vocabulary/ORBvoc.txt.tar.gz")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${vocabulary_archive}")
file(SHA256 "${vocabulary_archive}" vocabulary_sha)
set(vocabulary_dir "${CMAKE_CURRENT_BINARY_DIR}/vocabulary/${vocabulary_sha}")
set(orb_vocabulary "${vocabulary_dir}/ORBvoc.txt")
if(NOT EXISTS "${orb_vocabulary}")
  file(ARCHIVE_EXTRACT INPUT "${vocabulary_archive}" DESTINATION "${vocabulary_dir}/extract"
    PATTERNS "ORBvoc.txt")
  file(RENAME "${vocabulary_dir}/extract/ORBvoc.txt" "${orb_vocabulary}")
endif()
