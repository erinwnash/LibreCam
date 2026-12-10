find_package(OpenCV CONFIG REQUIRED)

find_package(Eigen3 CONFIG REQUIRED)
find_package(Sophus CONFIG REQUIRED)
find_package(nlohmann_json CONFIG REQUIRED)
find_package(Ceres CONFIG REQUIRED)
# Ceres lists a bare `gflags` target; static vcpkg gflags only defines gflags::gflags_static, so the
# linker would otherwise be handed -lgflags.
if(NOT TARGET gflags AND TARGET gflags::gflags_static)
  add_library(gflags INTERFACE IMPORTED GLOBAL)
  target_link_libraries(gflags INTERFACE gflags::gflags_static)
endif()
find_path(PICOSHA2_INCLUDE_DIR picosha2.h REQUIRED)
find_package(OpenImageIO CONFIG REQUIRED)
find_package(unofficial-sqlite3 CONFIG REQUIRED)
find_package(yaml-cpp CONFIG REQUIRED)
find_package(OpenColorIO CONFIG REQUIRED)

# The lens models, the STMap grid and the lens warp: everything the OFX plugin needs and nothing it
# does not (no OpenImageIO, Ceres, OpenColorIO, SQLite or OpenCV). librecam_core links it in.
add_library(librecam_lens_min STATIC
  geometry.cpp
  lens/brown_conrady.cpp
  lens/anamorphic.cpp
  lens/division.cpp
  lens/fisheye.cpp
  lens/rational.cpp
  lens/smooth_warp.cpp
  lens/tilt_shift.cpp
  lens_model.cpp
  lens_warp.cpp
  stmap.cpp
  provenance.cpp
  prior_validate.cpp
  camera_model.cpp
)
set_target_properties(librecam_lens_min PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(librecam_lens_min PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/..>
)
target_include_directories(librecam_lens_min PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(librecam_lens_min PUBLIC Eigen3::Eigen Sophus::Sophus nlohmann_json::nlohmann_json)
target_compile_features(librecam_lens_min PUBLIC cxx_std_20)

add_library(librecam_core STATIC
  alignment.cpp
  proxy_shapes.cpp
  bad_tracks.cpp
  cache.cpp
  calib_profile.cpp
  constraints.cpp
  covariance.cpp
  database.cpp
  filmback.cpp
  clip_metadata.cpp
  degenerate.cpp
  focal_init.cpp
  global_sfm.cpp
  graph.cpp
  nodes/proxy.cpp
  nodes/read.cpp
  nodes/stabilize.cpp
  nodes/undistort.cpp
  nodes/write.cpp
  gravity.cpp
  gauge.cpp
  identifiability.cpp
  image_source.cpp
  depth_pass.cpp
  depth_align.cpp
  scale_sources.cpp
  scan.cpp
  depth_fusion.cpp
  depth_term.cpp
  lens_block.cpp
  lens_residual.cpp
  lens_stage.cpp
  distortion_adjust.cpp
  untrackable.cpp
  output_guard.cpp
  line_constraint.cpp
  lens/focus_breathing.cpp
  lens_inverse.cpp
  lens_profile.cpp
  loss.cpp
  metadata.cpp
  metrics.cpp
  model_select.cpp
  pipeline.cpp
  pipeline_settings.cpp
  path_check.cpp
  version_up.cpp
  colour_config.cpp
  prior.cpp
  prior_resolve.cpp
  problem.cpp
  proxy.cpp
  project.cpp
  solve_log.cpp
  ml_plugin.cpp
  moving_tracks.cpp
  nodal.cpp
  nonrigid.cpp
  object_group.cpp
  planar_group.cpp
  roto.cpp
  rigid_object.cpp
  deform_object.cpp
  articulated.cpp
  mocap.cpp
  mocap_align.cpp
  mocap_refine.cpp
  mocap_usd.cpp
  world_move.cpp
  focal_confidence.cpp
  rig_export.cpp
  scan_solve.cpp
  path_filter.cpp
  path_edit.cpp
  path_prior.cpp
  photometric.cpp
  reference_stills.cpp
  rig.cpp
  sfm.cpp
  surface.cpp
  solve_profile.cpp
  solver.cpp
  squeeze_detect.cpp
  staging.cpp
  passive_points.cpp
  track_edit.cpp
  track_export.cpp
  track_import.cpp
  tracker.cpp
  two_view.cpp
  version.cpp
  zoom.cpp
  stmap_io.cpp
)
add_library(librecam::core ALIAS librecam_core)
# The OFX plugin is a shared module and links the core in, so the core is position independent.
set_target_properties(librecam_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

target_include_directories(librecam_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/..>
)
target_link_libraries(librecam_core PUBLIC librecam_lens_min Eigen3::Eigen Sophus::Sophus nlohmann_json::nlohmann_json Ceres::ceres OpenImageIO::OpenImageIO)
target_link_libraries(librecam_core PRIVATE unofficial::sqlite3::sqlite3 yaml-cpp::yaml-cpp opencv_core opencv_imgproc opencv_calib3d)
# colour_config.hpp exposes OpenColorIO types, so consumers need its headers too.
target_link_libraries(librecam_core PUBLIC OpenColorIO::OpenColorIO)
target_include_directories(librecam_core PRIVATE ${PICOSHA2_INCLUDE_DIR} ${CMAKE_CURRENT_SOURCE_DIR})
target_compile_features(librecam_core PUBLIC cxx_std_20)
target_compile_definitions(librecam_core PRIVATE LIBRECAM_VERSION="${PROJECT_VERSION}")

# The rig solve differentiates a long chain of matrix products with Ceres jets; unoptimised that is
# slow enough to dominate the debug test run.
set_source_files_properties(rig.cpp PROPERTIES COMPILE_OPTIONS "$<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:-O2>")

# The photometric refinement evaluates a bicubic image sampler thousands of times per iteration;
# unoptimised that dominates the debug test run.
set_source_files_properties(photometric.cpp PROPERTIES COMPILE_OPTIONS "$<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:-O2>")

# LAZ scans (LASzip, Apache-2.0). The port installs a header and a library with no CMake package.
find_path(LASZIP_INCLUDE_DIR laszip/laszip_api.h REQUIRED)
find_library(LASZIP_LIBRARY NAMES laszip laszip3 REQUIRED)
target_include_directories(librecam_core PRIVATE ${LASZIP_INCLUDE_DIR})
target_link_libraries(librecam_core PRIVATE ${LASZIP_LIBRARY})

# E57 scans (libE57Format, BSL-1.0, approved by the owner 2026-12-10; needs Xerces-C, Apache-2.0).
find_package(E57Format CONFIG REQUIRED)
target_link_libraries(librecam_core PRIVATE E57Format)
