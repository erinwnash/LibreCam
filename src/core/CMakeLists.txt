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

add_library(librecam_core STATIC
  alignment.cpp
  bad_tracks.cpp
  cache.cpp
  calib_profile.cpp
  camera_model.cpp
  constraints.cpp
  covariance.cpp
  database.cpp
  filmback.cpp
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
  geometry.cpp
  identifiability.cpp
  image_source.cpp
  lens_block.cpp
  lens_residual.cpp
  lens_stage.cpp
  lens_warp.cpp
  line_constraint.cpp
  lens/brown_conrady.cpp
  lens/anamorphic.cpp
  lens/division.cpp
  lens/focus_breathing.cpp
  lens/fisheye.cpp
  lens/rational.cpp
  lens/smooth_warp.cpp
  lens/tilt_shift.cpp
  lens_inverse.cpp
  lens_profile.cpp
  lens_model.cpp
  loss.cpp
  metadata.cpp
  metrics.cpp
  model_select.cpp
  pipeline.cpp
  prior.cpp
  prior_resolve.cpp
  problem.cpp
  provenance.cpp
  proxy.cpp
  project.cpp
  solve_log.cpp
  nodal.cpp
  nonrigid.cpp
  object_group.cpp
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
  track_export.cpp
  tracker.cpp
  two_view.cpp
  version.cpp
  zoom.cpp
  stmap.cpp
)
add_library(librecam::core ALIAS librecam_core)

target_include_directories(librecam_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/..>
)
target_link_libraries(librecam_core PUBLIC Eigen3::Eigen Sophus::Sophus nlohmann_json::nlohmann_json Ceres::ceres OpenImageIO::OpenImageIO)
target_link_libraries(librecam_core PRIVATE unofficial::sqlite3::sqlite3 yaml-cpp::yaml-cpp OpenColorIO::OpenColorIO opencv_core opencv_calib3d)
target_include_directories(librecam_core PRIVATE ${PICOSHA2_INCLUDE_DIR} ${CMAKE_CURRENT_SOURCE_DIR})
target_compile_features(librecam_core PUBLIC cxx_std_20)
target_compile_definitions(librecam_core PRIVATE LIBRECAM_VERSION="${PROJECT_VERSION}")

# The rig solve differentiates a long chain of matrix products with Ceres jets; unoptimised that is
# slow enough to dominate the debug test run.
set_source_files_properties(rig.cpp PROPERTIES COMPILE_OPTIONS "$<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:-O2>")

# The photometric refinement evaluates a bicubic image sampler thousands of times per iteration;
# unoptimised that dominates the debug test run.
set_source_files_properties(photometric.cpp PROPERTIES COMPILE_OPTIONS "$<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:-O2>")
