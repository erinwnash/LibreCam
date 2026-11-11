find_package(OpenCV CONFIG REQUIRED)

add_library(librecam_calib STATIC
  grid_calib.cpp
  pool.cpp
)
add_library(librecam::calib ALIAS librecam_calib)

target_include_directories(librecam_calib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/..>
)
target_link_libraries(librecam_calib PUBLIC librecam::core)
target_link_libraries(librecam_calib PRIVATE opencv_core opencv_imgproc opencv_calib3d opencv_objdetect)
target_compile_features(librecam_calib PUBLIC cxx_std_20)
