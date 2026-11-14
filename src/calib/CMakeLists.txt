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

# A plumbing check over a folder of real checkerboard images: detection and calibration, printed as JSON.
find_package(OpenImageIO CONFIG REQUIRED)
add_executable(librecam-grid-check grid_check.cpp)
target_link_libraries(librecam-grid-check PRIVATE librecam::calib OpenImageIO::OpenImageIO)

install(TARGETS librecam-grid-check RUNTIME DESTINATION bin)
if(NOT WIN32)
  set_target_properties(librecam-grid-check PROPERTIES INSTALL_RPATH "$ORIGIN/../lib")
endif()
