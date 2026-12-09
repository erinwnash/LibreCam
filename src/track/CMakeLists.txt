add_library(librecam_track STATIC
  autotrack.cpp
  corner.cpp
  dense_tracks.cpp
  driver.cpp
  klt.cpp
  marker.cpp
  profile.cpp
  quality.cpp
  roto_track.cpp
  template_update.cpp
  error_gate.cpp
  zncc.cpp
)
add_library(librecam::track ALIAS librecam_track)

target_include_directories(librecam_track PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
find_package(Threads REQUIRED)
target_link_libraries(librecam_track PUBLIC librecam::core Threads::Threads)
target_compile_features(librecam_track PUBLIC cxx_std_20)
