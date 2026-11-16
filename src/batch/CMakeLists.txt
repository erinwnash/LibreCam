# Run files for batch tracking (JSON and XML): parsing, defaults, paths, and the command-line arguments
# a job stands for. Qt-free; the `librecam batch` command and the tests use it.
find_package(expat CONFIG REQUIRED)

add_library(librecam_batch STATIC job_file.cpp)
add_library(librecam::batch ALIAS librecam_batch)

target_include_directories(librecam_batch PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(librecam_batch PUBLIC librecam::core PRIVATE expat::expat)
target_compile_features(librecam_batch PUBLIC cxx_std_20)
