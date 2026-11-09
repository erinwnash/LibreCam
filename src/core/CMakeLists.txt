add_library(librecam_core STATIC
  version.cpp
)
add_library(librecam::core ALIAS librecam_core)

target_include_directories(librecam_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_compile_features(librecam_core PUBLIC cxx_std_20)
target_compile_definitions(librecam_core PRIVATE LIBRECAM_VERSION="${PROJECT_VERSION}")
