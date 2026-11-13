# Coverage-guided fuzzing of the file loaders. Clang only; enable with -DLIBRECAM_BUILD_FUZZ=ON.
if(NOT CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  message(FATAL_ERROR "LIBRECAM_BUILD_FUZZ needs clang (libFuzzer)")
endif()

add_executable(librecam_loaders_fuzz project_fuzz.cpp)
target_link_libraries(librecam_loaders_fuzz PRIVATE librecam::core)
target_compile_options(librecam_loaders_fuzz PRIVATE -fsanitize=fuzzer-no-link,address,undefined -g)
target_link_options(librecam_loaders_fuzz PRIVATE -fsanitize=fuzzer,address,undefined)
