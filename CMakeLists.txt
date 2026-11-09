cmake_minimum_required(VERSION 3.25)

project(LibreCam VERSION 0.0.1 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(LIBRECAM_BUILD_TESTS "Build the unit tests" ON)
option(LIBRECAM_BUILD_SPIKES "Build throwaway spike programs" OFF)
option(LIBRECAM_BUILD_PYTHON "Build the nanobind Python module (Release; needs pip install nanobind)" OFF)

add_subdirectory(src/core)
add_subdirectory(src/cli)
add_subdirectory(src/validate)

if(LIBRECAM_BUILD_SPIKES)
  add_subdirectory(spikes/solver_scale)
endif()

if(LIBRECAM_BUILD_PYTHON)
  add_subdirectory(src/python)
endif()

if(LIBRECAM_BUILD_TESTS)
  enable_testing()
  add_subdirectory(tests)
endif()
