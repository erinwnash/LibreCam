cmake_minimum_required(VERSION 3.25)

project(LibreCam VERSION 0.0.1 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(LIBRECAM_BUILD_TESTS "Build the unit tests" ON)
option(LIBRECAM_BUILD_SPIKES "Build throwaway spike programs" OFF)
option(LIBRECAM_TIDY "Run clang-tidy bugprone checks (errors) while compiling our own targets" OFF)
option(LIBRECAM_BUILD_PYTHON "Build the nanobind Python module (Release; needs pip install nanobind)" OFF)

if(LIBRECAM_TIDY)
  find_program(LIBRECAM_CLANG_TIDY NAMES clang-tidy)
  if(LIBRECAM_CLANG_TIDY)
    # Only the checks that find defects gate the build; the full set in .clang-tidy (style,
    # modernize, naming) is swept at sprint boundaries, see docs/coding-standards.md.
    set(CMAKE_CXX_CLANG_TIDY ${LIBRECAM_CLANG_TIDY} --quiet "--checks=-*,bugprone-*,-bugprone-easily-swappable-parameters"
        "--warnings-as-errors=bugprone-*")
  else()
    message(WARNING "LIBRECAM_TIDY is ON but clang-tidy was not found; checks are skipped")
  endif()
endif()

add_subdirectory(src/core)
add_subdirectory(src/calib)
add_subdirectory(src/track)
add_subdirectory(src/cli)
add_subdirectory(src/validate)

# GPU device/buffer/kernel interface (ADR 0002, chunk S06 06A): the CPU reference
# device is what the build falls back to when no GPU backend can be initialised.
add_subdirectory(src/gpu)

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
