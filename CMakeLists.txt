cmake_minimum_required(VERSION 3.25)

project(LibreCam VERSION 0.0.1 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(LIBRECAM_BUILD_TESTS "Build the unit tests" ON)
option(LIBRECAM_BUILD_SPIKES "Build throwaway spike programs" OFF)
option(LIBRECAM_TIDY "Run clang-tidy bugprone checks (errors) while compiling our own targets" OFF)
option(LIBRECAM_BUILD_PYTHON "Build the nanobind Python module (Release; needs pip install nanobind)" OFF)
option(LIBRECAM_BUILD_FUZZ "Build the libFuzzer harness for the file loaders (clang)" OFF)
option(LIBRECAM_BUILD_GUI "Build the Qt6 desktop GUI application (src/app) and its headless smoke test" ON)
option(LIBRECAM_PROBLEM_REPORTS "Help > Report a Problem and the in-memory flight recorder (on through the alpha; see docs/report/README.md)" ON)

# The core library is static on every platform (src/core/CMakeLists.txt): a Windows DLL exports nothing
# unless told to and the core is far too large to export wholesale. Qt is the only dynamic dependency
# the licence needs. LIBRECAM_CORE_LIBRARY_TYPE is kept for scripts that read it but is not used.
set(LIBRECAM_CORE_LIBRARY_TYPE STATIC CACHE INTERNAL "Type of the librecam_core library (always static)")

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
add_subdirectory(src/report)
add_subdirectory(src/export)
add_subdirectory(src/ofx)
add_subdirectory(src/batch)
add_subdirectory(src/cli)
add_subdirectory(src/validate)

# GPU device/buffer/kernel interface (ADR 0002, chunk S06 06A): the CPU reference
# device is what the build falls back to when no GPU backend can be initialised.
add_subdirectory(src/gpu)

if(LIBRECAM_BUILD_SPIKES)
  add_subdirectory(spikes/solver_scale)
endif()

if(LIBRECAM_BUILD_GUI)
  add_subdirectory(src/app)
endif()

# After the application, so the module can bind its Session when the GUI configuration built it.
if(LIBRECAM_BUILD_PYTHON)
  add_subdirectory(src/python)
endif()

if(LIBRECAM_BUILD_TESTS)
  enable_testing()
  add_subdirectory(tests)
  if(LIBRECAM_BUILD_FUZZ)
    add_subdirectory(tests/fuzz fuzz)
  endif()
endif()
