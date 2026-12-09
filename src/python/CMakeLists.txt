# Optional Python module (nanobind, BSD-3). Build with -DLIBRECAM_BUILD_PYTHON=ON in a Release
# configuration; nanobind comes from `pip install nanobind` for the interpreter CMake finds.
find_package(Python 3.9 COMPONENTS Interpreter Development.Module OPTIONAL_COMPONENTS Development.SABIModule REQUIRED)
execute_process(
  COMMAND "${Python_EXECUTABLE}" -m nanobind --cmake_dir
  OUTPUT_VARIABLE NB_CMAKE_DIR OUTPUT_STRIP_TRAILING_WHITESPACE
  RESULT_VARIABLE NB_RESULT)
if(NOT NB_RESULT EQUAL 0)
  message(FATAL_ERROR "nanobind not found for ${Python_EXECUTABLE}; run: python -m pip install nanobind")
endif()
list(APPEND CMAKE_PREFIX_PATH "${NB_CMAKE_DIR}")
find_package(nanobind CONFIG REQUIRED)

# STABLE_ABI: built with Python 3.12 or newer, one module (librecam.abi3.pyd) imports in every Python from 3.12 on, so
# the package does not tie scripts to the build machine's Python. An older interpreter builds a version-specific module.
nanobind_add_module(librecam_python STABLE_ABI module.cpp)
target_link_libraries(librecam_python PRIVATE librecam::core)
# The shot as a Python object (Session) needs the application's Qt-free session library, which is
# built with the GUI configuration (-DLIBRECAM_BUILD_GUI=ON); without it the module has the
# functions only.
if(TARGET librecam_session)
  target_sources(librecam_python PRIVATE session_bindings.cpp)
  target_compile_definitions(librecam_python PRIVATE LIBRECAM_PYTHON_SESSION=1)
  target_link_libraries(librecam_python PRIVATE librecam_session)
  target_include_directories(librecam_python PRIVATE ${CMAKE_SOURCE_DIR}/src/app)
endif()
set_target_properties(librecam_python PROPERTIES OUTPUT_NAME librecam)

# Type stubs travel with the module; tools/api/command_parity.py checks them against module.cpp.
add_custom_command(TARGET librecam_python POST_BUILD
  COMMAND ${CMAKE_COMMAND} -E copy_if_different
          ${CMAKE_CURRENT_SOURCE_DIR}/librecam.pyi $<TARGET_FILE_DIR:librecam_python>/librecam.pyi)

# In the package the module and its stubs sit in bin/, beside the DLLs it imports (Python loads an extension's
# dependencies from the extension's own folder). The script console finds it there and puts bin/ on PYTHONPATH.
install(TARGETS librecam_python LIBRARY DESTINATION bin RUNTIME DESTINATION bin)
install(FILES "${CMAKE_CURRENT_SOURCE_DIR}/librecam.pyi" DESTINATION bin)
