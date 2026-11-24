# Problem reports (docs/report/README.md): the file a user makes and sends by hand when something goes wrong. Holds
# no pixels, names or paths. Plain C++, no UI: the window application, the report tool and the tests all use it.
find_package(ZLIB REQUIRED)

add_library(librecam_report STATIC
  crash_trace.cpp
  flags.cpp
  flight_recorder.cpp
  probes.cpp
  report.cpp
  score_map.cpp
)
add_library(librecam::report ALIAS librecam_report)
target_include_directories(librecam_report PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(librecam_report PUBLIC librecam::core librecam::track PRIVATE ZLIB::ZLIB)
target_compile_features(librecam_report PUBLIC cxx_std_20)

# The commit the build was configured from, so a report names the exact source. "unknown" outside a git checkout.
find_package(Git QUIET)
set(LIBRECAM_COMMIT "unknown")
if(GIT_FOUND)
  execute_process(COMMAND ${GIT_EXECUTABLE} rev-parse --short=12 HEAD
                  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR} OUTPUT_VARIABLE _commit OUTPUT_STRIP_TRAILING_WHITESPACE
                  RESULT_VARIABLE _commit_result ERROR_QUIET)
  if(_commit_result EQUAL 0 AND _commit)
    set(LIBRECAM_COMMIT "${_commit}")
  endif()
endif()
# Where users send problem reports (shown in the dialog and by librecam-report; LibreCam itself sends nothing).
# A fork sets its own: -DLIBRECAM_REPORT_EMAIL=reports@example.org
set(LIBRECAM_REPORT_EMAIL "ping@hifx.io" CACHE STRING "Address users are told to send problem reports to")
set_source_files_properties(report.cpp PROPERTIES COMPILE_DEFINITIONS
  "LIBRECAM_COMMIT=\"${LIBRECAM_COMMIT}\";LIBRECAM_REPORT_EMAIL=\"${LIBRECAM_REPORT_EMAIL}\"")
if(WIN32)
  target_link_libraries(librecam_report PRIVATE advapi32)  # report.cpp: the processor's name and the Windows build
endif()
