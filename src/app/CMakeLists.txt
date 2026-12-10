# Qt6 desktop application (chunk S08 08A - GUI application skeleton) and the Qt-free logic behind it.
#
# librecam::core is consumed dynamically here and, for the GUI configuration, built as a shared
# library, matching the LGPL compliance route: Qt modules and the core library are linked by imported
# targets and shipped as shared libraries with notices in THIRD_PARTY_NOTICES.md.
#
# Everything except main.cpp and main_window.* is plain C++ with no Qt, so the unit tests link it
# directly; only the librecam_gui executable needs Qt.

find_package(Qt6 REQUIRED COMPONENTS Core Gui Widgets)
include(${CMAKE_CURRENT_SOURCE_DIR}/live/qt_network.cmake)

function(librecam_app_library name alias)
  add_library(${name} STATIC ${ARGN})
  target_include_directories(${name} PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>)
  target_compile_features(${name} PUBLIC cxx_std_20)
  target_link_libraries(${name} PUBLIC librecam::core)
  add_library(librecam::${alias} ALIAS ${name})
endfunction()

# 08C: every long core operation is submitted through the job system, never run on the UI thread.
librecam_app_library(librecam_jobs jobs jobs/job_system.cpp)

# 08D/08E: the pane tree and the named workspaces (saved pane arrangements).
librecam_app_library(librecam_panes panes panes/pane_manager.cpp panes/panel_registry.cpp panes/workspaces.cpp)

# 08B: design tokens and the dark theme.
librecam_app_library(librecam_theme theme theme/theme.cpp)

# 08F: image viewer panel: pan and zoom, channel readouts, exposure, A/B wipe.
find_package(OpenColorIO CONFIG REQUIRED)
librecam_app_library(librecam_viewer viewer viewer/viewer_panel.cpp viewer/render.cpp viewer/display_transform.cpp viewer/view_transform.cpp)
target_link_libraries(librecam_viewer PRIVATE OpenColorIO::OpenColorIO)

# 08H/09E: timeline panel and keyframe/range editing.
librecam_app_library(librecam_timeline timeline timeline/timeline_panel.cpp timeline/key_edit.cpp)
target_link_libraries(librecam_timeline PUBLIC librecam::track librecam::jobs librecam::model librecam::tracking)

# 08G: composable overlays and their registry.
librecam_app_library(librecam_overlays overlays viewer/overlay_registry.cpp)

# 08I: the shared selection and the command stack of project edits.
librecam_app_library(librecam_model model model/selection.cpp model/undo.cpp)

# 08J: Python panel, overlay and tool host; script editor.
# 11I: node plugins register graph nodes with parameter schemas and image ops, errors contained.
librecam_app_library(librecam_python_host python_host python/panel_host.cpp python/node_plugins.cpp)

# 08K: properties panel framework.
librecam_app_library(librecam_props props props/properties_panel.cpp)

# 09A/09B/09C/09D/09F/09G/09H/09M/09N: tracker creation and editing tool; tracker list panel; track actions; autotrack panel; proxy panel; pattern viewer; track health; range gating; export action.
librecam_app_library(librecam_tracking tracking tracking/tracker_tool.cpp tracking/tracker_list.cpp tracking/track_actions.cpp tracking/autotrack_panel.cpp tracking/proxy_panel.cpp tracking/pattern_viewer.cpp tracking/track_health.cpp tracking/range_gating.cpp tracking/export_action.cpp)
set_source_files_properties(tracking/proxy_panel.cpp PROPERTIES COMPILE_OPTIONS "-O3")
target_link_libraries(librecam_tracking PUBLIC librecam::track librecam::jobs librecam::model librecam::overlays librecam::panes librecam::viewer)

# 09I: real-time playback and frame cache UI.
librecam_app_library(librecam_playback playback playback/playback.cpp playback/frame_store.cpp playback/undistort_cache.cpp)
target_link_libraries(librecam_playback PUBLIC librecam::model librecam::theme)

# 09J: command registry, shortcut bindings, and palette.
librecam_app_library(librecam_commands commands commands/command_registry.cpp)

# Live connection: the JSON-RPC protocol scripts and AI assistants (MCP, tools/live) drive the open window with.
librecam_app_library(librecam_live live live/live_dispatch.cpp)
target_link_libraries(librecam_commands PUBLIC librecam::core)
target_compile_definitions(librecam_commands PRIVATE LIBRECAM_SOURCE_DIR="${PROJECT_SOURCE_DIR}")

# 09K: project open/save, recents, crash-safe autosave with recovery.
librecam_app_library(librecam_project project project/project_actions.cpp)
target_link_libraries(librecam_project PUBLIC librecam::core librecam::model)

# 10A: camera setup panel: filmback, focal/angle, pixel aspect, lens centre, lens models.
# 13B: rig panel: create rigs, link cameras and trackers, side by side with synced playback and selection.
librecam_app_library(librecam_camera camera camera/camera_panel.cpp camera/rig_panel.cpp)
target_link_libraries(librecam_camera PUBLIC librecam::core librecam::props librecam::model)

# 10B: solve controls and live progress: one-key solve, live cost curve, stop at any time and keep best, precision control, fine-tuning cycles.
librecam_app_library(librecam_solve solve solve/solve_actions.cpp solve/progress_panel.cpp)
target_link_libraries(librecam_solve PUBLIC librecam::core librecam::jobs librecam::model librecam::panes librecam::props)

# 10C: deviation browser: worst-first list and per-frame, per-tracker deviation curves; rubber-band select outliers; clicking jumps viewer to the offending frame.
# 10F: solve health report: RMS, parallax distribution, depth uncertainty, degenerate warnings with plain-language advice.
# 10G: uncertainty ellipses in 2D and 3D: optional overlays for point and camera uncertainty.
librecam_app_library(librecam_qa qa qa/deviation_browser.cpp qa/health_panel.cpp qa/uncertainty_overlay.cpp)
target_link_libraries(librecam_qa PUBLIC librecam::core librecam::model librecam::solve librecam::tracking librecam::panes librecam::viewer)

# 10D: general curve editor for camera path, focal, distortion, tracker curves: select, drag, smooth, filter, overlay deviation.
# 10H: focal and distortion curves over time: zoom and distortion curves with edit, filter and lock for zoom shots.
# 10I: postfilter strengths with deviation readout, edit-then-restore-consistency actions, stabilising points.
librecam_app_library(librecam_curves curves curves/curve_editor.cpp curves/lens_curves.cpp curves/path_tools.cpp)
target_link_libraries(librecam_curves PUBLIC librecam::core librecam::model librecam::solve librecam::tracking librecam::panes librecam::viewer librecam::qa)

# 10E: 3D viewport and point cloud: camera path, frustum, points coloured by deviation (uncertainty optional), ground plane, dummies, selection tools synced with the shared selection.
# 10J: alignment and survey UI: ground, origin, scale from points, survey point entry/weights, dummy placement.
# 10K: preview render with dummy geometry and grid overlay, exported as image sequence.
librecam_app_library(librecam_view3d view3d view3d/view3d.cpp view3d/alignment_tools.cpp view3d/preview.cpp view3d/manipulator.cpp)
set_source_files_properties(view3d/view3d.cpp PROPERTIES COMPILE_OPTIONS "-O3")
target_link_libraries(librecam_view3d PUBLIC librecam::core librecam::model librecam::panes librecam::viewer librecam::qa)

# Plate session: open a sequence, track, solve from the tracks alone, markers per frame. The window drives this.
librecam_app_library(librecam_session session session/session.cpp session/session_deform.cpp
  session/session_world.cpp session/session_depth.cpp session/session_focal.cpp session/session_rig.cpp session/session_scan.cpp session/session_mocap.cpp)
target_link_libraries(librecam_session PUBLIC librecam::track librecam::exporters)

# 11C: node graph editor model: create, connect, select, copy/paste, inspect, previews, undo, layout save.
# 11H: stabilisation preview and export from the solved path, through the stabilize node.
# 11D: tracking reads a chosen graph output; graph changes prompt before dropping track results.
librecam_app_library(librecam_graph graph graph/graph_editor.cpp graph/tracking_bridge.cpp graph/stabilise_panel.cpp)

# 11E: lens calibration UI model: virtual grid with nuisance transforms, centre and main distortion handles, straight lines, grid detection, live residual.
# 11G: calibration wizard: metadata, database, self-calibrate, grid suggestion; every step skippable.
# 11F: lens and sensor database browser: search, apply as prior, save own profile, export for submission.
librecam_app_library(librecam_lens lens lens/lens_panel.cpp lens/grid_tool.cpp lens/db_browser.cpp lens/wizard.cpp)
target_link_libraries(librecam_lens PUBLIC librecam::core librecam::calib)

add_executable(librecam_gui
  main.cpp
  live/live_server.cpp
  live/live_server.hpp
  main_window_live.cpp
  main_window_ml.cpp
  main_window_scan.cpp
  main_window_roto.cpp
  main_window_deform.cpp
  main_window_depth.cpp
  main_window_mocap.cpp
  frame_prefetcher.cpp
  frame_prefetcher.hpp
  main_window.cpp
  main_window.hpp
  value_undo.cpp
  value_undo.hpp
  plate_view.cpp
  group_outline.cpp
  group_outline.hpp
  quality_strip.cpp
  quality_strip.hpp
  plate_view.hpp
  roto_overlay.cpp
  roto_overlay.hpp
  scene_view.cpp
  scene_view.hpp
  track_panel.cpp
  track_panel.hpp
  track_timeline.cpp
  track_timeline.hpp
  error_panel.cpp
  error_panel.hpp
  world_panel.cpp
  world_panel.hpp
  shortcut_settings.cpp
  shortcut_settings.hpp
  command_palette.cpp
  command_palette.hpp
  curve_window.cpp
  curve_window.hpp
  lens_window.cpp
  lens_window.hpp
  script_console.cpp
  script_console.hpp
  romav2_bridge.cpp
  romav2_bridge.hpp
  extra_tools.cpp
  extra_tools.hpp
  export_panel.cpp
  export_panel.hpp
  group_timeline.cpp
  group_timeline.hpp
  solve_panel.cpp
  distortion_panel.cpp
  sensor_catalog.cpp
  spin_nudge.cpp
  spin_nudge.hpp
  solve_panel.hpp
  distortion_panel.hpp
  workflow_panel.cpp
  workflow_panel.hpp
  report/report_dialog.cpp
  report/report_dialog.hpp
)

# The icon, a tracking marker (tools/icons/make_icon.py draws every size): in the executable on Windows, and
# as a Qt resource for the window icon everywhere.
if(WIN32)
  target_sources(librecam_gui PRIVATE resources/librecam.rc)
endif()
qt_add_resources(librecam_gui "librecam_icon" PREFIX "/icons" BASE resources
  FILES resources/librecam_16.png resources/librecam_24.png resources/librecam_32.png resources/librecam_48.png
        resources/librecam_64.png resources/librecam_128.png resources/librecam_256.png)

# The crash handler (Qt-free, so the tests can crash a child process on purpose and read what it wrote).
librecam_app_library(librecam_crash_report crash_report crash_report.cpp)
if(WIN32)
  target_link_libraries(librecam_crash_report PUBLIC dbghelp)  # symbolised crash stacks
endif()
target_link_libraries(librecam_gui PRIVATE librecam::crash_report)

if(NOT WIN32)
  # crash_report.cpp (macOS, Linux): backtrace_symbols names only exported functions, so export them all.
  set_target_properties(librecam_gui PROPERTIES ENABLE_EXPORTS ON)
endif()
if(LIBRECAM_PROBLEM_REPORTS)
  target_compile_definitions(librecam_gui PRIVATE LIBRECAM_PROBLEM_REPORTS=1)
endif()

if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  target_link_directories(librecam_gui PRIVATE ${CMAKE_BINARY_DIR}/vcpkg_installed/x64-linux/debug/lib)
endif()

target_link_libraries(librecam_gui PRIVATE
  librecam::core
  librecam::jobs
  librecam::panes
  librecam::theme
  librecam::viewer
  librecam::timeline
  librecam::model
  librecam::overlays
  librecam::python_host
  librecam::props
  librecam::tracking
  librecam::playback
  librecam::commands
  librecam::project
  librecam::camera
  librecam::solve
  librecam::qa
  librecam::curves
  librecam::view3d
  librecam::session
  librecam::lens
  librecam::graph
  librecam::report_session
  librecam::live
  Qt6::Core
  Qt6::Gui
  Qt6::Widgets
  Qt6::Network
)

# A developer build finds tools/romav2/librecam_romav2.py in the source tree; a package has it in bin/romav2.
target_compile_definitions(librecam_gui PRIVATE LIBRECAM_SOURCE_DIR="${PROJECT_SOURCE_DIR}")
# "Track with RoMaV2" is switched off for now (owner's direction, 2026-12-10): the code is built and tested, but the
# window does not offer it and the package does not carry its bridge script. -DLIBRECAM_ENABLE_ROMAV2=ON brings it back.
option(LIBRECAM_ENABLE_ROMAV2 "Offer Track with RoMaV2 and package its bridge script" OFF)
target_compile_definitions(librecam_gui PRIVATE LIBRECAM_ROMAV2=$<BOOL:${LIBRECAM_ENABLE_ROMAV2}>)

# Qt adds GCC-only compile flags that clang-tidy rejects; the Qt-free libraries above stay checked.
set_target_properties(librecam_gui PROPERTIES CXX_CLANG_TIDY "" AUTOMOC ON)

# Windows: put the Qt DLLs and platform plugin next to the executable when Qt comes from an installer
# or from vcpkg (vcpkg's own app-local step covers the second; running this too is harmless).
if(WIN32)
  find_program(LIBRECAM_WINDEPLOYQT NAMES windeployqt windeployqt6
    HINTS "${Qt6_DIR}/../../../bin" "${Qt6_DIR}/../../../tools/Qt6/bin" "${Qt6_DIR}/../../tools/Qt6/bin"
          "${Qt6_DIR}/../../../debug/tools/Qt6/bin")
  if(LIBRECAM_WINDEPLOYQT)
    add_custom_command(TARGET librecam_gui POST_BUILD
      COMMAND "${LIBRECAM_WINDEPLOYQT}" --no-translations --no-system-d3d-compiler --no-opengl-sw
              "$<TARGET_FILE:librecam_gui>"
      COMMENT "Deploying Qt next to librecam_gui")
  else()
    message(STATUS "windeployqt not found; relying on vcpkg app-local deployment of Qt")
  endif()
endif()

# Installation: what a package contains. `cmake --install <build> --prefix <stage>` gives the layout
# packaging/windows/installer.nsi and packaging/linux/appimage.sh turn into an installer or an AppImage.
include(GNUInstallDirs)
install(TARGETS librecam_gui RUNTIME DESTINATION bin)
# The RoMaV2 bridge script only: RoMaV2, torch and the weights are the user's own install (docs/user/romav2.md).
# Scripts and AI assistants: the live connection's client, the MCP server (window or --headless) and its agent rules.
install(FILES "${PROJECT_SOURCE_DIR}/tools/live/librecam_live.py" "${PROJECT_SOURCE_DIR}/tools/live/librecam_mcp.py"
              "${PROJECT_SOURCE_DIR}/tools/live/librecam_agent.py" "${PROJECT_SOURCE_DIR}/tools/live/agent_instructions.md"
        DESTINATION bin/live)
install(DIRECTORY "${PROJECT_SOURCE_DIR}/tools/live/templates" DESTINATION bin/live)
if(LIBRECAM_ENABLE_ROMAV2)
  install(FILES "${PROJECT_SOURCE_DIR}/tools/romav2/librecam_romav2.py" DESTINATION bin/romav2)
endif()
# The converter from NumPy body-capture output to a LibreCam mocap clip (docs/user/mocap.md); needs NumPy in the
# Python that runs it.
install(FILES "${PROJECT_SOURCE_DIR}/tools/mocap/npz_to_librecam.py" "${PROJECT_SOURCE_DIR}/tools/mocap/make_demo_shot.py"
        DESTINATION bin/mocap)
if(NOT WIN32)
  set_target_properties(librecam_gui PROPERTIES INSTALL_RPATH "$ORIGIN/../lib")
endif()
if(WIN32)
  # The DLLs vcpkg and windeployqt put beside the executable, plugin folders included. Not the DirectX
  # shader compiler windeployqt adds for Qt's Direct3D 12 path: the GUI is Qt Widgets and never loads it,
  # and dxil.dll is under Microsoft's own licence. Qt Network is shipped for the live connection (a localhost
  # socket the person turns on for scripts and AI assistants), but not the plugins that only its other uses need
  # (TUIO touch, network information, TLS): LibreCam opens no outside connections and ships no OpenSSL.
  install(DIRECTORY "$<TARGET_FILE_DIR:librecam_gui>/" DESTINATION bin FILES_MATCHING PATTERN "*.dll"
          PATTERN "dxcompiler.dll" EXCLUDE PATTERN "dxil.dll" EXCLUDE
          PATTERN "generic" EXCLUDE PATTERN "networkinformation" EXCLUDE PATTERN "tls" EXCLUDE)
  # The Visual C++ runtime beside the executables, so the zip runs on a PC without Microsoft's redistributable
  # installed (Microsoft's Distributable Code terms allow this app-local copy; owner sign-off in
  # THIRD_PARTY_NOTICES.md). Only the DLLs the shipped binaries import.
  if(MSVC)
    set(CMAKE_INSTALL_SYSTEM_RUNTIME_LIBS_SKIP TRUE)
    include(InstallRequiredSystemLibraries)
    set(librecam_crt "")
    foreach(dll IN LISTS CMAKE_INSTALL_SYSTEM_RUNTIME_LIBS)
      get_filename_component(dll_name "${dll}" NAME)
      string(TOLOWER "${dll_name}" dll_name)
      if(dll_name MATCHES "^(vcruntime140|vcruntime140_1|msvcp140|msvcp140_1|msvcp140_2|concrt140)\\.dll$")
        list(APPEND librecam_crt "${dll}")
      endif()
    endforeach()
    install(PROGRAMS ${librecam_crt} DESTINATION bin)
  endif()
  # What to run, at the top of the unzipped folder.
  install(FILES "${PROJECT_SOURCE_DIR}/packaging/windows/README.txt" DESTINATION .)
endif()
install(FILES "${PROJECT_SOURCE_DIR}/LICENSE" "${PROJECT_SOURCE_DIR}/THIRD_PARTY_NOTICES.md"
              "${PROJECT_SOURCE_DIR}/docs/user/librecam-user-guide.html"
        DESTINATION share/doc/librecam)
# The sensor and lens database: the program finds share/librecam/sensors (and lenses beside it) next to bin.
install(DIRECTORY "${PROJECT_SOURCE_DIR}/data/sensors" "${PROJECT_SOURCE_DIR}/data/lenses"
        DESTINATION share/librecam)
# Help > User Guide opens the installed copy; a build that is not installed falls back to the source tree's.
target_compile_definitions(librecam_gui PRIVATE LIBRECAM_GUIDE_SOURCE="${PROJECT_SOURCE_DIR}/docs/user/librecam-user-guide.html")

# Problem reports from the command line: make (on the user's machine), inspect, replay (on ours). docs/report/README.md.
librecam_app_library(librecam_report_session report_session report/report_session.cpp)
target_link_libraries(librecam_report_session PUBLIC librecam::session librecam::report)
add_executable(librecam_report_tool report_tool/main.cpp)
set_target_properties(librecam_report_tool PROPERTIES OUTPUT_NAME librecam-report)
target_link_libraries(librecam_report_tool PRIVATE librecam::report_session)
install(TARGETS librecam_report_tool RUNTIME DESTINATION bin)
if(NOT WIN32)
  set_target_properties(librecam_report_tool PROPERTIES INSTALL_RPATH "$ORIGIN/../lib")
endif()
