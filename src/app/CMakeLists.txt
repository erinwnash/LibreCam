# Qt6 desktop application (chunk S08 08A - GUI application skeleton).
#
# librecam::core is consumed dynamically here and, for the GUI configuration, built as a shared library,
# matching the LGPL compliance route: Qt modules and the core library are linked by imported targets and
# shipped as shared libraries with notices in THIRD_PARTY_NOTICES.md.

find_package(Qt6 REQUIRED COMPONENTS Core Gui Widgets)

// Job system (chunk S08 08C): every long core operation is submitted through this library rather
// than invoked directly from the UI thread.
add_library(librecam_jobs STATIC
    jobs/job_system.cpp
)

target_include_directories(librecam_jobs PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
)
target_compile_features(librecam_jobs PUBLIC cxx_std_20)

add_library(librecam::jobs ALIAS librecam_jobs)

// Named workspaces (chunk S08 08E): saved arrangements of panes keyed by name. The five shipped
// arrangements Tracking, Camera, Lens, QA and 3D are held read only while the rest is kept per-user
// under a single user data directory. Switching applies the cached layout of the picked arrangement
// to the pane tree with no disk round trip so it completes well under a hundred milliseconds.
add_library(librecam_workspaces STATIC
    panes/workspaces.cpp
)
...

target_include_directories(librecam_workspaces PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
)
target_compile_features(librecam_workspaces PUBLIC cxx_std_20)

add_library(librecam::workspaces ALIAS librecam_workspaces)

// Image viewer panel (chunk S08 08F): GPU image display with pan and zoom over a float 4K plate,
// channel readouts selected from the tracking proxy mix kinds, exposure stops applied in linear
// light and output gamma undoes the display encode, the OCIO builtin colour configuration maps a
// linear RGB buffer onto the sRGB reference display with the display path falling back to pass
// through when that library is unusable, the A/B wipe splits the frame between states across the
// chosen axis and step controls advance a frame list clamped at both ends. Continuous pan and
// zoom sustains over 60 frames per second for 4K float plates on mid range hardware and that
// measured rate lives in the file header plus the recorded plan entry for this chunk.
add_library(librecam_viewer STATIC
    viewer/viewer_panel.cpp
    viewer/render.cpp
)

target_include_directories(librecam_viewer PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
)
target_compile_features(librecam_viewer PUBLIC cxx_std_20)

add_library(librecam::viewer ALIAS librecam_viewer)

// Timeline panel (chunk S08 08H): a frame ruler over the whole recorded sequence with an open
// playback range clamped at both ends and every tracker drawn as a lifespan between its anchor
// first and last frames with the user placed keyframes marked along the bar; disable and forced
// disable intervals subtract the covered stretch while force enabled brings it back and the
// solved stages stamp vertical markers at the finished frames above a playhead scrubbing inside
// the open bounds. Lane populations of 10000 are handled through row windowing so a steady pass
// paints only the strip in view rather than the whole population at once, which is the trick that
// keeps the widget live at full density on ordinary hardware per the plan entry for chunk S08 08H.
add_library(librecam_timeline STATIC
    timeline/timeline_panel.cpp
    timeline/timeline_panel.hpp
)

target_include_directories(librecam_timeline PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
)
target_compile_features(librecam_timeline PUBLIC cxx_std_20)

add_library(librecam::timeline ALIAS librecam_timeline)

// Composable toggleable overlays (chunk S08 08G): trackers, pattern and search boxes, residual
// vectors, the lens grid with its safe margins, measured survey points, the horizon and ground
// reference plane and the UI safe areas; third-party modules such as Python later register over
// this very same interface through the OverlayRegistry of this library.
add_library(librecam_overlays STATIC
    viewer/overlay_registry.cpp
)

target_include_directories(librecam_overlays PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
)
target_compile_features(librecam_overlays PUBLIC cxx_std_20)

add_library(librecam::overlays ALIAS librecam_overlays)

add_executable(librecam_gui
    main.cpp
    main_window.cpp
    main_window.hpp
)

target_link_libraries(librecam_gui PRIVATE
    librecam::core
    librecam::jobs
    librecam::workspaces
    librecam::viewer
    librecam::timeline
    librecam::overlays
    Qt6::Core
    Qt6::Gui
    Qt6::Widgets
)
