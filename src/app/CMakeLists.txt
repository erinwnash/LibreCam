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

target_include_directories(librecam_workspaces PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
)
target_compile_features(librecam_workspaces PUBLIC cxx_std_20)

add_library(librecam::workspaces ALIAS librecam_workspaces)

add_executable(librecam_gui
    main.cpp
    main_window.cpp
    main_window.hpp
)

target_link_libraries(librecam_gui PRIVATE
    librecam::core
    librecam::jobs
    librecam::workspaces
    Qt6::Core
    Qt6::Gui
    Qt6::Widgets
)
