# Qt6 desktop application (chunk S08 08A - GUI application skeleton).
#
# librecam::core is consumed dynamically here and, for the GUI configuration, built as a shared library,
# matching the LGPL compliance route: Qt modules and the core library are linked by imported targets and
# shipped as shared libraries with notices in THIRD_PARTY_NOTICES.md.

find_package(Qt6 REQUIRED COMPONENTS Core Gui Widgets)

add_executable(librecam_gui
    main.cpp
    main_window.cpp
    main_window.hpp
)

target_link_libraries(librecam_gui PRIVATE
    librecam::core
    Qt6::Core
    Qt6::Gui
    Qt6::Widgets
)
