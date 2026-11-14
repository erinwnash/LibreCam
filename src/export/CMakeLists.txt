add_library(librecam_export STATIC
  alembic.cpp
  blender.cpp
  chan.cpp
  dcc.cpp
  exporter.cpp
  houdini.cpp
  json_csv.cpp
  lens_export.cpp
  maya.cpp
  nuke.cpp
  usd.cpp
)
add_library(librecam::exporters ALIAS librecam_export)

target_include_directories(librecam_export PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(librecam_export PUBLIC librecam::core)
target_compile_features(librecam_export PUBLIC cxx_std_20)

find_package(Alembic CONFIG REQUIRED)
target_link_libraries(librecam_export PUBLIC Alembic::Alembic)
