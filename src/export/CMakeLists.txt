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
  proxy_mesh_io.cpp
  usd.cpp
  ${CMAKE_SOURCE_DIR}/third_party/ufbx/ufbx.c
)
add_library(librecam::exporters ALIAS librecam_export)

target_include_directories(librecam_export PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(librecam_export PUBLIC librecam::core)
# ufbx (MIT, third_party/ufbx) reads FBX proxies; its header is C.
target_include_directories(librecam_export PRIVATE ${CMAKE_SOURCE_DIR}/third_party/ufbx)
set_source_files_properties(${CMAKE_SOURCE_DIR}/third_party/ufbx/ufbx.c PROPERTIES LANGUAGE C)
target_compile_features(librecam_export PUBLIC cxx_std_20)

find_package(Alembic CONFIG REQUIRED)
target_link_libraries(librecam_export PUBLIC Alembic::Alembic)
