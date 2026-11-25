# The OFX distortion plugin (15D).
#   librecam_ofx_render  host-free: reads the lens file and warps an image; the tests link it
#   librecam_ofx_layer   the OFX entry points over it (also linked by the fake-host test)
#   LibreCamLens.ofx     the module, laid out as a bundle:
#                        LibreCamLens.ofx.bundle/Contents/<platform>/LibreCamLens.ofx
add_library(librecam_ofx_render STATIC render.cpp)
target_include_directories(librecam_ofx_render PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(librecam_ofx_render PUBLIC librecam_lens_min)
target_compile_features(librecam_ofx_render PUBLIC cxx_std_20)
# Linked into the plugin, a shared module: position-independent like librecam_lens_min.
set_target_properties(librecam_ofx_render PROPERTIES POSITION_INDEPENDENT_CODE ON)

find_package(unofficial-openfx CONFIG REQUIRED)
add_library(librecam_ofx_layer STATIC plugin.cpp params.cpp)
target_include_directories(librecam_ofx_layer PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(librecam_ofx_layer PUBLIC librecam_ofx_render unofficial::openfx::OpenFx)
set_target_properties(librecam_ofx_layer PROPERTIES POSITION_INDEPENDENT_CODE ON)

if(WIN32)
  set(LIBRECAM_OFX_ARCH "Win64")
elseif(APPLE)
  set(LIBRECAM_OFX_ARCH "MacOS")
else()
  set(LIBRECAM_OFX_ARCH "Linux-x86-64")
endif()
set(LIBRECAM_OFX_BUNDLE "${CMAKE_CURRENT_BINARY_DIR}/LibreCamLens.ofx.bundle")

# The module compiles the layer's sources itself: the host looks the entry points up by name, so
# nothing in the module would reference them through a static library and the linker would drop them.
add_library(librecam_ofx MODULE plugin.cpp params.cpp)
target_include_directories(librecam_ofx PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(librecam_ofx PRIVATE librecam_ofx_render unofficial::openfx::OpenFx)
set_target_properties(librecam_ofx PROPERTIES
  OUTPUT_NAME "LibreCamLens"
  PREFIX ""
  SUFFIX ".ofx"
  C_VISIBILITY_PRESET hidden
  CXX_VISIBILITY_PRESET hidden
  VISIBILITY_INLINES_HIDDEN ON
  # The empty generator expression stops multi-config generators (Visual Studio) adding a Release  # folder: hosts look for the module directly in Contents/<platform>.
  LIBRARY_OUTPUT_DIRECTORY "${LIBRECAM_OFX_BUNDLE}/Contents/${LIBRECAM_OFX_ARCH}$<0:>"
  RUNTIME_OUTPUT_DIRECTORY "${LIBRECAM_OFX_BUNDLE}/Contents/${LIBRECAM_OFX_ARCH}$<0:>")
if(NOT MSVC)
  # Self-contained: no libstdc++ or libgcc beside the plugin that the host may have another copy of.
  target_link_options(librecam_ofx PRIVATE -static-libstdc++ -static-libgcc)
  target_link_options(librecam_ofx PRIVATE "LINKER:--exclude-libs,ALL")
endif()

install(DIRECTORY "${LIBRECAM_OFX_BUNDLE}/" DESTINATION "OFX/LibreCamLens.ofx.bundle"
        COMPONENT ofx USE_SOURCE_PERMISSIONS)
