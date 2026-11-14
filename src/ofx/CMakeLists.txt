# The OFX distortion plugin (15D). `librecam_ofx_render` is host-free and is what the tests link;
# the plugin itself is added below once the OFX layer exists.
add_library(librecam_ofx_render STATIC render.cpp)
target_include_directories(librecam_ofx_render PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(librecam_ofx_render PUBLIC librecam::core)
target_compile_features(librecam_ofx_render PUBLIC cxx_std_20)
