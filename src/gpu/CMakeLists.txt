# librecam GPU module: a thin device/buffer/kernel interface over the backend
# selected by ADR 0002, with a CPU reference device as the guaranteed fallback.
add_library(librecam_gpu STATIC
    device.cpp
)

target_include_directories(librecam_gpu PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_compile_features(librecam_gpu PUBLIC cxx_std_20)

add_library(librecam::gpu ALIAS librecam_gpu)
