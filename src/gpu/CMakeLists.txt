# librecam GPU module: a thin device/buffer/kernel interface over the backend selected by
# ADR 0002 (Vulkan compute), with a CPU reference device as the guaranteed fallback. Every
# kernel has a CPU twin (cpu_kernels.cpp) that the parity tests compare against.
option(LIBRECAM_GPU_VULKAN "Build the Vulkan compute backend (needs glslc)" ON)
find_program(LIBRECAM_GLSLC NAMES glslc)

set(LIBRECAM_GPU_KERNELS zncc klt warp)

add_library(librecam_gpu STATIC
    device.cpp
    cpu_kernels.cpp
    zncc_gpu.cpp
    scheduler.cpp
    klt_gpu.cpp
    warp_gpu.cpp
)

if(LIBRECAM_GPU_VULKAN AND LIBRECAM_GLSLC)
  set(spv_dir ${CMAKE_CURRENT_BINARY_DIR}/spv)
  set(spv_files "")
  foreach(kernel IN LISTS LIBRECAM_GPU_KERNELS)
    add_custom_command(
      OUTPUT ${spv_dir}/${kernel}.spv
      COMMAND ${CMAKE_COMMAND} -E make_directory ${spv_dir}
      COMMAND ${LIBRECAM_GLSLC} -fshader-stage=compute -O
              ${CMAKE_CURRENT_SOURCE_DIR}/kernels/${kernel}.comp -o ${spv_dir}/${kernel}.spv
      DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/kernels/${kernel}.comp
      COMMENT "glslc ${kernel}.comp")
    list(APPEND spv_files ${spv_dir}/${kernel}.spv)
  endforeach()
  string(REPLACE ";" "\;" kernel_names "${LIBRECAM_GPU_KERNELS}")
  add_custom_command(
    OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/spirv_data.cpp
    COMMAND ${CMAKE_COMMAND} -DOUT=${CMAKE_CURRENT_BINARY_DIR}/spirv_data.cpp
            "-DNAMES=${kernel_names}" -DDIR=${spv_dir}
            -P ${PROJECT_SOURCE_DIR}/cmake/embed_spirv.cmake
    DEPENDS ${spv_files} ${PROJECT_SOURCE_DIR}/cmake/embed_spirv.cmake
    COMMENT "Embedding SPIR-V")
  target_sources(librecam_gpu PRIVATE
      vulkan_context.cpp
      vulkan_device.cpp
      ${CMAKE_CURRENT_BINARY_DIR}/spirv_data.cpp)
  target_include_directories(librecam_gpu PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
  target_include_directories(librecam_gpu SYSTEM PRIVATE
      ${PROJECT_SOURCE_DIR}/third_party/vulkan-headers)
  target_compile_definitions(librecam_gpu PRIVATE LIBRECAM_HAVE_VULKAN=1)
  target_link_libraries(librecam_gpu PRIVATE ${CMAKE_DL_LIBS})
  set(LIBRECAM_GPU_HAS_VULKAN ON PARENT_SCOPE)
else()
  target_sources(librecam_gpu PRIVATE vulkan_device_stub.cpp)
  target_include_directories(librecam_gpu PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
  set(LIBRECAM_GPU_HAS_VULKAN OFF PARENT_SCOPE)
endif()

target_include_directories(librecam_gpu PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_compile_features(librecam_gpu PUBLIC cxx_std_20)
target_link_libraries(librecam_gpu PUBLIC librecam::track librecam::core)

add_library(librecam::gpu ALIAS librecam_gpu)

find_package(nlohmann_json CONFIG REQUIRED)
add_executable(librecam-gpu-bench bench_main.cpp)
target_link_libraries(librecam-gpu-bench PRIVATE librecam::gpu nlohmann_json::nlohmann_json)
