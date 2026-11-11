// Compiled compute shaders embedded in the library (generated at build time from kernels/*.comp).
#pragma once

#include <cstddef>
#include <string_view>

namespace librecam::gpu {

struct SpirvModule {
  const unsigned char* bytes = nullptr;
  std::size_t size = 0;
};

/// The named module (the kernel file name without extension), or an empty module.
SpirvModule find_spirv(std::string_view name);

}  // namespace librecam::gpu
