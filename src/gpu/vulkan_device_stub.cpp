// Built when the Vulkan backend is not (no glslc, or LIBRECAM_GPU_VULKAN=OFF): CPU only.
#include "vulkan_device.hpp"

namespace librecam::gpu {

std::unique_ptr<Device> make_vulkan_device() {
  return nullptr;
}

}  // namespace librecam::gpu
