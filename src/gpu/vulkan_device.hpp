// The Vulkan implementation of Device (internal). Without the backend compiled in, or without a
// usable GPU at run time, make_vulkan_device() returns null and callers use the CPU device.
#pragma once

#include <memory>

#include "librecam/gpu/device.hpp"

namespace librecam::gpu {

std::unique_ptr<Device> make_vulkan_device();

}  // namespace librecam::gpu
