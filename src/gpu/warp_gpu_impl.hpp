// Vulkan side of the image warp (internal).
#pragma once

#include <vector>

#include "librecam/gpu/kernels.hpp"
#include "vulkan_context.hpp"

namespace librecam::gpu {

/// False when the job is outside what the kernel supports or any step of the dispatch failed.
bool vulkan_warp_image(VulkanContext& context, const WarpJob& job, std::vector<float>& out);

}  // namespace librecam::gpu
