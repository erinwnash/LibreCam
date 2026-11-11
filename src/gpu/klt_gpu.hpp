// Vulkan side of the batch KLT (internal).
#pragma once

#include <vector>

#include "librecam/gpu/kernels.hpp"
#include "vulkan_context.hpp"

namespace librecam::gpu {

/// False when the batch is outside what the kernel supports or any step of the dispatch failed.
bool vulkan_klt_batch(VulkanContext& context, const KltBatch& batch,
                      std::vector<KltBatchResult>& out);

}  // namespace librecam::gpu
