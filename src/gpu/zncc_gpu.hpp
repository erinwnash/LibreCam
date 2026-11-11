// Vulkan side of the batch ZNCC scan (internal).
#pragma once

#include <vector>

#include "librecam/gpu/kernels.hpp"
#include "vulkan_context.hpp"

namespace librecam::gpu {

/// Run the scan on the GPU. False when the batch is outside what the kernel supports or any step
/// of the dispatch failed.
bool vulkan_zncc_scan(VulkanContext& context, const ZnccScanBatch& batch,
                      std::vector<ZnccScanResult>& out);

}  // namespace librecam::gpu
