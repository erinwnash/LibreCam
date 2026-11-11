// Undistort and redistort image warps on a Device, driven by the lens models' STMap grids.
#pragma once

#include <vector>

#include "librecam/gpu/device.hpp"
#include "librecam/stmap.hpp"

namespace librecam::gpu {

/// Resample `job.image` through `job.map`. Never fails: a device that cannot run the warp is
/// replaced by its CPU twin. Empty when the job is malformed.
[[nodiscard]] std::vector<float> warp_image(Device& device, const WarpJob& job);

/// Warp an image of `width` x `height` x `channels` through a map built by `build_stmap`. The
/// output has the size of the grid (overscan included).
[[nodiscard]] std::vector<float> warp_with_stmap(Device& device, const float* image, int width,
                                                 int height, int channels, const StmapGrid& grid,
                                                 WarpFilter filter);

}  // namespace librecam::gpu
