#include <cstddef>
#include <cstdint>
#include <limits>

#include "librecam/gpu/warp.hpp"
#include "warp_gpu_impl.hpp"

namespace librecam::gpu {

#ifdef LIBRECAM_HAVE_VULKAN
bool vulkan_warp_image(VulkanContext& context, const WarpJob& job, std::vector<float>& out) {
  if (job.image == nullptr || job.map == nullptr || job.width < 1 || job.height < 1 ||
      job.out_width < 1 || job.out_height < 1 || job.channels < 1 || job.channels > 4) {
    return false;
  }
  const auto sized = [](int a, int b, int c) {
    return std::size_t{static_cast<unsigned>(a)} * std::size_t{static_cast<unsigned>(b)} *
           std::size_t{static_cast<unsigned>(c)};
  };
  out.assign(sized(job.out_width, job.out_height, job.channels), 0.0F);
  const std::int32_t push[6] = {job.width,      job.height,
                                job.channels,   job.out_width,
                                job.out_height, static_cast<std::int32_t>(job.filter)};
  const KernelInput inputs[2] = {
      {job.image, sized(job.width, job.height, job.channels) * sizeof(float)},
      {job.map, sized(job.out_width, job.out_height, 2) * sizeof(float)}};
  const KernelOutput outputs[1] = {{out.data(), out.size() * sizeof(float)}};
  return context.run("warp", inputs, outputs, push, sizeof(push),
                     static_cast<std::uint32_t>((job.out_width + 7) / 8),
                     static_cast<std::uint32_t>((job.out_height + 7) / 8));
}
#endif

std::vector<float> warp_image(Device& device, const WarpJob& job) {
  std::vector<float> out;
  if (device.warp_image(job, out)) {
    return out;
  }
  out.clear();
  if (!cpu_warp_image(job, out)) {
    out.clear();
  }
  return out;
}

std::vector<float> warp_with_stmap(Device& device, const float* image, int width, int height,
                                   int channels, const StmapGrid& grid, WarpFilter filter) {
  const std::size_t pixels = std::size_t{static_cast<unsigned>(grid.width)} *
                             std::size_t{static_cast<unsigned>(grid.height)};
  std::vector<float> uv(pixels * 2);
  for (std::size_t p = 0; p < pixels; ++p) {
    // The A channel marks valid entries; invalid ones carry NaN already.
    const bool valid = grid.rgba[4 * p + 3] > 0.5F;
    uv[2 * p] = valid ? grid.rgba[4 * p] : std::numeric_limits<float>::quiet_NaN();
    uv[2 * p + 1] = valid ? grid.rgba[4 * p + 1] : std::numeric_limits<float>::quiet_NaN();
  }
  WarpJob job;
  job.image = image;
  job.width = width;
  job.height = height;
  job.channels = channels;
  job.map = uv.data();
  job.out_width = grid.width;
  job.out_height = grid.height;
  job.filter = filter;
  return warp_image(device, job);
}

}  // namespace librecam::gpu
