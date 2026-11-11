// Vulkan compute context behind the Device interface. Internal: not installed, and nothing in
// the public headers refers to it. The Vulkan loader is opened at run time, so building and
// running without a GPU or an SDK works.
#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <string>

namespace librecam::gpu {

/// One storage buffer handed to a kernel: its contents go to the GPU before the dispatch.
struct KernelInput {
  const void* data = nullptr;
  std::size_t bytes = 0;
};

/// One storage buffer read back after the dispatch.
struct KernelOutput {
  void* data = nullptr;
  std::size_t bytes = 0;
};

class VulkanContext {
 public:
  /// A context on the best compute device, or null when there is no loader, device or driver.
  static std::unique_ptr<VulkanContext> create();
  ~VulkanContext();
  VulkanContext(const VulkanContext&) = delete;
  VulkanContext& operator=(const VulkanContext&) = delete;

  [[nodiscard]] const std::string& device_name() const;

  /// Run the embedded kernel `name`: bindings 0.. are the inputs then the outputs. Blocks until
  /// the outputs are filled. False on any failure (the caller falls back to the CPU twin).
  bool run(const std::string& name, std::span<const KernelInput> inputs,
           std::span<const KernelOutput> outputs, const void* push, std::size_t push_bytes,
           std::uint32_t groups_x, std::uint32_t groups_y = 1);

 private:
  VulkanContext();
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace librecam::gpu
