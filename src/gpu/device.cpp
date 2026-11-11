#include "librecam/gpu/device.hpp"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <vector>

namespace librecam::gpu {

namespace {

class HostBuffer final : public Buffer {
  std::vector<float> floats_{};

 public:
  explicit HostBuffer(std::size_t floats) : floats_(floats, 0.0f) {}

  void* data() noexcept override {
    return floats_.data();
  }

  const void* data() const noexcept override {
    return static_cast<const void*>(floats_.data());
  }

  std::size_t size_bytes() const noexcept override {
    return floats_.size() * sizeof(float);
  }
};

// The CPU twin of a backend program: elementwise copy dst[i] <- src[i], refusing
// to scribble outside the dispatched range.
class CopyKernel final : public Kernel {
 public:
  bool dispatch(Buffer& dst, const Buffer& src, std::size_t count) override {
    const std::size_t need = count * sizeof(float);
    if (count == 0 || dst.size_bytes() < need || src.size_bytes() < need) {
      return false;
    }
    auto* d = static_cast<float*>(dst.data());
    const auto* s = static_cast<const float*>(src.data());
    std::copy(s, s + count, d);
    return true;
  }
};

// The CPU reference device allocates blocks itself, so the dispatch window below
// always matches the sizes reported back to callers of allocate().
class CpuDevice : public Device {
 public:
  std::string backend_name() const override {
    return "cpu";
  }
  bool is_cpu() const noexcept override {
    return true;
  }

  std::unique_ptr<Buffer> allocate(const BufferSpec& spec) override {
    if (spec.size_bytes == 0 || spec.size_bytes % sizeof(float) != 0) {
      return nullptr;
    }
    return std::unique_ptr<HostBuffer>(new HostBuffer(spec.size_bytes / sizeof(float)));
  }
  std::unique_ptr<Kernel> load_kernel(const std::string&) override {
    return std::make_unique<CopyKernel>();
  }
  void sync() override {}
};

// The GPU device of the ADR; the headers it needs arrive with its build stage.
class VulkanDevice : public Device {
 public:
  std::string backend_name() const override {
    return "vulkan";
  }
  bool is_cpu() const noexcept override {
    return false;
  }
  std::unique_ptr<Buffer> allocate(const BufferSpec&) override {
    return nullptr;
  }
  std::unique_ptr<Kernel> load_kernel(const std::string&) override {
    return nullptr;
  }
};

// The ADR primary is Vulkan compute; wiring it up requires the matching SPIR-V
// kernels under src/gpu/kernels/ which land in later S06 chunks. Until then this
// function never reports a usable device so every environment exercises the CPU
// reference device - exactly what the unit test suite relies on when CI has no GPU.
bool vulkan_backend_usable() {
  return false;
}

}  // namespace

std::unique_ptr<Device> Device::create(bool prefer_gpu) {
  if (prefer_gpu && vulkan_backend_usable()) {
    try {
      return std::make_unique<VulkanDevice>();
    } catch (...) {
      std::fprintf(stderr, "[gpu] backend failed to start; CPU reference used instead\n");
    }
  }
  return std::make_unique<CpuDevice>();
}

void Device::sync() {}

}  // namespace librecam::gpu
