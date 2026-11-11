#include "librecam/gpu/device.hpp"

#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "vulkan_device.hpp"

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
  bool zncc_scan(const ZnccScanBatch& batch, std::vector<ZnccScanResult>& out) override {
    return cpu_zncc_scan(batch, out);
  }
  bool klt_batch(const KltBatch& batch, std::vector<KltBatchResult>& out) override {
    return cpu_klt_batch(batch, out);
  }
  bool warp_image(const WarpJob& job, std::vector<float>& out) override {
    return cpu_warp_image(job, out);
  }
  void sync() override {}
};

}  // namespace

std::unique_ptr<Device> Device::create(bool prefer_gpu) {
  const char* forced = std::getenv("LIBRECAM_GPU");
  const bool cpu_only = forced != nullptr && std::string(forced) == "cpu";
  if (prefer_gpu && !cpu_only) {
    if (std::unique_ptr<Device> gpu = make_vulkan_device()) {
      return gpu;
    }
  }
  return std::make_unique<CpuDevice>();
}

bool Device::zncc_scan(const ZnccScanBatch&, std::vector<ZnccScanResult>&) {
  return false;
}

bool Device::klt_batch(const KltBatch&, std::vector<KltBatchResult>&) {
  return false;
}

bool Device::warp_image(const WarpJob&, std::vector<float>&) {
  return false;
}

void Device::sync() {}

}  // namespace librecam::gpu
