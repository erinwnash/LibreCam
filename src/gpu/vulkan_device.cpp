#include "vulkan_device.hpp"

#include <mutex>
#include <string>
#include <utility>

#include "klt_gpu.hpp"
#include "vulkan_context.hpp"
#include "warp_gpu_impl.hpp"
#include "zncc_gpu.hpp"

namespace librecam::gpu {

namespace {

// Generic buffers and the CPU twins of operations the GPU does not run stay on the host device;
// batch operations go to the GPU and fall back to the twin when a dispatch fails.
class VulkanDevice final : public Device {
 public:
  explicit VulkanDevice(std::unique_ptr<VulkanContext> context)
      : context_(std::move(context)), host_(Device::create(false)) {}

  std::string backend_name() const override {
    return "vulkan";
  }
  bool is_cpu() const noexcept override {
    return false;
  }
  std::string description() const override {
    return "vulkan: " + context_->device_name();
  }
  std::unique_ptr<Buffer> allocate(const BufferSpec& spec) override {
    return host_->allocate(spec);
  }
  std::unique_ptr<Kernel> load_kernel(const std::string& name) override {
    return host_->load_kernel(name);
  }
  bool zncc_scan(const ZnccScanBatch& batch, std::vector<ZnccScanResult>& out) override {
    const std::scoped_lock lock(mutex_);
    return vulkan_zncc_scan(*context_, batch, out) || host_->zncc_scan(batch, out);
  }
  bool klt_batch(const KltBatch& batch, std::vector<KltBatchResult>& out) override {
    const std::scoped_lock lock(mutex_);
    return vulkan_klt_batch(*context_, batch, out) || host_->klt_batch(batch, out);
  }
  bool warp_image(const WarpJob& job, std::vector<float>& out) override {
    const std::scoped_lock lock(mutex_);
    return vulkan_warp_image(*context_, job, out) || host_->warp_image(job, out);
  }
  void sync() override {}

 private:
  std::mutex mutex_;
  std::unique_ptr<VulkanContext> context_;
  std::unique_ptr<Device> host_;
};

}  // namespace

std::unique_ptr<Device> make_vulkan_device() {
  std::unique_ptr<VulkanContext> context = VulkanContext::create();
  if (!context) {
    return nullptr;
  }
  return std::make_unique<VulkanDevice>(std::move(context));
}

}  // namespace librecam::gpu
