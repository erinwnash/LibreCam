// Thin device/buffer/kernel interface over the backend chosen in the GPU ADR
// (ADR 0002: Vulkan compute primary) with a CPU reference device as the fallback
// whenever no compatible GPU can be initialised.
//
// The public surface here is deliberately backend agnostic so no backend type is
// reachable from any installed header of this library.
#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "librecam/gpu/kernels.hpp"

namespace librecam::gpu {

/// Description of one allocation handed to the backend.
struct BufferSpec {
  std::size_t size_bytes{0};  ///< Raw bytes the allocation must provide.
  bool host_visible{true};    ///< Host may map storage back through this buffer.
};

/// An opaque, host visible block of memory owned by a Device.
class Buffer {
 public:
  virtual ~Buffer() = default;

  /// Pointer usable by the dispatching CPU thread while the buffer is mapped.
  virtual void* data() noexcept = 0;
  virtual const void* data() const noexcept = 0;

  /// Byte count reported by allocate().
  virtual std::size_t size_bytes() const noexcept = 0;
};

/// A compiled program runnable on one Device: a SPIR-V module on the GPU backend
/// and the identical scalar routine on the CPU fallback.
class Kernel {
 public:
  virtual ~Kernel() = default;

  /// Move `count` float elements from src into dst: dst[i] <- src[i].
  virtual bool dispatch(Buffer& dst, const Buffer& src, std::size_t count) = 0;
};

/// Top level of the thin interface layer. create() picks the backend per the GPU
/// ADR and never fails: when there is no usable GPU it returns the CPU reference
/// device instead, which is what makes unit testing green on a headless box.
class Device {
 public:
  virtual ~Device() = default;

  /// Select the backend per the GPU ADR, preferring it over nothing.
  static std::unique_ptr<Device> create(bool prefer_gpu = true);

  /// Identifier of the active backend ("cpu" for the reference fallback).
  [[nodiscard]] virtual std::string backend_name() const = 0;
  [[nodiscard]] virtual bool is_cpu() const noexcept = 0;
  /// Human readable device, for benchmark and log output (the GPU's name, or "cpu").
  [[nodiscard]] virtual std::string description() const {
    return backend_name();
  }

  /// Allocate a host visible block whose size is a multiple of sizeof(float).
  [[nodiscard]] virtual std::unique_ptr<Buffer> allocate(const BufferSpec& spec) = 0;

  /// Load the named program for execution on this Device.
  [[nodiscard]] virtual std::unique_ptr<Kernel> load_kernel(const std::string& name) = 0;

  /// Run a whole-pixel ZNCC scan (see ZnccScanBatch). False when this device cannot run it, in
  /// which case the caller uses cpu_zncc_scan.
  virtual bool zncc_scan(const ZnccScanBatch& batch, std::vector<ZnccScanResult>& out);

  /// Run affine KLT iterations (see KltBatch). False when this device cannot run it.
  virtual bool klt_batch(const KltBatch& batch, std::vector<KltBatchResult>& out);

  /// Resample an image through a map (see WarpJob). False when this device cannot run it.
  virtual bool warp_image(const WarpJob& job, std::vector<float>& out);

  virtual void sync();
};

}  // namespace librecam::gpu
