#include <catch2/catch_test_macros.hpp>
#include <cstddef>
#include <librecam/gpu/device.hpp>
#include <string>

TEST_CASE("[device] CPU fallback device is created when no GPU is usable", "[device]") {
  auto device = librecam::gpu::Device::create(/*prefer_gpu=*/false);
  REQUIRE(device != nullptr);
  REQUIRE(device->is_cpu());
  REQUIRE(device->backend_name() == std::string("cpu"));

  // With a GPU preferred, creation still never fails: a GPU if one starts, else the CPU device.
  auto preferred = librecam::gpu::Device::create();
  REQUIRE(preferred != nullptr);
  INFO("selected backend: " + preferred->backend_name());
  CHECK(preferred->is_cpu() == (preferred->backend_name() == std::string("cpu")));
}

TEST_CASE("[device] Elementwise copy round trips on the CPU reference device", "[device]") {
  auto device = librecam::gpu::Device::create(/*prefer_gpu=*/false);
  REQUIRE(device->is_cpu());

  const std::size_t n = 16;
  librecam::gpu::BufferSpec spec{n * sizeof(float), true};
  auto input = device->allocate(spec);
  auto output = device->allocate(spec);
  REQUIRE(input != nullptr);
  REQUIRE(output != nullptr);

  float* in = static_cast<float*>(input->data());
  float* out = static_cast<float*>(output->data());
  for (std::size_t i = 0; i < n; ++i) {
    in[i] = static_cast<float>(i) * 0.5f;
  }

  auto kernel = device->load_kernel("elementwise");
  REQUIRE(kernel != nullptr);
  REQUIRE(kernel->dispatch(*output, *input, n));

  const float* got = static_cast<const float*>(output->data());
  for (std::size_t i = 0; i < n; ++i) {
    CHECK(got[i] == in[i]);
  }
}

TEST_CASE("[device] Dispatches refuse mismatched or undersized buffers", "[device]") {
  auto device = librecam::gpu::Device::create(/*prefer_gpu=*/false);
  REQUIRE(device->is_cpu());

  librecam::gpu::BufferSpec full{8u * sizeof(float), true};
  auto big_in = device->allocate(full);
  auto big_out = device->allocate(full);
  REQUIRE(big_in != nullptr);
  REQUIRE(big_out != nullptr);

  auto kernel = device->load_kernel("copy");

  // A buffer holding one float must not serve a dispatch of 4 floats.
  librecam::gpu::BufferSpec tiny{sizeof(float), true};
  auto small = device->allocate(tiny);
  REQUIRE(small != nullptr);
  REQUIRE_FALSE(kernel->dispatch(*small, *big_in, 4));

  // Zero length is a no-op failure rather than a silent write.
  REQUIRE_FALSE(kernel->dispatch(*big_out, *big_in, 0));
}
