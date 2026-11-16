# GPU support

The compute kernels (ZNCC scan, affine KLT, image warp) run on a GPU through **Vulkan compute**,
with a CPU twin for each that is the guaranteed fallback and the reference the parity tests compare
against (ADR 0002).

| Hardware | How | Status |
|---|---|---|
| NVIDIA | Vulkan, from the driver (no CUDA toolkit needed) | built and measured (RTX 3080 Ti) |
| AMD, Intel | Vulkan, from the driver | same code path, not measured |
| Apple silicon | Vulkan on Metal through MoltenVK (Apache-2.0): the loader looks for `libvulkan.1.dylib` or `libMoltenVK.dylib` and enables the portability extensions | written, **not built or run** (no Mac available yet) |
| Anything else | CPU reference | always works |

`librecam gpu` prints the device in use. `LIBRECAM_GPU=cpu` forces the CPU; `LIBRECAM_GPU=any` also
allows a software Vulkan device.

## Building

Shaders are compiled with `glslc` and embedded as SPIR-V. `glslc` comes from vcpkg (`shaderc`, a
host dependency in `vcpkg.json`); if none is found the build uses the CPU device only.

## Measured (RTX 3080 Ti vs one machine's CPU, `librecam-gpu-bench`)

| Work | CPU /s | GPU /s |
|---|---|---|
| ZNCC scan alone | 2,300 | 206,000 |
| ZNCC with host work (patterns, sub-pixel refine) | 1,235 | 8,940 |
| Affine KLT | 6,300 | 18,600 |

The host work around each batch is run on all threads; it was the limit, not the device.

## Not done

* The auto-tracker does not use the device yet. Its driver tracks one feature at a time through the
  frames (template update, KLT refinement, occlusion pickup); using the device needs a
  frame-by-frame batched version of that loop, held to the same accuracy gates.
* A native CUDA backend: Vulkan already runs on NVIDIA; CUDA would be a second backend behind the
  same `Device` interface if the numbers ever call for it.
* Apple: build and parity-test under MoltenVK on a Mac.
