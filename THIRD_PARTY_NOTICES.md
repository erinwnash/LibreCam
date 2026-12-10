# Third-party notices

Record every third-party library, dataset or asset: name, version, licence (verified), source URL, how used.

`python tools/legal/audit_licences.py` checks this file: every licence must be recognised and allowed (GPL, AGPL, non-commercial and unknown fail), every weak-copyleft library (LGPL, MPL) needs an approval line in the decisions table below, and every dependency in `vcpkg.json` must be listed.

| Name | Version | Licence | Source | Use |
|---|---|---|---|---|
| Catch2 | 3.x (vcpkg) | BSL-1.0 | https://github.com/catchorg/Catch2 | Unit test framework (test-only) |
| Eigen | 5.0.1 (vcpkg) | MPL-2.0 (verified in vcpkg port metadata) | https://eigen.tuxfamily.org | Linear algebra; used unmodified, header-only |
| Sophus | 1.24.6 (vcpkg) | MIT (verified in vcpkg port metadata) | https://github.com/strasdat/Sophus | Lie group poses (SE3/SO3) |
| vcpkg | 2026-10-29 tool | MIT | https://github.com/microsoft/vcpkg | Dependency manager (build tool only, not shipped) |
| nlohmann/json | 3.12.0 (vcpkg) | MIT (verified in vcpkg port metadata) | https://github.com/nlohmann/json | Project and profile JSON |
| Ceres Solver | 2.2.0 (vcpkg, feature eigensparse) | Apache-2.0 (verified in port metadata; the original plan assumed BSD-3) | https://github.com/ceres-solver/ceres-solver | Nonlinear least squares / bundle adjustment |
| glog | 0.7.1 (vcpkg, via Ceres) | BSD-3-Clause (verified) | https://github.com/google/glog | Ceres logging dependency |
| gflags | 2.3.0 (vcpkg, via glog) | BSD-3-Clause (verified) | https://github.com/gflags/gflags | glog dependency |
| METIS / GKlib | 2025-07 (vcpkg, via Ceres) | Apache-2.0 (verified) | https://github.com/KarypisLab/METIS | Graph ordering used by Ceres sparse solvers |
| PicoSHA2 | 1.0.1 (vcpkg) | MIT (verified in port metadata) | https://github.com/okdshin/PicoSHA2 | SHA-256 for solve-log input hashes (header-only) |
| SQLite | 3.54.1 (vcpkg) | Public domain ("blessing", verified in port metadata); outside the named licence list but with no conditions at all | https://www.sqlite.org | Runtime cache of the sensor and lens databases |
| OpenCV | 4.14.0 (vcpkg, features calib3d, intrinsics, thread only; also its calib3d USAC five-point and MAGSAC++ solver, used for two-view initialisation) | Apache-2.0, with bundled SoftFloat, KAZE/AKAZE and MSCR table sources under BSD-3-Clause (read from the installed copyright file; the port metadata declares no licence) | https://github.com/opencv/opencv | Calibration target detection (checkerboard, ChArUco, dot grid) and the linear start of grid calibration; used unmodified, linked only by `librecam_calib` |
| yaml-cpp | 0.9.0 (vcpkg) | MIT (verified in port metadata) | https://github.com/jbeder/yaml-cpp | Reading the YAML sensor and lens records |
| nanobind | 3.1.0 (PyPI; compiled into the Python module `bin\librecam.abi3.pyd`, no separate file ships) | BSD-3-Clause (verified in vcpkg port metadata) | https://github.com/wjakob/nanobind | C++/Python bindings |
| OpenImageIO | vcpkg | BSD-3-Clause | https://github.com/OpenImageIO/oiio | 32-bit float EXR sample-to maps (undistort/redistort), any resolution plus overscan margin |
| Vulkan-Headers | 1.4.368 (Khronos; vulkan.h, vulkan_core.h, vk_platform.h vendored in third_party/vulkan-headers) | Apache-2.0 OR MIT | https://github.com/KhronosGroup/Vulkan-Headers | Vulkan compute API declarations for the GPU backend; the loader is opened at run time, nothing links against it |
| OpenColorIO | 2.6.0 (vcpkg) | BSD-3-Clause (verified in installed copyright file); its dependencies Imath BSD-3-Clause, pystring BSD-3-Clause, expat MIT, yaml-cpp MIT (verified in installed copyright files) | https://github.com/AcademySoftwareFoundation/OpenColorIO | Colour transforms to the tracking working space, and the viewer's display transform (both from the built-in config; nothing is read from disk) |
| libE57Format | 3.4.1 (vcpkg `libe57format`) | BSL-1.0 (verified in the installed copyright file; approved by the owner, 2026-12-10) | https://github.com/asmaloney/libE57Format | Reads E57 set scans |
| Xerces-C++ | 3.3.0 (vcpkg `xerces-c`, used by libE57Format) | Apache-2.0 (verified in the installed copyright file) | https://xerces.apache.org/xerces-c/ | XML inside E57 files |
| CRCpp | 1.2.3.0 (vcpkg `crcpp`, header-only, compiled into libE57Format) | BSD-3-Clause (verified in the installed copyright file) | https://github.com/d-bahr/CRCpp | Page checksums of E57 files |
| LASzip | 3.5.0 (vcpkg `laszip`, linked dynamically) | Apache-2.0 (verified in the installed copyright file) | https://github.com/LASzip/LASzip | Reads compressed LAZ set scans; plain LAS is read by our own code |
| expat | vcpkg (also pulled in by OpenColorIO) | MIT (verified in installed copyright file) | https://github.com/libexpat/libexpat | Reads XML run files for the batch command (`librecam batch`); also read by the Python batch tool via its standard library, which needs nothing extra |
| OpenEXR | vcpkg (transitive) | BSD-3-Clause (verified in installed copyright file) | https://github.com/AcademySoftwareFoundation/openexr | Float image files |
| OpenFX | 1.4 (vcpkg, headers only; the support library is not used) | BSD-3-Clause (verified in installed copyright file; copyright The Open Effects Association Ltd.) | https://github.com/AcademySoftwareFoundation/openfx | OFX plugin API headers for the lens-warp plugin (`src/ofx`); compiled into the plugin, nothing separate ships |
| Alembic | 1.8.12 (vcpkg, Ogawa only; the HDF5 feature is not built) | BSD-3-Clause (verified in installed copyright file; copyright holders Lucasfilm and Sony Pictures Imageworks) | https://github.com/alembic/alembic | Alembic camera and points exporter (`src/export/alembic.cpp`); uses Imath (above) |
| Imath | vcpkg (transitive) | BSD-3-Clause (verified in installed copyright file) | https://github.com/AcademySoftwareFoundation/Imath | Vector and half types |
| OpenJPH | vcpkg (transitive) | BSD-2-Clause (verified in installed copyright file) | https://github.com/aous72/OpenJPH | High-throughput JPEG 2000 inside OpenEXR |
| libdeflate | vcpkg (transitive) | MIT (verified in installed copyright file) | https://github.com/ebiggers/libdeflate | Compression |
| libpng | vcpkg (transitive) | libpng licence v2, BSD-style (verified in installed copyright file) | https://github.com/pnggroup/libpng | PNG files |
| libspng | vcpkg (transitive) | BSD-2-Clause (verified in installed copyright file) | https://github.com/randy408/libspng | PNG files |
| libjpeg-turbo | vcpkg (transitive) | BSD-3-Clause, IJG and zlib terms (verified in installed copyright file) | https://github.com/libjpeg-turbo/libjpeg-turbo | JPEG files |
| LibTIFF | vcpkg (transitive) | libtiff licence, BSD-style (verified in installed copyright file) | https://gitlab.com/libtiff/libtiff | TIFF files |
| ICU | 74 (system library, bundled in the Linux AppImage because Qt needs it) | Unicode licence (permissive, MIT-style) and BSD-2-Clause and BSD-3-Clause parts (verified in the installed licence file) | https://icu.unicode.org | Unicode text handling inside Qt |
| PCRE2 | 10.44 (system library, bundled in the Linux AppImage because Qt needs it) | BSD-3-Clause with the PCRE2 exception for binary distribution (verified in the installed licence file) | https://github.com/PCRE2Project/pcre2 | Regular expressions inside Qt |
| libxcb utilities and libXau | xcb-util 0.4, xcb-util-cursor, -image, -keysyms, -renderutil, -wm, libxcb render/shm/sync/xfixes/xkb/randr/shape/glx 1.17, libXau 1.0 (system libraries, bundled in the Linux AppImage for Qt's X11 support) | MIT (X11 variants; verified in the installed licence files) | https://xcb.freedesktop.org | X11 windows for Qt |
| xkbcommon | 1.7 (system library, bundled in the Linux AppImage) | MIT (verified in the installed licence file) | https://xkbcommon.org | Keyboard layouts for Qt |
| Brotli | 1.2.1 (vcpkg, via Qt Network and FreeType; shipped in the Windows package) | MIT (verified in installed copyright file) | https://github.com/google/brotli | Decompression inside Qt |
| double-conversion | 3.4.0 (vcpkg, via Qt Core; shipped in the Windows package) | BSD-3-Clause (verified in installed copyright file; copyright the V8 project authors) | https://github.com/google/double-conversion | Number formatting inside Qt |
| FreeType | 2.15.0 (vcpkg, via Qt Gui; shipped in the Windows package) | FTL, the FreeType Project licence, BSD-style with a credit clause (verified in installed copyright file; FreeType is dual-licensed and LibreCam uses it under the FTL). Portions of this software are copyright © 2026 The FreeType Project (https://freetype.org). All rights reserved. | https://freetype.org | Font rendering inside Qt |
| HarfBuzz | 15.1.0 (vcpkg, via Qt Gui; shipped in the Windows package) | MIT ("Old MIT", verified in installed copyright file) | https://github.com/harfbuzz/harfbuzz | Text shaping inside Qt |
| MD4C | 0.6.0 (vcpkg, via Qt Gui; shipped in the Windows package) | MIT (verified in installed copyright file; copyright Martin Mitáš) | https://github.com/mity/md4c | Markdown parsing inside Qt |
| Wayland | wayland-cursor 1.25 (system library, bundled in the Linux AppImage) | MIT (verified in the installed licence file) | https://wayland.freedesktop.org | Wayland cursors for Qt |
| shaderc | vcpkg (host tool, build-time only) | Apache-2.0 (verified in installed copyright file) | https://github.com/google/shaderc | `glslc` compiles the GPU compute kernels to SPIR-V while building (`src/gpu`); only the compiled kernels ship, nothing of shaderc |
| glslang | vcpkg (transitive, build-time only, through shaderc) | BSD-3-Clause, BSD-2-Clause, MIT and Apache-2.0 (verified in installed copyright file) | https://github.com/KhronosGroup/glslang | GLSL parsing for `glslc`; does not ship |
| SPIRV-Tools | vcpkg (transitive, build-time only, through shaderc) | Apache-2.0 (verified in installed copyright file); SPIRV-Headers MIT-style Khronos licence (verified in installed copyright file) | https://github.com/KhronosGroup/SPIRV-Tools | SPIR-V optimisation for `glslc`; does not ship |
| zlib | vcpkg | zlib licence (verified in installed copyright file) | https://github.com/madler/zlib | Compression; problem report files (`src/report/`) |
| minizip-ng | vcpkg (transitive) | zlib licence (verified in installed copyright file) | https://github.com/zlib-ng/minizip-ng | Archive reading for colour configurations |
| bzip2 | vcpkg (transitive) | bzip2 licence, BSD-style (verified in installed copyright file) | https://sourceware.org/bzip2/ | Compression |
| liblzma (XZ Utils) | vcpkg (transitive) | 0BSD / public domain for liblzma (verified in installed copyright file); the other parts of XZ Utils are command-line tools that are not built or shipped | https://github.com/tukaani-project/xz | Compression |
| Zstandard | vcpkg (transitive) | BSD-3-Clause; the project is dual-licensed and the BSD option is the one used (verified in installed copyright file) | https://github.com/facebook/zstd | Compression |
| fmt | vcpkg (transitive) | MIT (verified in installed copyright file) | https://github.com/fmtlib/fmt | Text formatting |
| robin-map | vcpkg (transitive) | MIT (verified in installed copyright file) | https://github.com/Tessil/robin-map | Hash maps |
| expat | vcpkg (transitive, via OpenColorIO) | MIT (verified in installed copyright file) | https://github.com/libexpat/libexpat | XML parsing |
| pystring | vcpkg (transitive, via OpenColorIO) | BSD-3-Clause (verified in installed copyright file) | https://github.com/imageworks/pystring | String helpers |
| Qt 6 | vcpkg / system install | **LGPL-3.0** - dynamic linking required (LGPL v3 allows static linking only with a compliance offering) | https://www.qt.io | Application framework for the desktop GUI (`src/app`); used by the `librecam_gui` target through the imported targets `Qt6::Core`, `Qt6::Gui`, `Qt6::Widgets` and `Qt6::Network` (the live connection's local TCP server, 127.0.0.1 only; Qt is built without OpenSSL), all consumed as shared libraries so users can swap the Qt libraries at run time |
| Microsoft Visual C++ Runtime | 14.50 (Visual Studio 2026; vcruntime140, vcruntime140_1, msvcp140, msvcp140_1, msvcp140_2, concrt140) | Microsoft Visual Studio Distributable Code terms | https://aka.ms/vs/18/redistribution | Windows only: the C++ runtime copied beside the executables in the portable zip, so it runs without the redistributable installed; unmodified |
| RoMaV2 | 2.0.1 (upstream commit 95c9968, 2026-04-20); **not shipped; the feature is switched off** (`LIBRECAM_ENABLE_ROMAV2`) | MIT (verified in the repository LICENSE, copyright 2025 Johan Edstedt) | https://github.com/Parskatt/RoMaV2 | Optional "Track with RoMaV2": `tools/romav2/librecam_romav2.py` (our own code, shipped) imports it from a Python the user installs it into. No RoMaV2 code, weights or torch ship with LibreCam; see the section below |

## Licence decisions (owner sign-off, 2026-11-11)

| Item | Decision |
|---|---|
| FFmpeg (LGPL) | Approved for movie decoding, which is tabled to a later version (not in the first build alpha). LGPL-only build (no `--enable-gpl`, no nonfree, no GPL codecs such as x264/x265), linked dynamically, notices shipped. |
| Eigen (MPL-2.0) | Approved: header-only, unmodified. |
| SQLite (public domain) | Approved. |
| Qt 6, PySide6 and the docking library (LGPL) | Approved when the GUI links dynamically with the licence notices recorded above (Qt imported targets plus the shared librecam_core); LibreCam core itself carries no UI dependencies. Ask again for GPL or commercial-dual libraries. |
| FBX SDK (proprietary) | Not used. FBX export is dropped from 12E; Alembic and USD only. FBX is reached through `docs/export/fbx-recipe.md` (the user's own Blender converts the Alembic); LibreCam writes no FBX. |
| USD (OpenUSD) | Not linked or bundled: `.usda` is written by our own code (`src/export/usd.cpp`). The `usd-core` Python wheel (OpenUSD, a modified Apache-2.0 with a trademark clause) is used only as an optional, unbundled checker by `tools/gate/usd_reader_check.py`. Linking the library later needs the owner's sign-off. |
| Microsoft Visual C++ Runtime (Windows zip) | Approved by the owner 2026-11-26: the six runtime DLLs the binaries import ship app-local in the Windows zip, unmodified, under Microsoft's Distributable Code terms. No other Microsoft files (not the DirectX shader compiler). |
| Data (lens, sensor, plates) | CC0, public domain, CC-BY and ODC-By only, with attribution recorded here. No CC-BY-SA, ODbL, NC or unclear terms. |

## Data sets used for checks

| Data | Licence | Source | Use |
|---|---|---|---|
| Camera Calibration Dataset with Two Scenarios: Fixed Camera and Fixed Pattern (Han, Cai, Wu; Zenodo 16728769; only the Sony Alpha 6400 members, the rest flagged junk) | CC-BY 4.0 (as stated on the record) | https://zenodo.org/records/16728769 | Plumbing checks of grid detection and lens calibration; kept local under `data/plates/`, never redistributed. See `docs/data/zenodo-calibration-16728769.md`. |

## ufbx

- What: a single-file FBX loader (third_party/ufbx), used to read FBX proxy geometry.
- Source: https://github.com/ufbx/ufbx
- Licence: MIT or public domain, chosen at will (the copy is third_party/ufbx/LICENSE). MIT is the one that applies here.
- Used by: src/export/proxy_mesh_io.cpp

## Optional components the user installs (not shipped)

- **RoMaV2** (MIT): installed by the user (`pip install` from https://github.com/Parskatt/RoMaV2) for "Track with RoMaV2". When switched on, LibreCam ships only its own bridge script and talks to it over pipes; see `docs/user/romav2.md`.
- **RoMaV2 weights and the DINOv3 backbone**: RoMaV2 downloads its weights (`romav2.0.1.pt` from the RoMaV2 GitHub releases) and the DINOv3 model code (`facebookresearch/dinov3` via `torch.hub`) on first use, into the user's own torch cache. DINOv3 is under the custom *DINOv3 License* (Meta, 2025-08-19): commercial use is not excluded, but redistribution must carry the licence, and it carries use restrictions (trade-control law, no military, nuclear, espionage or weapons use). Because LibreCam neither bundles nor redistributes these, the terms bind the user who downloads them; `docs/user/romav2.md` says so. Bundling the weights would need the owner's sign-off first.
