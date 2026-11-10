# Building

Requirements: CMake 3.25+, a C++20 compiler (MSVC 2022/2026, GCC 12+, Clang 15+), Ninja on Linux,
and vcpkg (MIT) with `VCPKG_ROOT` set. Dependencies come from `vcpkg.json`.

```
cmake --preset windows-debug   # or linux-debug
cmake --build --preset windows-debug
ctest --preset windows-debug
```

Windows presets use the Visual Studio generator, so no developer prompt is needed. Linux presets
use Ninja.

## Linux (the verified platform for now)
Arch/Omarchy: `sudo pacman -S --needed base-devel cmake ninja git curl zip unzip tar pkgconf python`, then
`git clone https://github.com/microsoft/vcpkg ~/vcpkg && ~/vcpkg/bootstrap-vcpkg.sh -disableMetrics` and
`export VCPKG_ROOT=$HOME/vcpkg`. Do not configure with `VCPKG_ROOT` unset: CMake then bakes a bogus
toolchain path (`/scripts/buildsystems/vcpkg.cmake`) into the build directory; delete the build directory
and reconfigure.

The first configure builds every dependency from source (Ceres, OpenImageIO with OpenEXR and OpenColorIO)
and took about 30 minutes on a desktop CPU; later configures use vcpkg's binary cache.

Python tooling (synthetic generators, gates) needs numpy and pytest in a virtualenv:
`python -m venv ~/.venvs/librecam && ~/.venvs/librecam/bin/pip install numpy pytest`.

Debug builds are slow for the lens conformance and solver tests; use the Release preset for gates.

### Slow tests
Tests tagged `[slow]` (Catch tag, exposed as the CTest label `slow`) take many minutes in Debug and are
`cmake --preset linux-release && cmake --build --preset linux-release && ctest --preset linux-slow`
(`windows-slow` on Windows). Do this before a sprint gate and in the Windows sweep, not per chunk.
Tag a test `[slow]` only if it exceeds roughly a minute in Debug; first try to make it cheaper.
Every deferred test is registered in `docs/finalTests.md`, which says when to run the set.

## Offline or restricted networks
If vcpkg's own downloader cannot reach GitHub or msys2 mirrors (error "Could not connect to
server") while `curl` works, download the file named in `build/<preset>/vcpkg-manifest-install.log`
into `$VCPKG_ROOT/downloads/` under the name vcpkg prints, then re-run configure. Repeat until the
configure succeeds. vcpkg verifies hashes, so this is safe.

## Optional Python module
```
python -m pip install nanobind numpy pytest
cmake --preset windows-release -DLIBRECAM_BUILD_PYTHON=ON
cmake --build --preset windows-release --target librecam_python
python -I -m pytest tests/python
```
Release only (Python debug libraries are normally not installed). The module is built next to the
vcpkg DLLs it needs.

## Gates
Gates use the Release build: `cmake --preset windows-release`, build `librecam-validate` and
`librecam`, then `python tools/gate/run_s00_gate.py` and `python tools/gate/run_s01_gate.py`.
