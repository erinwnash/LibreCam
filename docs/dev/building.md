# Building

Requirements: CMake 3.25+, a C++20 compiler (MSVC 2022/2026, GCC 12+, Clang 15+), Ninja on Linux,
and vcpkg (MIT) with `VCPKG_ROOT` set. Dependencies come from `vcpkg.json`.

```
cmake --preset windows-debug   # or linux-debug
cmake --build --preset windows-debug
ctest --preset windows-debug
```

Windows presets use the Visual Studio generator, so no developer prompt is needed. Linux presets
use Ninja. The Linux presets are defined but have not yet been exercised on a Linux machine.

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
