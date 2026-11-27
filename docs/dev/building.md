# Building

Requirements: CMake 3.25+, a C++20 compiler (MSVC 2022/2026, GCC 12+, Clang 15+), Ninja on Linux,
and vcpkg (MIT) with `VCPKG_ROOT` set. Dependencies come from `vcpkg.json`.

```
cmake --preset windows-debug   # or linux-debug
cmake --build --preset windows-debug
ctest --preset windows-debug
```

Windows presets use the Visual Studio generator, so no developer prompt is needed. Linux presets
use Ninja. For a full Windows build and test with the window, see `docs/dev/windows.md`.

## Linux (the verified platform for now)
Arch/Omarchy: `sudo pacman -S --needed base-devel cmake ninja git curl zip unzip tar pkgconf python`, then
`git clone https://github.com/microsoft/vcpkg ~/vcpkg && ~/vcpkg/bootstrap-vcpkg.sh -disableMetrics` and
`export VCPKG_ROOT=$HOME/vcpkg`. Do not configure with `VCPKG_ROOT` unset: CMake then bakes a bogus
toolchain path (`/scripts/buildsystems/vcpkg.cmake`) into the build directory; delete the build directory
and reconfigure.

Machines that boot more than one Linux (sharing one checkout and one vcpkg on a common drive) keep a build
folder per distribution with a `CMakeUserPresets.json` (ignored by git) that inherits `linux-release` and sets
`binaryDir` to `build/<distro>-release`; a build made on one distribution must not be reused on the other. RHEL-family
systems also need `perl-IPC-Cmd perl-FindBin perl-Time-Piece` (OpenSSL's build) and `libstdc++-static` (the OFX plugin
links the C++ runtime statically).

The first configure builds every dependency from source (Ceres, OpenImageIO with OpenEXR and OpenColorIO)
and took about 30 minutes on a desktop CPU; later configures use vcpkg's binary cache.

Python tooling (synthetic generators, gates) needs numpy and pytest in a virtualenv:
`python -m venv ~/.venvs/librecam && ~/.venvs/librecam/bin/pip install numpy pytest pyyaml`.

Debug builds are slow for the lens conformance and solver tests; use the Release preset for gates.

### Slow tests
Tests tagged `[slow]` (Catch tag, exposed as the CTest label `slow`) take many minutes in Debug and are
excluded from every default test preset. Run them deliberately:
`cmake --preset linux-release && cmake --build --preset linux-release && ctest --preset linux-slow`
(`windows-slow` on Windows). Do this before a milestone gate and on Windows, not for every change.
Tag a test `[slow]` only if it exceeds roughly a minute in Debug; first try to make it cheaper.
Every deferred test is registered in `docs/finalTests.md`, which says when to run the set.

## Offline or restricted networks
If vcpkg's own downloader cannot reach GitHub or msys2 mirrors (error "Could not connect to
server") while `curl` works, download the file named in `build/<preset>/vcpkg-manifest-install.log`
into `$VCPKG_ROOT/downloads/` under the name vcpkg prints, then re-run configure. Repeat until the
configure succeeds. vcpkg verifies hashes, so this is safe.

## Optional Python module
```
python -m pip install nanobind numpy pytest pyyaml
cmake --preset windows-release -DLIBRECAM_BUILD_PYTHON=ON
cmake --build --preset windows-release --target librecam_python
python -I -m pytest tests/python
```
Release only (Python debug libraries are normally not installed). The module is built next to the
vcpkg DLLs it needs.

## Gates
Gates use the Release build: `cmake --preset windows-release`, build `librecam-validate` and
`librecam`, then `python tools/gate/run_s00_gate.py` and `python tools/gate/run_s01_gate.py`.

## New contributor: from clone to green tests

What you do, and how long it takes. The time that decides is the first configure, because vcpkg
builds every dependency from source.

| Step | Time on a desktop CPU |
|---|---|
| Install the toolchain and clone vcpkg (above) | 5 to 10 minutes |
| First `cmake --preset linux-debug` (builds Ceres, OpenImageIO, OpenColorIO, OpenCV from source) | **about 30 minutes**, measured by the project on its Linux machine |
| First `cmake --build --preset linux-debug` (the application and the tests) | 10 to 40 minutes, depending on cores |
| `ctest --preset linux-debug` (the default set, in Debug) | several minutes |

So a clean first build is **not** under 30 minutes unless you start from a vcpkg binary cache. To
get under 30 minutes:

1. Use a shared binary cache: set `VCPKG_BINARY_SOURCES` to a folder or server that holds the
   packages from an earlier build with the same compiler, triplet and `vcpkg.json`. The first person
   to build fills it; everyone after restores in a few minutes.
2. Build only what you work on: `cmake --build --preset linux-debug --target librecam_tests` builds
   the tests, `--target librecam_core` only the library.
3. Run only your area's tests: `ctest --preset linux-debug -R your_area`.

If you build in Release for the gates, that is a separate build tree and a second configure and
build.

Sanity check that the build works: `ctest --preset linux-debug -R graph` is a quick, small set (a
second or two) that exercises the library end to end.

## Where the built program keeps its settings

The GUI saves its settings (recent files, shortcuts, layouts, view and export choices) in one INI file, the same
for a build tree, an install and a package:

| Platform | File |
|---|---|
| Linux | `$XDG_CONFIG_HOME/LibreCam/LibreCam.ini` (`~/.config/LibreCam/LibreCam.ini` when it is not set) |
| Windows | `%APPDATA%\LibreCam\LibreCam.ini` |

It never writes the Windows registry. `src/app/main.cpp` (`use_ini_settings`) sets this before anything reads a
setting and moves settings an older build kept in the registry or in `LibreCam.conf` once. Delete the file for
the defaults; set `XDG_CONFIG_HOME` to a scratch folder to try a build without touching your own settings.

## Linux release package (AppImage)

    cmake --preset <your-release-preset> && cmake --build --preset <your-release-preset>
    BUILD_DIR=$PWD/build/<your-release-preset> QMAKE=/usr/bin/qmake6 packaging/linux/appimage.sh

It writes `build/LibreCam-<version>-x86_64.AppImage` holding `librecam_gui` (what the AppImage runs),
`librecam`, `librecam-report`, `librecam-grid-check`, the OFX plugin (`usr/OFX/LibreCamLens.ofx.bundle`), the
licence and the notices.

- It needs `linuxdeploy`, `linuxdeploy-plugin-qt` and `appimagetool` on `PATH` (MIT; build-time only, not
  shipped). Without them the script stops with exit 3 after making the AppDir.
- No desktop platform themes are deployed, and `packaging/linux/prune_appdir.py` keeps only Qt's own plugins and the
  libraries something kept needs: a desktop's plugins otherwise pull in its whole framework, under licences this
  project has not approved. glib, systemd and dbus are used from the system, not bundled.
- `tests/packaging/linux_manifest_test.py` with `LIBRECAM_STAGE=build/LibreCam.AppDir/usr` fails on any bundled
  library with no row in `packaging/bundled_libraries.json` and `THIRD_PARTY_NOTICES.md`. Run it before publishing.
- The OFX plugin links the C++ runtime statically, so it needs the static libstdc++ (`libstdc++-static` on
  Fedora-family systems).
- `NO_STRIP=1` is the default: linuxdeploy's bundled `strip` cannot read newer distributions' libraries.
- The AppImage is built against this machine's glibc; it runs on distributions with the same or a newer one.
