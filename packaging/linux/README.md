# Linux packaging

`packaging/linux/appimage.sh` installs the Release build into an AppDir and, when `linuxdeploy` (with
its Qt plugin) and `appimagetool` are on PATH, makes an AppImage. Without them it stops after the
AppDir with exit code 3 and names what is missing. Those tools are not bundled.

```
cmake --preset linux-release && cmake --build --preset linux-release
packaging/linux/appimage.sh
```

Qt is linked dynamically and deployed beside the program by linuxdeploy, as its licence needs.

## Distro builds
Arch: `sudo pacman -S --needed base-devel cmake ninja git curl zip unzip tar pkgconf python qt6-base`,
then follow `docs/dev/building.md`. Any distribution with Qt 6 base (Widgets), a C++20 compiler and
vcpkg builds it the same way; `cmake --install build/linux-release --prefix /usr/local` installs it.

## Clean-container check
Run the AppImage in a bare container of the oldest distribution you support, with
`QT_QPA_PLATFORM=offscreen librecam_gui --appimage-extract-and-run <plate> --auto`. A CI job for this
is added by hand (`.github/workflows`); none is committed.

## Checks
`python -m pytest tests/packaging/linux_manifest_test.py`; with `LIBRECAM_STAGE=<AppDir>/usr` it also
checks every shipped `.so` against `packaging/bundled_libraries.json`.
