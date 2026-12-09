# Windows packaging

Two outputs from the same staged tree.

```
cmake --preset windows-release
cmake --build --preset windows-release
cmake --install build/windows-release --config Release --prefix packaging/windows/stage
```

* **Portable zip (what is released):** `cmake -E tar cf LibreCam-portable.zip --format=zip -- packaging/windows/stage`.
  Unzip anywhere and run `bin\librecam_gui.exe`; `README.txt` at the top says so. Nothing is installed: the
  Visual C++ runtime DLLs the binaries import are copied into `bin\` (owner sign-off in
  `THIRD_PARTY_NOTICES.md`), and Qt Network is shipped only for the live connection (a TCP server on 127.0.0.1, off until Scripts > Live Connection
  turns it on; LibreCam makes no outgoing connections). Qt is built without OpenSSL, so no TLS library ships. Settings go in
  `%APPDATA%\LibreCam\LibreCam.ini`; nothing is written to the registry or inside the unzipped folder.
* **Installer:** `makensis packaging\windows\installer.nsi` (NSIS, zlib licence, installed separately;
  not bundled).

The stage holds `bin\` (the executables, every DLL vcpkg and windeployqt put beside them, and the Qt
plugin folders) and `share\doc\librecam\` (`LICENSE`, `THIRD_PARTY_NOTICES.md`, `librecam-user-guide.html`,
which Help > User Guide opens).

The icon (a tracking marker) is drawn by `tools/icons/make_icon.py`: `src/app/resources/librecam.ico` for the
executable and installer, PNGs for the window, `packaging/linux/librecam.svg` for Linux. Rerun it after changing
the design and commit what it writes.

## Checks
`python -m pytest tests/packaging/windows_manifest_test.py` checks, without Windows, that the
manifest and notices agree and that Qt is linked dynamically. With the stage built, run it with
`LIBRECAM_STAGE=packaging/windows/stage` and it also checks every shipped DLL against
`packaging/bundled_libraries.json` and that the Qt DLLs and the Windows platform plugin are present. A
DLL with no entry fails: add its row to the manifest and `THIRD_PARTY_NOTICES.md` (verify the licence
first) before shipping it.

## Not done
Code signing and an auto-updater.
First run on Windows for 0.0.1 (Visual Studio 2026, `windows-release` preset).
