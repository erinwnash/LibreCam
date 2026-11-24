# Building and testing on Windows

Nothing here has been run on Windows yet: the code is written to build there (no POSIX-only calls,
Qt dynamic, core static, Windows presets), but the first Windows build is the first proof. Send back
the first error you hit, with the last 40 lines of output, and it gets fixed.

## Install once
- Visual Studio 2022 or 2026, workload "Desktop development with C++".
- CMake 3.25+, Git, Python 3 with `pip install numpy pytest pyyaml`.
- vcpkg: `git clone https://github.com/microsoft/vcpkg C:\vcpkg`, `C:\vcpkg\bootstrap-vcpkg.bat`,
  then `setx VCPKG_ROOT C:\vcpkg` and open a new PowerShell.
- Use a short path for the checkout (for example `C:\src\LibreCam`): vcpkg and Qt hit the 260
  character limit under long ones. If you must, enable Windows long paths.

## One command
```
.\tools\windows\build_and_test.ps1
```
It picks the Visual Studio generator (`windows-*` presets for 2026, `windows-vs2022-*` for 2022),
configures, builds, runs the default tests, makes a sample shot in `build\sample_shot`, runs the
window headless on it, and prints the command that opens the window. The first run builds all
dependencies **including Qt from source: 1.5 to 3 hours**; later runs use vcpkg's binary cache and
take minutes. Options: `-Debug`, `-SkipTests`, and `-Qt C:\Qt\6.x.x\msvc2022_64` to use an installed
Qt (saves the Qt build).

By hand: `cmake --preset windows-release`, `cmake --build --preset windows-release`,
`ctest --preset windows-release`. The executable is
`build\windows-release\src\app\Release\librecam_gui.exe`; its Qt DLLs and platform plugin are put
beside it by the build (vcpkg app-local deployment, and `windeployqt` when found).

## Release or Debug?
Release for trying the window and for the gates: the solver is about 27 times faster. Debug only to
step through code. The slow lens tests run in Release: `ctest --preset windows-slow`.

## Trying it
1. `librecam_gui.exe build\sample_shot\shot.0001.png`, then Calc > Track and Solve (R).
2. `docs\ui\window.md` lists what to try: moving trackers (Alt+drag, Ctrl+Alt+drag, numpad), the
   track list and timeline, Esc to cancel, View > Undistorted, the colour toolbar, File > Export.
3. Your own footage must be an image sequence (frames), not a movie: movie decoding is not built in.
   Open any one frame of the run.
4. With a lens grid: `librecam-grid-check <folder> --scan --profile-out lens.json`, then Calc > Load
   Lens Profile before solving.

## Known Windows risks
- Alt+drag: fine on Windows, but a utility that grabs Alt+drag will swallow it.
- Hi-DPI scaling is Qt's default; the plate view is not DPI-tuned yet.
- GPU kernels fall back to the CPU twin unless a Vulkan runtime is found; both are tested.
- Antivirus scanning slows the first dependency build a lot; exclude the build folder if you can.
