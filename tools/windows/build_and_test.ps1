<#
.SYNOPSIS
  Configure, build and test LibreCam on Windows, then make a sample shot to try the window on.

.DESCRIPTION
  Run from a normal PowerShell (no developer prompt needed). Needs: Visual Studio 2022 or 2026 with
  the C++ workload, CMake 3.25+, Git, Python 3 with numpy, and vcpkg with VCPKG_ROOT set.
  The first run builds every dependency, Qt included, from source: allow 1.5 to 3 hours.
  Later runs reuse vcpkg's binary cache and take minutes.

  .\tools\windows\build_and_test.ps1                 Release build, default tests, sample shot
  .\tools\windows\build_and_test.ps1 -Debug          Debug instead (slow solver tests)
  .\tools\windows\build_and_test.ps1 -SkipTests      build only
  .\tools\windows\build_and_test.ps1 -Qt C:\Qt\6.8.0\msvc2022_64   use an installed Qt instead of vcpkg's
#>
param(
  [switch]$Debug,
  [switch]$SkipTests,
  [string]$Qt = ""
)
$ErrorActionPreference = "Stop"
$repo = Resolve-Path (Join-Path $PSScriptRoot "..\..")
Set-Location $repo

function Need($name, $why) {
  if (-not (Get-Command $name -ErrorAction SilentlyContinue)) { throw "$name not found: $why" }
}
Need cmake "install CMake 3.25 or newer and put it on PATH"
Need git "install Git for Windows"
Need python "install Python 3 (python.org) and put it on PATH"
if (-not $env:VCPKG_ROOT -or -not (Test-Path (Join-Path $env:VCPKG_ROOT "scripts\buildsystems\vcpkg.cmake"))) {
  throw "VCPKG_ROOT is not set to a vcpkg checkout. git clone https://github.com/microsoft/vcpkg C:\vcpkg; C:\vcpkg\bootstrap-vcpkg.bat; setx VCPKG_ROOT C:\vcpkg (then open a new shell)"
}

# Which Visual Studio? Prefer the newest the presets know.
$vswhere = Join-Path ${env:ProgramFiles(x86)} "Microsoft Visual Studio\Installer\vswhere.exe"
$major = 0
if (Test-Path $vswhere) {
  $ver = & $vswhere -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property catalog_productLineVersion
  if ($ver) { $major = [int]($ver | Select-Object -First 1) }
}
if ($major -eq 0) { throw "No Visual Studio with the C++ x64 tools found. Install Visual Studio 2022 or newer with 'Desktop development with C++'." }
$family = if ($major -ge 2026) { "windows" } else { "windows-vs2022" }
$kind = if ($Debug) { "debug" } else { "release" }
$preset = "$family-$kind"
Write-Host "Using preset $preset (Visual Studio $major)"

$extra = @()
if ($Qt -ne "") {
  $extra += "-DVCPKG_MANIFEST_FEATURES="          # no vcpkg Qt: use the installed one
  $extra += "-DCMAKE_PREFIX_PATH=$Qt"
}

cmake --preset $preset @extra
if ($LASTEXITCODE -ne 0) { throw "configure failed (see build\$preset\vcpkg-manifest-install.log for dependency errors)" }
cmake --build --preset $preset
if ($LASTEXITCODE -ne 0) { throw "build failed" }

$cfg = if ($Debug) { "Debug" } else { "Release" }
$bin = Join-Path $repo "build\$preset"
if (-not $SkipTests) {
  ctest --preset $preset
  if ($LASTEXITCODE -ne 0) { Write-Warning "some tests failed: keep the output and send it back; the build itself is fine" }
}

# A shot with known camera truth and a little lens distortion, so the window has something to track.
$sample = Join-Path $repo "build\sample_shot"
python (Join-Path $repo "tools\synth\render_plate.py") $sample --frames 24 --k1 -0.1
$gui = Get-ChildItem -Path $bin -Recurse -Filter librecam_gui.exe | Where-Object { $_.FullName -like "*$cfg*" } | Select-Object -First 1
if (-not $gui) { $gui = Get-ChildItem -Path $bin -Recurse -Filter librecam_gui.exe | Select-Object -First 1 }
if (-not $gui) { throw "librecam_gui.exe was not built" }

Write-Host ""
Write-Host "Smoke run (no window): track and solve the sample shot"
$env:QT_QPA_PLATFORM = "offscreen"
& $gui.FullName (Join-Path $sample "shot.0001.png") --auto
$smoke = $LASTEXITCODE
Remove-Item Env:\QT_QPA_PLATFORM
if ($smoke -ne 0) { Write-Warning "smoke run exited $smoke" }

Write-Host ""
Write-Host "Built: $($gui.FullName)"
Write-Host "Open the window on the sample shot:"
Write-Host "  & '$($gui.FullName)' '$sample\shot.0001.png'"
Write-Host "Then Calc > Track and Solve (R). docs\ui\window.md says what to try."
