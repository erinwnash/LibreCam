"""Check that the OFX bundle is self-contained and exports what a host looks for.

    python tools/ofx/check_bundle.py build/linux-release/src/ofx/LibreCamLens.ofx.bundle

Linux: `ldd` may list only the C runtime, the maths library and the loader. Windows (`dumpbin
/dependents`): only system DLLs. The entry points OfxGetPlugin and OfxGetNumberOfPlugins must be
exported. Exit 0 passes, 1 fails, 2 is a usage error; with no tool to look (no ldd/nm or dumpbin) it
prints SKIPPED and exits 0.
"""
import shutil
import subprocess
import sys
from pathlib import Path

LINUX_ALLOWED = ("linux-vdso", "libc.so", "libm.so", "ld-linux", "libdl.so", "libpthread.so", "librt.so")
WINDOWS_ALLOWED_PREFIX = ("kernel32", "user32", "advapi32", "msvcp", "vcruntime", "api-ms-win", "ucrt", "shell32",
                          "ole32", "oleaut32", "bcrypt", "ws2_32")
ENTRY_POINTS = ("OfxGetPlugin", "OfxGetNumberOfPlugins")


def find_module(bundle: Path):
    for ext in ("*.ofx",):
        found = sorted((bundle / "Contents").glob("*/" + ext))
        if found:
            return found[0]
    return None


def check_linux(module: Path):
    if not (shutil.which("ldd") and shutil.which("nm")):
        return None
    problems = []
    out = subprocess.run(["ldd", str(module)], capture_output=True, text=True).stdout
    for line in out.splitlines():
        name = Path(line.strip().split(" ")[0]).name  # the loader is listed by absolute path
        if name and not name.startswith(LINUX_ALLOWED):
            problems.append(f"depends on {name}")
    syms = subprocess.run(["nm", "-D", "--defined-only", str(module)], capture_output=True, text=True).stdout
    for entry in ENTRY_POINTS:
        if f" T {entry}" not in syms:
            problems.append(f"does not export {entry}")
    return problems


def check_windows(module: Path):
    tool = shutil.which("dumpbin")
    if not tool:
        return None
    problems = []
    deps = subprocess.run([tool, "/dependents", str(module)], capture_output=True, text=True).stdout.lower()
    for line in deps.splitlines():
        line = line.strip()
        if line.endswith(".dll") and not line.startswith(WINDOWS_ALLOWED_PREFIX):
            problems.append(f"depends on {line}")
    exports = subprocess.run([tool, "/exports", str(module)], capture_output=True, text=True).stdout
    for entry in ENTRY_POINTS:
        if entry not in exports:
            problems.append(f"does not export {entry}")
    return problems


def main(argv):
    if len(argv) != 2:
        print(__doc__)
        return 2
    bundle = Path(argv[1])
    module = find_module(bundle)
    if module is None:
        print(f"FAIL: no .ofx module under {bundle}/Contents/*/")
        return 1
    problems = check_windows(module) if sys.platform == "win32" else check_linux(module)
    if problems is None:
        print("SKIPPED: no ldd/nm (or dumpbin) to inspect the module")
        return 0
    for p in problems:
        print("FAIL:", p)
    if not problems:
        print(f"PASS: {module.name} depends only on system libraries and exports the OFX entry points")
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
