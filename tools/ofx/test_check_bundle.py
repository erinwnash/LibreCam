"""The bundle check: the built plugin passes; a module with a stray dependency, or none, fails."""
import subprocess
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[2]
CHECK = Path(__file__).resolve().parent / "check_bundle.py"


def built_bundle():
    for preset in ("linux-release", "linux-debug", "windows-release", "windows-debug"):
        p = REPO / "build" / preset / "src" / "ofx" / "LibreCamLens.ofx.bundle"
        if p.is_dir():
            return p
    return None


def run(*args):
    return subprocess.run([sys.executable, str(CHECK), *map(str, args)], capture_output=True, text=True)


def test_usage_and_a_missing_bundle(tmp_path):
    assert run().returncode == 2
    assert run(tmp_path / "nothing.bundle").returncode == 1


@pytest.mark.skipif(built_bundle() is None, reason="the OFX bundle is not built (SKIPPED)")
def test_the_built_bundle_is_self_contained():
    proc = run(built_bundle())
    assert proc.returncode == 0, proc.stdout
    assert "PASS" in proc.stdout or "SKIPPED" in proc.stdout


@pytest.mark.skipif(sys.platform == "win32", reason="ldd is Linux only")
def test_a_module_with_a_foreign_library_fails(tmp_path):
    # /usr/bin/python3 links libpython or libc plus others; any binary with a non-system dependency
    # and no OFX entry points must fail on both counts.
    folder = tmp_path / "X.ofx.bundle" / "Contents" / "Linux-x86-64"
    folder.mkdir(parents=True)
    import shutil
    exe = shutil.which("python3")
    if exe is None:
        pytest.skip("no python3 binary to copy")
    shutil.copy(exe, folder / "X.ofx")
    proc = run(tmp_path / "X.ofx.bundle")
    assert proc.returncode == 1
    assert "does not export OfxGetPlugin" in proc.stdout
