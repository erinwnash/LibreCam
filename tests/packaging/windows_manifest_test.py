"""Windows packaging manifest checks (chunk 14A). Run without Windows; with LIBRECAM_STAGE set they
also check a staged install tree."""
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).parent))
import manifest_common as mc  # noqa: E402

PKG = mc.REPO / "packaging" / "windows"


def test_every_bundled_library_has_a_notices_row():
    missing = [n for n in mc.notice_names() if not mc.has_notice(n)]
    assert not missing, f"no row in THIRD_PARTY_NOTICES.md for: {missing}"


def test_every_vcpkg_dependency_in_the_manifest_is_covered():
    import json
    deps = json.loads((mc.REPO / "vcpkg.json").read_text(encoding="utf-8"))["dependencies"]
    names = {d if isinstance(d, str) else d["name"] for d in deps}
    # Header-only, test-only and build-time (host) packages ship no library file.
    for name in names - {"catch2", "eigen3", "sophus", "nlohmann-json", "picosha2", "openfx", "shaderc"}:
        probe = {"ceres": "ceres.dll", "openimageio": "OpenImageIO.dll", "opencolorio": "OpenColorIO.dll",
                 "sqlite3": "sqlite3.dll", "yaml-cpp": "yaml-cpp.dll", "opencv4": "opencv_core4.dll", "alembic": "Alembic.dll",
                 "expat": "libexpat.dll", "zlib": "zlib1.dll", "laszip": "laszip3.dll", "libe57format": "E57Format.dll"}[name]
        assert mc.match(probe) is not None, f"{name}: {probe} has no manifest entry"


def test_the_installer_ships_the_stage_the_licence_files_and_the_gui():
    nsi = (PKG / "installer.nsi").read_text(encoding="utf-8")
    assert 'File /r "stage\\*.*"' in nsi
    assert "bin\\librecam_gui.exe" in nsi
    assert "THIRD_PARTY_NOTICES.md" in nsi
    assert "librecam-user-guide.html" in nsi and "librecam.ico" in nsi
    assert all(f in (mc.REPO / "src" / "app" / "CMakeLists.txt").read_text(encoding="utf-8")
               for f in ("LICENSE", "THIRD_PARTY_NOTICES.md", "docs/user/librecam-user-guide.html", "librecam.rc"))
    assert (mc.REPO / "src" / "app" / "resources" / "librecam.ico").is_file()


def test_qt_is_linked_dynamically():
    assert mc.qt_is_dynamic() == []


def test_the_install_rules_put_dlls_and_plugins_in_bin():
    cmake = (mc.REPO / "src" / "app" / "CMakeLists.txt").read_text(encoding="utf-8")
    assert 'PATTERN "*.dll"' in cmake and "DESTINATION bin" in cmake


def test_a_staged_tree_has_no_unlisted_dll_and_has_qt():
    stage = mc.stage_dir()
    if stage is None or not stage.is_dir():
        pytest.skip("SKIPPED: set LIBRECAM_STAGE to a staged install tree")
    assert mc.unlisted(stage, (".dll",)) == []
    names = {p.name for p in stage.rglob("*.dll")}
    for need in ("Qt6Core.dll", "Qt6Gui.dll", "Qt6Widgets.dll", "qwindows.dll"):
        assert need in names or f"{need[:-4]}d.dll" in names, f"{need} is not in the stage"
    for exe in ("librecam_gui.exe", "librecam.exe", "librecam-report.exe", "librecam-grid-check.exe"):
        assert (stage / "bin" / exe).is_file(), exe
    # Hosts look for the module directly in Contents/Win64, not in a per-configuration folder.
    assert (stage / "OFX" / "LibreCamLens.ofx.bundle" / "Contents" / "Win64" / "LibreCamLens.ofx").is_file()
    assert not (names & {"dxcompiler.dll", "dxil.dll"}), "the DirectX shader compiler is not shipped"
    # Qt Network ships for the live connection (plain TCP on 127.0.0.1); no TLS library or TLS plugin does.
    tls = [n for n in names if n.lower().startswith(("libcrypto", "libssl", "qopensslbackend", "libpq"))]
    assert not tls, f"no TLS library ships: {tls}"
    for f in mc.MANIFEST["data_files"]:
        assert (stage / "share" / "doc" / "librecam" / f).is_file(), f
