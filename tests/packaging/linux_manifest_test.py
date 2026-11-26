"""Linux packaging manifest checks (chunk 14B). With LIBRECAM_STAGE set (an AppDir's usr/) they also
check the staged tree."""
import os
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).parent))
import manifest_common as mc  # noqa: E402

PKG = mc.REPO / "packaging" / "linux"


def test_the_script_is_executable_and_stops_cleanly_without_tools():
    script = PKG / "appimage.sh"
    assert os.access(script, os.X_OK)
    text = script.read_text(encoding="utf-8")
    assert "set -euo pipefail" in text and "cmake --install" in text and "exit 3" in text
    assert "linuxdeploy" in text and "appimagetool" in text


def test_the_desktop_file_names_the_program_and_an_icon_that_exists():
    desktop = (PKG / "librecam.desktop").read_text(encoding="utf-8")
    assert "Exec=librecam_gui" in desktop and "Icon=librecam" in desktop and "Type=Application" in desktop
    assert (PKG / "librecam.svg").is_file()


def test_bundled_libraries_have_notices_and_qt_is_dynamic():
    assert [n for n in mc.notice_names() if not mc.has_notice(n)] == []
    assert mc.qt_is_dynamic() == []


def test_the_install_rules_install_the_programs_the_notices_and_an_rpath():
    app = (mc.REPO / "src" / "app" / "CMakeLists.txt").read_text(encoding="utf-8")
    assert "install(TARGETS librecam_gui" in app and "INSTALL_RPATH" in app
    assert "THIRD_PARTY_NOTICES.md" in app
    assert "docs/user/librecam-user-guide.html" in app  # the user guide ships beside the notices
    assert "install(TARGETS librecam " in (mc.REPO / "src" / "cli" / "CMakeLists.txt").read_text(encoding="utf-8")


def test_a_staged_tree_has_no_unlisted_library():
    stage = mc.stage_dir()
    if stage is None or not stage.is_dir():
        pytest.skip("SKIPPED: set LIBRECAM_STAGE to the AppDir's usr/")
    assert mc.unlisted(stage, (".so",)) == []
    assert (stage / "bin" / "librecam_gui").is_file()
