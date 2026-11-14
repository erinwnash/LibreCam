"""Shared checks for the Windows and Linux packaging manifest tests (chunks 14A, 14B)."""
import fnmatch
import json
import os
import re
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
MANIFEST = json.loads((REPO / "packaging" / "bundled_libraries.json").read_text(encoding="utf-8"))
NOTICES = (REPO / "THIRD_PARTY_NOTICES.md").read_text(encoding="utf-8")


def notice_names():
    return sorted({lib["notice"] for lib in MANIFEST["libraries"] if lib.get("notice")})


def notice_rows():
    """Names in the first column of the notices tables, lower case."""
    return {m.group(1).strip().lower() for m in re.finditer(r"^\|\s*([^|]+?)\s*\|", NOTICES, re.MULTILINE)}


def has_notice(name):
    rows = notice_rows()
    n = name.lower()
    return any(n == r or n in r for r in rows)


def match(filename):
    """The manifest entry covering a shipped file name, or None."""
    low = filename.lower()
    for lib in MANIFEST["libraries"]:
        if fnmatch.fnmatch(low, lib["pattern"].lower()):
            return lib
    return None


def stage_dir():
    path = os.environ.get("LIBRECAM_STAGE")
    return Path(path) if path else None


def shipped_libraries(stage, suffixes):
    return sorted(p for p in stage.rglob("*") if p.is_file() and p.suffix.lower() in suffixes
                  or (p.is_file() and any(s in p.name.lower() for s in suffixes) and suffixes == (".so",)))


def unlisted(stage, suffixes):
    out = []
    for p in shipped_libraries(stage, suffixes):
        name = p.name
        # Plugins carry the application's or Qt's name; versioned .so names start with the library's.
        entry = match(name) or match(re.sub(r"^lib", "", name))
        if entry is None:
            out.append(str(p.relative_to(stage)))
    return out


def qt_is_dynamic():
    """No Qt static build anywhere in the build description."""
    problems = []
    presets = (REPO / "CMakePresets.json").read_text(encoding="utf-8")
    if re.search(r"x64-windows-static", presets):
        problems.append("a Windows preset uses a static triplet")
    for cmake in list((REPO / "src").rglob("CMakeLists.txt")) + [REPO / "CMakeLists.txt"]:
        text = cmake.read_text(encoding="utf-8")
        if re.search(r"QT_STATIC|Qt6::QWindowsIntegrationPlugin|qt_import_plugins", text):
            problems.append(f"{cmake.relative_to(REPO)} links Qt statically")
    vcpkg = json.loads((REPO / "vcpkg.json").read_text(encoding="utf-8"))
    gui = vcpkg.get("features", {}).get("gui", {})
    if "qtbase" not in json.dumps(gui):
        problems.append("the vcpkg gui feature does not provide qtbase")
    return problems
