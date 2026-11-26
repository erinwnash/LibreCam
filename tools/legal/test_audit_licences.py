"""Tests for the licence audit (chunk 14C)."""
import json
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).parent
sys.path.insert(0, str(HERE))
import audit_licences as au  # noqa: E402


@pytest.mark.parametrize("field,expected", [
    ("MIT", au.PERMISSIVE),
    ("MIT (verified in vcpkg port metadata)", au.PERMISSIVE),
    ("BSD-3-Clause", au.PERMISSIVE),
    ("Apache-2.0", au.PERMISSIVE),
    ("BSL-1.0", au.PERMISSIVE),
    ("Apache-2.0 OR MIT", au.PERMISSIVE),
    ("Public domain (\"blessing\", verified)", au.PERMISSIVE),
    ("CC0-1.0", au.PERMISSIVE),
    ("Apache-2.0, with bundled SoftFloat and tables under BSD-3-Clause (read from the file)",
     au.PERMISSIVE),
    ("BSD-3-Clause (verified); its dependencies Imath BSD-3-Clause, expat MIT", au.PERMISSIVE),
    ("MPL-2.0 (verified)", au.WEAK),
    ("**LGPL-3.0** - dynamic linking required", au.WEAK),
    ("LGPL-2.1-or-later", au.WEAK),
    ("MIT AND MPL-2.0", au.WEAK),          # the stricter part decides
    ("GPL-3.0 OR MIT", au.PERMISSIVE),     # the project may choose MIT
])
def test_acceptable_and_weak_licences(field, expected):
    assert au.classify(field)[0] == expected


@pytest.mark.parametrize("field", [
    "GPL-2.0", "GPL-3.0-or-later", "AGPL-3.0", "SSPL-1.0", "CC-BY-NC-4.0", "CC-BY-SA-4.0",
    "ODbL-1.0", "Proprietary", "non-commercial use only", "MIT (links GPL code)",
    "MIT; but see the GPL-licensed plugin",
])
def test_banned_licences(field):
    assert au.classify(field)[0] == au.BANNED


@pytest.mark.parametrize("field", ["", "see website", "Custom licence 1.0", "TBD"])
def test_unrecognised_licences_fail(field):
    assert au.classify(field)[0] == au.UNKNOWN


def test_lgpl_is_not_mistaken_for_gpl():
    assert au.classify("LGPL-3.0")[0] == au.WEAK
    assert au.classify("LGPL-2.1")[0] == au.WEAK


NOTICES = """# Third-party notices

| Name | Version | Licence | Source | Use |
|---|---|---|---|---|
| Alpha | 1 | MIT | https://a | lib |
| Beta | 2 | LGPL-3.0 | https://b | gui |
| Gamma | 3 | MPL-2.0 | https://g | maths |

## Licence decisions (owner sign-off, 2026-11-11)

| Item | Decision |
|---|---|
| Beta (LGPL) | Approved when linked dynamically. |
| Gamma | Not approved yet. |
"""


def test_weak_copyleft_needs_an_approval_line():
    findings = au.audit(NOTICES, [])
    assert len(findings) == 1
    assert "Gamma" in findings[0] and "approval" in findings[0]


def test_approval_must_actually_approve():
    for decision in ("Not used.", "Dropped from the plan.", "Rejected.", "Not approved."):
        text = NOTICES.replace("| Gamma | Not approved yet. |", f"| Gamma | {decision} |")
        assert any("Gamma" in f for f in au.audit(text, [])), decision
    ok = NOTICES.replace("| Gamma | Not approved yet. |", "| Gamma (MPL) | Approved, unmodified. |")
    assert au.audit(ok, []) == []


def test_a_banned_or_unknown_row_is_reported_by_name():
    text = NOTICES + "| Delta | 4 | GPL-3.0 | https://d | x |\n| Eps | 5 | ??? | https://e | y |\n"
    # rows after the decisions table are libraries too only when they have 5 cells
    text = NOTICES.replace("## Licence decisions", "| Delta | 4 | GPL-3.0 | https://d | x |\n"
                           "| Eps | 5 | see website | https://e | y |\n\n## Licence decisions")
    findings = au.audit(text, [])
    assert any("Delta" in f and "not allowed" in f for f in findings)
    assert any("Eps" in f and "not recognised" in f for f in findings)


def test_an_unrecognised_licence_passes_only_with_owner_sign_off():
    text = NOTICES.replace("## Licence decisions", "| Runtime | 1 | Vendor terms | https://r | x |\n\n"
                           "## Licence decisions")
    assert any("Runtime" in f and "not recognised" in f for f in au.audit(text, []))
    signed = text.replace("| Gamma | Not approved yet. |", "| Gamma | Approved. |\n| Runtime (app-local) | Approved. |")
    assert au.audit(signed, []) == []


def test_every_dependency_must_be_recorded():
    findings = au.audit(NOTICES.replace("| Gamma | Not approved yet. |", "| Gamma | Approved. |"),
                        ["alpha", "beta", "mystery-lib"])
    assert findings == ["mystery-lib: in vcpkg.json but not in THIRD_PARTY_NOTICES.md"]


@pytest.mark.parametrize("vcpkg,notice", [
    ("eigen3", "Eigen"), ("nlohmann-json", "nlohmann/json"), ("sqlite3", "SQLite"),
    ("opencv4", "OpenCV"), ("ceres", "Ceres Solver"), ("yaml-cpp", "yaml-cpp"),
    ("openimageio", "OpenImageIO"), ("catch2", "Catch2"),
])
def test_dependency_names_match_their_notice_entries(vcpkg, notice):
    assert au.recorded(vcpkg, [notice])


def test_unrelated_names_do_not_match():
    assert not au.recorded("curl", ["Catch2", "Eigen"])


def test_empty_notices_are_a_finding():
    assert au.audit("# nothing here\n", ["x"]) == ["THIRD_PARTY_NOTICES.md lists no libraries"]


def test_vcpkg_names_reads_strings_and_objects(tmp_path):
    path = tmp_path / "vcpkg.json"
    path.write_text(json.dumps({"dependencies": ["a", {"name": "b", "features": ["x"]}]}))
    assert au.vcpkg_names(path) == ["a", "b"]


def test_cli(tmp_path, capsys):
    notices = tmp_path / "n.md"
    notices.write_text(NOTICES.replace("| Gamma | Not approved yet. |", "| Gamma | Approved. |"))
    vcpkg = tmp_path / "v.json"
    vcpkg.write_text(json.dumps({"dependencies": ["alpha"]}))
    assert au.main(["--notices", str(notices), "--vcpkg", str(vcpkg)]) == 0
    assert "OK" in capsys.readouterr().out
    assert au.main(["--notices", str(notices), "--vcpkg", str(vcpkg), "--list"]) == 0
    assert "weak-copyleft  Beta" in capsys.readouterr().out
    notices.write_text(NOTICES)
    assert au.main(["--notices", str(notices), "--vcpkg", str(vcpkg)]) == 1
    assert "FAILED" in capsys.readouterr().err
    assert au.main(["--notices", str(tmp_path / "missing.md")]) == 2


def test_the_real_notices_pass():
    assert au.main([]) == 0
