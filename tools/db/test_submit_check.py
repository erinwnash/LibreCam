"""Tests for the community submission checks (chunk 12M)."""
import copy
import json
import sys
from pathlib import Path

import pytest
import yaml

HERE = Path(__file__).parent
sys.path.insert(0, str(HERE))
import submit_check as sc  # noqa: E402

SIGNED = "Add lens data\n\nSigned-off-by: A Contributor <a.contributor@example.org>\n"


def good():
    return {
        "schema_version": "0.1",
        "anonymised": True,
        "lens": {"maker": "Acme", "model": "Prime 35", "mount": "PL"},
        "setting": {"focal_mm": 35.0, "focus_m": 2.0, "aperture": 2.8},
        "squeeze": 1.0,
        "camera": {"body": "Acme One", "filmback_mm": {"width": 24.0, "height": 12.0}},
        "profile": {
            "schema_version": "0.1",
            "model": {"id": "brown_conrady", "version": 1},
            "parameters": [-0.08, 0.01, 0.0005, -0.0002],
            "covariance": [
                [1e-6, 0, 0, 0],
                [0, 1e-6, 0, 0],
                [0, 0, 1e-8, 0],
                [0, 0, 0, 1e-8],
            ],
            "provenance": "measured",
            "calibration": {"rms_px": 0.21, "views_used": 6},
        },
        "capture": {"software": "LibreCam 0.0.1"},
        "notes": "Shot on a tripod, 12 grid views.",
    }


def run(doc, **kw):
    kw.setdefault("commit_message", SIGNED)
    kw.setdefault("licence", "CC0-1.0")
    return sc.check_submission(doc, **kw)


def errors_of(report, check):
    return [e for e in report.errors if e.startswith(check + ":")]


def test_a_good_submission_passes():
    report = run(good())
    assert report.ok, report.errors
    assert report.warnings == []


def test_schema_violations_are_reported_and_stop_the_other_checks():
    doc = good()
    del doc["profile"]["parameters"]
    report = run(doc)
    assert errors_of(report, "schema")
    assert not errors_of(report, "residual")  # not checked on a malformed file
    assert not run("not an object").ok


@pytest.mark.parametrize("mutate,expected", [
    (lambda d: d.update(anonymised=False), "not marked anonymised"),
    (lambda d: d.pop("anonymised"), "not marked anonymised"),
    (lambda d: d["capture"].update(author="Someone"), "capture.author"),
    (lambda d: d["capture"].update(host="workstation"), "capture.host"),
    (lambda d: d["capture"].update(created="2026-11-13"), "capture.created"),
    (lambda d: d["capture"].update(source_files=["/home/me/shot.exr"]), "source_files"),
    (lambda d: d["lens"].update(serial="SN-1"), "lens.serial"),
    (lambda d: d.update(secret_field=1), "secret_field"),
    (lambda d: d.update(notes="from /home/someone/shots/a.exr"), "file path"),
    (lambda d: d.update(notes=r"from C:\shots\a.exr"), "file path"),
    (lambda d: d.update(notes="mail me at a@b.org"), "e-mail"),
])
def test_anything_identifying_is_refused(mutate, expected):
    doc = good()
    mutate(doc)
    report = run(doc)
    assert any(expected in e for e in errors_of(report, "anonymised")), report.errors


def test_notes_that_only_look_like_prose_are_fine():
    doc = good()
    doc["notes"] = "Measured at f/2.8 using a 9x6 checkerboard; focus at 2 m / 6 ft."
    assert run(doc).ok


def test_the_lens_must_be_identifiable():
    doc = good()
    doc["lens"]["maker"] = " "
    del doc["setting"]["focal_mm"]
    report = run(doc)
    messages = " ".join(errors_of(report, "identity"))
    assert "lens.maker" in messages and "focal_mm" in messages
    doc = good()
    del doc["lens"]["mount"]
    report = run(doc)
    assert report.ok and any("mount" in w for w in report.warnings)


@pytest.mark.parametrize("provenance", ["estimated", "generic", "family", "community", "solved"])
def test_only_measured_data_is_accepted(provenance):
    doc = good()
    doc["profile"]["provenance"] = provenance
    assert errors_of(run(doc), "provenance")


def test_parameters_must_be_plausible():
    doc = good()
    doc["profile"]["parameters"][0] = 25.0
    assert any("implausibly large" in e for e in errors_of(run(doc), "bounds"))
    doc = good()
    doc["profile"]["parameters"][0] = 3.0
    report = run(doc)
    assert report.ok and any("large" in w for w in report.warnings)
    doc = good()
    doc["squeeze"] = 9.0
    assert any("squeeze" in e for e in errors_of(run(doc), "bounds"))


def test_the_covariance_must_be_a_covariance():
    doc = good()
    doc["profile"]["covariance"][0][1] = 1e-7  # asymmetric
    assert any("symmetric" in e for e in errors_of(run(doc), "bounds"))

    doc = good()
    doc["profile"]["covariance"][2][2] = -1e-8
    assert any("negative variance" in e for e in errors_of(run(doc), "bounds"))

    doc = good()
    doc["profile"]["covariance"][0][1] = doc["profile"]["covariance"][1][0] = 5e-6  # |c| > sqrt(ab)
    assert any("positive semi-definite" in e for e in errors_of(run(doc), "bounds"))

    doc = good()
    doc["profile"]["covariance"] = [[1.0]]
    assert any("not 4 x 4" in e for e in errors_of(run(doc), "bounds"))

    doc = good()
    del doc["profile"]["covariance"]
    report = run(doc)
    assert report.ok and any("no covariance" in w for w in report.warnings)


def test_a_valid_correlated_covariance_passes():
    doc = good()
    doc["profile"]["covariance"][0][1] = doc["profile"]["covariance"][1][0] = 5e-7
    assert run(doc).ok


def test_the_fit_quality_must_be_recorded_and_good():
    doc = good()
    del doc["profile"]["calibration"]
    assert errors_of(run(doc), "residual")
    doc = good()
    doc["profile"]["calibration"]["rms_px"] = 1.7
    assert any("above the limit" in e for e in errors_of(run(doc), "residual"))
    assert run(doc, max_rms=2.0).ok
    doc = good()
    doc["profile"]["calibration"]["rms_px"] = 0.7
    report = run(doc)
    assert report.ok and any("high" in w for w in report.warnings)
    doc = good()
    doc["profile"]["calibration"]["rms_px"] = -1
    assert errors_of(run(doc), "residual")
    doc = good()
    doc["profile"]["calibration"]["views_used"] = 1
    report = run(doc)
    assert report.ok and any("only 1 view" in w for w in report.warnings)


def test_an_identical_submission_is_a_duplicate():
    other = good()
    report = run(good(), others=[("earlier.json", other)])
    assert any("identical to earlier.json" in e for e in errors_of(report, "duplicates"))
    # Cosmetic differences do not hide it.
    shouted = good()
    shouted["lens"]["maker"] = "  ACME "
    assert errors_of(run(shouted, others=[("earlier.json", other)]), "duplicates")


def test_a_near_duplicate_is_flagged_for_the_reviewer():
    other = good()
    other["profile"]["parameters"][0] = -0.0805
    other["setting"]["focal_mm"] = 35.2
    report = run(good(), others=[("earlier.json", other)])
    assert report.ok  # not an error, a warning
    assert any("very close to earlier.json" in w for w in report.warnings)


def test_the_same_lens_at_another_setting_is_not_a_duplicate():
    other = good()
    other["setting"]["focal_mm"] = 50.0
    report = run(good(), others=[("earlier.json", other)])
    assert report.ok and report.warnings == []
    other = good()
    other["lens"]["model"] = "Prime 50"
    assert run(good(), others=[("earlier.json", other)]).warnings == []


def test_same_lens_and_setting_with_different_numbers_asks_for_review():
    other = good()
    other["profile"]["parameters"] = [-0.2, 0.05, 0.001, 0.0]
    report = run(good(), others=[("earlier.json", other)])
    assert report.ok and any("already covers" in w for w in report.warnings)


def test_existing_records_are_compared(tmp_path):
    (tmp_path / "lenses.yaml").write_text(yaml.safe_dump({
        "schema_version": "0.1",
        "records": [{
            "id": "acme-prime-35", "maker": "Acme", "model": "Prime 35", "mount": "PL",
            "focal_length_mm": {"min": 35.0, "max": 35.0},
            "distortion": {"model": {"id": "brown_conrady", "version": 1}, "samples": [{
                "at": {"focal_mm": 35.0, "focus_m": 2.0, "aperture": 2.8},
                "parameters": [-0.08, 0.01, 0.0005, -0.0002], "sigma": [0.01] * 4}]},
            "provenance": "measured", "licence": "CC0-1.0", "sources": ["https://example.org/a"],
        }],
    }), encoding="utf-8")
    existing = sc.load_existing([tmp_path])
    assert existing and existing[0][0] == "lenses.yaml:acme-prime-35"
    # The same numbers are the same data...
    assert any("identical to lenses.yaml:acme-prime-35" in e
               for e in errors_of(run(good(), others=existing), "duplicates"))
    # ...and slightly different ones are close enough for a reviewer to look.
    nearly = good()
    nearly["profile"]["parameters"][0] = -0.0805
    report = run(nearly, others=existing)
    assert report.ok
    assert any("very close to lenses.yaml:acme-prime-35" in w for w in report.warnings)
    assert sc.load_existing([tmp_path / "missing"]) == []


@pytest.mark.parametrize("message,ok", [
    (SIGNED, True),
    ("Subject\n\nSigned-off-by: Name <n@x.org>", True),
    ("Subject only\n", False),
    ("Signed-off-by: no email here\n", False),
    ("Signed-off-by:  <n@x.org>\n", False),
    (None, False),
])
def test_the_commit_message_needs_a_sign_off(message, ok):
    report = run(good(), commit_message=message)
    assert (not errors_of(report, "sign-off")) == ok


def test_the_licence_must_be_one_the_database_accepts():
    assert "CC0-1.0" in sc.accepted_licences()
    for bad in ("GPL-3.0", "CC-BY-NC-4.0", "proprietary", ""):
        assert errors_of(run(good(), licence=bad), "sign-off")
    assert errors_of(run(good(), licence=None), "sign-off")
    for fine in sc.accepted_licences():
        assert run(good(), licence=fine).ok


def test_cli_on_files(tmp_path, capsys):
    path = tmp_path / "sub.json"
    path.write_text(json.dumps(good()), encoding="utf-8")
    message = tmp_path / "msg.txt"
    message.write_text(SIGNED, encoding="utf-8")
    empty = tmp_path / "none"
    empty.mkdir()
    base = [str(path), "--existing", str(empty), "--commit-message", str(message),
            "--licence", "CC0-1.0"]
    assert sc.main(base) == 0
    assert "sub.json: OK" in capsys.readouterr().out

    bad = copy.deepcopy(good())
    bad["anonymised"] = False
    path.write_text(json.dumps(bad), encoding="utf-8")
    assert sc.main(base) == 1
    assert "FAILED" in capsys.readouterr().out

    assert sc.main([str(tmp_path / "nope.json")]) == 2
    path.write_text("{not json", encoding="utf-8")
    assert sc.main(base) == 2
    assert sc.main([str(path), "--commit-message", str(tmp_path / "gone.txt")]) == 2


def test_cli_finds_duplicates_between_files(tmp_path, capsys):
    a, b = tmp_path / "a.json", tmp_path / "b.json"
    a.write_text(json.dumps(good()), encoding="utf-8")
    b.write_text(json.dumps(good()), encoding="utf-8")
    message = tmp_path / "msg.txt"
    message.write_text(SIGNED, encoding="utf-8")
    code = sc.main([str(a), str(b), "--existing", str(tmp_path / "x"), "--commit-message",
                    str(message), "--licence", "CC0-1.0"])
    assert code == 1
    assert "identical to" in capsys.readouterr().err


def test_the_real_schemas_load():
    schema = sc.load_schema()
    assert schema["properties"]["profile"]["title"].startswith("LibreCam lens profile")
