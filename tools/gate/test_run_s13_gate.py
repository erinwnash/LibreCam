"""Tests for the S13 gate script (chunk 13K)."""

from __future__ import annotations

import json
from pathlib import Path
import sys

HERE = Path(__file__).parent
sys.path.insert(0, str(HERE))
import run_s13_gate as gate  # noqa: E402
import test_run_s11_gate as helpers  # noqa: E402


def test_suites_cover_the_sprint():
    names = " ".join(s.name for s in gate.SUITES)
    for word in ("rig", "photometric", "non-rigid", "breathing", "fuzz", "replay", "performance"):
        assert word in names


def test_record_writes_threshold_and_last_pass(tmp_path):
    results = [gate.base.SuiteResult(s.name, s.min_tests + 1, 0, "") for s in gate.SUITES]
    path = tmp_path / "t.json"
    gate.record(results, "abc1234", path)
    doc = json.loads(path.read_text())
    for s in gate.SUITES:
        m = doc["metrics"][s.name]
        assert m["threshold_min_tests"] == s.min_tests
        assert m["last_pass_tests"] == s.min_tests + 1
        assert m["last_pass_commit"] == "abc1234"
    assert gate.unrecorded(doc) == []


def test_missing_records_are_named():
    assert gate.unrecorded({"metrics": {}}) == [s.name for s in gate.SUITES]


def test_no_build_tree_is_a_setup_error(tmp_path):
    assert gate.main(["--repo", str(tmp_path), "--ctest", helpers.fake_ctest(tmp_path, 20)]) == 2


def test_a_green_fake_run_passes_with_records_and_fails_without(tmp_path, monkeypatch):
    repo = helpers.tree_with_build(tmp_path)
    ctest = helpers.fake_ctest(tmp_path, 30)
    monkeypatch.setattr(gate, "THRESHOLDS", tmp_path / "none.json")
    monkeypatch.setattr(gate, "load_thresholds", lambda path=None: {"metrics": {}})
    assert gate.main(["--repo", str(repo), "--ctest", ctest, "--skip-python"]) == 1  # nothing recorded
    assert gate.main(["--repo", str(repo), "--ctest", ctest, "--skip-python", "--record"]) == 0


def test_a_failing_suite_fails_the_gate(tmp_path):
    repo = helpers.tree_with_build(tmp_path)
    assert gate.main(["--repo", str(repo), "--ctest", helpers.fake_ctest(tmp_path, 30, failed=1),
                      "--skip-python"]) == 1
