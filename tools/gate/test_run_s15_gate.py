"""S15 gate: the readers agree with a real dump; a wrong file fails; skips are counted last."""
import json
import os
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).parent
sys.path.insert(0, str(HERE))
import run_s15_gate as gate  # noqa: E402
from readers import plain, yup  # noqa: E402
from readers.common import Check  # noqa: E402

BINARY = gate.find_test_binary(gate.REPO)
needs_binary = pytest.mark.skipif(BINARY is None, reason="librecam_tests is not built (SKIPPED)")


@pytest.fixture(scope="module")
def dump(tmp_path_factory):
    folder = tmp_path_factory.mktemp("s15")
    assert gate.dump_scene(BINARY, folder) is None
    return folder


@needs_binary
def test_the_plain_readers_agree_with_the_truth(dump):
    truth = json.loads((dump / "truth.json").read_text())
    for check in (plain.check_json(dump, truth), plain.check_csv(dump, truth), plain.check_chan(dump, truth),
                  yup.check_nuke(dump, truth)):
        assert check.status == "PASS", check


@needs_binary
def test_a_changed_file_is_caught(dump, tmp_path):
    folder = tmp_path / "copy"
    shutil.copytree(dump, folder)
    path = folder / "chan" / "camera.chan"
    lines = path.read_text().splitlines()
    first = lines[0].split()
    first[1] = str(float(first[1]) + 0.01)  # move the camera by a centimetre
    lines[0] = " ".join(first)
    path.write_text("\n".join(lines) + "\n")
    truth = json.loads((folder / "truth.json").read_text())
    assert plain.check_chan(folder, truth).status == "FAIL"


@needs_binary
def test_the_usd_reader_runs_or_says_why_not(dump):
    truth = json.loads((dump / "truth.json").read_text())
    check = yup.check_usd(dump, truth)
    assert check.status in ("PASS", "SKIPPED"), check
    if check.status == "SKIPPED":
        assert "pxr" in check.detail


def test_skips_are_counted_and_can_fail_the_gate():
    checks = [Check("a", "PASS", 1e-9, 1e-12, ""), Check("b", "SKIPPED", 0, 0, "not installed"),
              Check("c", "SKIPPED", 0, 0, "not installed")]
    assert gate.judge_checks(checks, None) == []
    assert gate.judge_checks(checks, 2) == []
    assert "2 readers were SKIPPED" in gate.judge_checks(checks, 1)[0]
    bad = checks + [Check("d", "FAIL", 1e-9, 1e-3, "off")]
    assert any(p.startswith("d:") for p in gate.judge_checks(bad, None))


def test_the_table_ends_with_the_skip_count(capsys):
    gate.print_table([Check("a", "PASS", 1e-9, 1e-12, ""), Check("b", "SKIPPED", 0, 0, "no tool")])
    assert capsys.readouterr().out.strip().splitlines()[-1] == "SKIPPED: 1 of 2 readers"
