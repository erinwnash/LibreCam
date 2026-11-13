"""Tests for the S11 gate script (chunk 11J)."""

from __future__ import annotations

from pathlib import Path
import stat
import sys

import pytest

HERE = Path(__file__).parent
sys.path.insert(0, str(HERE))
import run_s11_gate as gate  # noqa: E402

REPO = Path(__file__).resolve().parents[2]


def fake_ctest(tmp_path: Path, tests: int, failed: int = 0, list_ok: bool = True) -> str:
    """A ctest stand-in: `-N` lists `tests`, a real run reports `failed` failures."""
    script = tmp_path / "fake_ctest.sh"
    list_cmd = f'echo "Total Tests: {tests}"' if list_ok else "echo nonsense; exit 1"
    percent = 100 * (tests - failed) // max(tests, 1)
    if failed:
        run_cmd = (
            f'echo "{percent}% tests passed, {failed} tests failed out of {tests}"; '
            'echo "      1 - broken test (Failed)"; exit 8'
        )
    else:  # ctest words the all-green line differently
        run_cmd = f'echo "{percent}% tests passed out of {tests}"; exit 0'
    script.write_text(
        '#!/usr/bin/env bash\n'
        'for a in "$@"; do if [ "$a" = "-N" ]; then ' + list_cmd + '; exit $?; fi; done\n'
        + run_cmd + "\n",
        encoding="utf-8",
    )
    script.chmod(script.stat().st_mode | stat.S_IEXEC)
    return str(script)


def tree_with_build(tmp_path: Path) -> Path:
    (tmp_path / "build" / gate.PRESET).mkdir(parents=True)
    return tmp_path


SUITE = gate.Suite("demo", "demo", 3)


def test_suites_cover_the_sprint():
    names = " ".join(s.name for s in gate.SUITES)
    for word in ("graph", "tracking", "lens", "wizard", "parity", "stabilisation", "plugin"):
        assert word in names
    assert all(s.min_tests > 0 for s in gate.SUITES)
    assert any(s.regex == "s11_parity" for s in gate.SUITES)


def test_a_green_suite_passes(tmp_path):
    result = gate.run_suite(fake_ctest(tmp_path, 5), SUITE, tmp_path)
    assert (result.found, result.failed) == (5, 0)
    assert gate.judge([result], [SUITE]) == []


def test_a_failing_suite_is_reported_with_the_test_name(tmp_path):
    result = gate.run_suite(fake_ctest(tmp_path, 5, failed=2), SUITE, tmp_path)
    assert result.failed == 2
    problems = gate.judge([result], [SUITE])
    assert len(problems) == 1 and "2 failed" in problems[0] and "broken test" in problems[0]


def test_lost_tests_do_not_pass_silently(tmp_path):
    result = gate.run_suite(fake_ctest(tmp_path, 2), SUITE, tmp_path)  # fewer than the minimum 3
    problems = gate.judge([result], [SUITE])
    assert problems and "expected at least 3" in problems[0]


def test_a_suite_that_matches_nothing_fails(tmp_path):
    result = gate.run_suite(fake_ctest(tmp_path, 0), SUITE, tmp_path)
    problems = gate.judge([result], [SUITE])
    assert problems and "no tests found" in problems[0]


def test_an_unlistable_suite_fails(tmp_path):
    result = gate.run_suite(fake_ctest(tmp_path, 5, list_ok=False), SUITE, tmp_path)
    assert gate.judge([result], [SUITE])


def test_missing_ctest_is_a_setup_error(tmp_path, capsys):
    assert gate.main(["--ctest", "/no/such/ctest", "--repo", str(tmp_path)]) == 2
    assert "ctest not found" in capsys.readouterr().err


def test_missing_build_tree_is_a_setup_error(tmp_path, capsys):
    code = gate.main(["--ctest", fake_ctest(tmp_path, 99), "--repo", str(tmp_path)])
    assert code == 2
    assert "no build tree" in capsys.readouterr().err


def test_main_passes_with_a_green_fake_ctest(tmp_path, capsys):
    repo = tree_with_build(tmp_path)
    code = gate.main(["--ctest", fake_ctest(tmp_path, 100), "--repo", str(repo), "--skip-python"])
    assert code == 0
    assert "S11 Gate PASS" in capsys.readouterr().out


def test_main_fails_with_a_red_fake_ctest(tmp_path, capsys):
    repo = tree_with_build(tmp_path)
    code = gate.main(["--ctest", fake_ctest(tmp_path, 100, failed=1), "--repo", str(repo),
                      "--skip-python"])
    assert code == 1
    assert "S11 gate failed" in capsys.readouterr().err


@pytest.mark.skipif(not (REPO / "build" / gate.PRESET).is_dir(), reason="no build tree")
def test_the_real_gate_passes_on_a_built_tree():
    assert gate.main([]) == 0
