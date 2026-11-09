"""Tests for the S00 gate script (chunk 00G)."""
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).parent
sys.path.insert(0, str(HERE))
import run_s00_gate as gate  # noqa: E402


def test_identity_check_accepts_zeros_and_rejects_nonzero():
    zeros = {k: 0.0 for k in gate.GOLDEN}
    assert gate.check_identity(zeros) == []
    bad = dict(zeros, point_rmse=1e-3)
    failures = gate.check_identity(bad)
    assert len(failures) == 1 and "point_rmse" in failures[0]


def test_perturbed_check_accepts_golden_and_rejects_drift():
    assert gate.check_perturbed(dict(gate.GOLDEN)) == []
    drift = dict(gate.GOLDEN, point_rmse=gate.GOLDEN["point_rmse"] * 1.01)
    failures = gate.check_perturbed(drift)
    assert len(failures) == 1 and "point_rmse" in failures[0]


def test_missing_binary_is_reported(tmp_path, capsys):
    code = gate.main(["--validate-bin", str(tmp_path / "does-not-exist")])
    assert code == 2
    assert "not found" in capsys.readouterr().out


def test_full_gate_when_binary_is_built():
    binary = gate.find_validate_binary(None)
    if binary is None:
        pytest.skip("librecam-validate is not built in build/ (SKIPPED, not passed)")
    assert gate.main(["--validate-bin", str(binary)]) == 0
