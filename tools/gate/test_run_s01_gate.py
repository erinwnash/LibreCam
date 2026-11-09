"""Tests for the S01 gate script (chunk 01J)."""
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).parent
sys.path.insert(0, str(HERE))
import run_s01_gate as gate  # noqa: E402

GOOD = {
    "reprojection_rms_px": 0.6, "abs_translation_rmse": 0.002, "abs_rotation_mean_deg": 0.05,
    "point_rmse": 0.004, "point_median_error": 0.002,
}
CLEAN_SHOT = {"noise_px": 0.5, "outlier_fraction": 0.0}
OUTLIER_SHOT = {"noise_px": 0.5, "outlier_fraction": 0.15}


def test_good_metrics_pass_absolute_checks():
    assert gate.absolute_failures(CLEAN_SHOT, GOOD) == []


def test_subpixel_limit_applies_only_to_outlier_free_shots():
    bad = dict(GOOD, reprojection_rms_px=5.0)
    assert any("sub-pixel" in f for f in gate.absolute_failures(CLEAN_SHOT, bad))
    assert gate.absolute_failures(OUTLIER_SHOT, bad) == []  # outliers legitimately inflate it


def test_pose_and_point_caps():
    for key, value in (("abs_rotation_mean_deg", 2.0), ("abs_translation_rmse", 1.0),
                       ("point_median_error", 0.5), ("point_rmse", 3.0)):
        failures = gate.absolute_failures(CLEAN_SHOT, dict(GOOD, **{key: value}))
        assert failures, key


def test_regression_check_against_recorded_thresholds():
    recorded = {"point_rmse": 0.01, "abs_translation_rmse": 0.01}
    assert gate.regression_failures(GOOD, recorded) == []
    worse = dict(GOOD, point_rmse=0.02)
    failures = gate.regression_failures(worse, recorded)
    assert len(failures) == 1 and "point_rmse" in failures[0]


def test_calibration_applies_margin_and_floor():
    t = gate.thresholds_from_metrics(dict(GOOD, point_rmse=0.004, abs_rotation_mean_deg=0.0))
    assert t["point_rmse"] == pytest.approx(0.006)
    assert t["abs_rotation_mean_deg"] == gate.CALIBRATION_FLOOR["abs_rotation_mean_deg"]


def test_missing_binary_is_a_setup_error(tmp_path, capsys):
    assert gate.main(["--validate-bin", str(tmp_path / "nope")]) == 2
    assert "not found" in capsys.readouterr().out


def test_real_solver_on_one_shot_when_built():
    binary = gate.find_validate_binary(None)
    if binary is None:
        pytest.skip("librecam-validate is not built (SKIPPED, not passed)")
    assert gate.main(["--validate-bin", str(binary), "--only", "dolly_n0.5_o0", "--jobs", "1"]) == 0
