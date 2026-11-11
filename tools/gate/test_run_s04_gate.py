"""Tests for the S04 gate script (chunk 04P)."""
import sys
from pathlib import Path

HERE = Path(__file__).parent
sys.path.insert(0, str(HERE))
import run_s04_gate as gate  # noqa: E402


def result(**overrides):
    base = {"converged": True, "estimated": ["focal_length_px", "principal_point", "lens"],
            "field_error_max_px": 1.0, "oracle_field_error_max_px": 0.5, "oracle_available": True,
            "warnings": [], "selected_model": "k1", "rms_px": 0.3,
            "focal": {"truth_px": 1500.0, "estimate_px": 1500.5, "sigma_px": 1.0}}
    base.update(overrides)
    return base


def test_corpus_is_well_formed_and_has_a_degenerate_shot():
    shots = gate.load_corpus()
    assert len({s["id"] for s in shots}) == len(shots)
    for s in shots:
        assert {"id", "lens", "lens_params", "scenario", "seed", "noise_px"} <= set(s)
    assert any(s.get("expect_warnings") for s in shots)
    assert any(s["lens"] == "identity" for s in shots)  # A lens-free plate must not be overfit.


def test_a_clean_result_has_no_problems():
    assert gate.check_shot({"forbid_critical": True}, result()) == []


def test_problems_are_reported():
    shot = {"forbid_critical": True}
    assert "did not converge" in gate.check_shot(shot, result(converged=False))
    assert any("estimated" in p for p in gate.check_shot(shot, result(estimated=["lens"])))
    assert any("camera error" in p for p in gate.check_shot(shot, result(field_error_max_px=9.0)))
    critical = result(warnings=[{"code": "focal_depth_ambiguity", "severity": "critical"}])
    assert any("critical" in p for p in gate.check_shot(shot, critical))


def test_the_focal_uncertainty_must_cover_the_focal_error():
    shot = {"forbid_critical": True}
    off = result(focal={"truth_px": 1500.0, "estimate_px": 1510.0, "sigma_px": 1.0})
    assert any("not credible" in p for p in gate.check_shot(shot, off))
    wide = result(focal={"truth_px": 1500.0, "estimate_px": 1510.0, "sigma_px": 5.0})
    assert gate.check_shot(shot, wide) == []


def test_stress_shots_get_a_larger_but_finite_allowance():
    shot = {"stress": True}
    assert gate.check_shot(shot, result(field_error_max_px=3.0)) == []
    assert gate.check_shot(shot, result(field_error_max_px=5.0)) != []


def test_expected_warnings_must_be_raised_and_allow_a_larger_error():
    shot = {"expect_warnings": ["low_parallax"]}
    weak = result(field_error_max_px=8.0)
    assert any("low_parallax" in p for p in gate.check_shot(shot, weak))
    raised = result(field_error_max_px=8.0, warnings=[{"code": "low_parallax", "severity": "warning"}])
    assert gate.check_shot(shot, raised) == []


def test_overfit_is_excess_over_the_oracle_and_degenerate_shots_are_left_out():
    over = result(field_error_max_px=6.0, oracle_field_error_max_px=0.5)
    fine = result(field_error_max_px=3.0, oracle_field_error_max_px=0.5)
    assert gate.is_overfit(over) and not gate.is_overfit(fine)
    assert not gate.is_overfit(result(oracle_available=False, field_error_max_px=50.0))
    assert gate.overfit_rate({"a": over, "b": fine}) == 0.5
    assert gate.overfit_rate({"a": over, "b": fine}, degenerate_ids={"a"}) == 0.0
    assert gate.overfit_rate({}) == 0.0


def test_missing_binary_is_a_setup_error(tmp_path):
    assert gate.main(["--validate-bin", str(tmp_path / "nope")]) == 2
