"""Tests for the S03 gate script (chunk 03K)."""
import random
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).parent
sys.path.insert(0, str(HERE))
import run_s03_gate as gate  # noqa: E402


def records_with_z(zs, family="brown_conrady", sigma=0.01):
    """Records whose z-score against truth 0 equals each value in zs."""
    return [(family, "k1", 0.0, z * sigma, sigma) for z in zs]


def calibrated_zs(n=400, seed=7):
    rng = random.Random(seed)
    return [rng.gauss(0.0, 1.0) for _ in range(n)]


def test_well_calibrated_samples_pass():
    summary = gate.summarise(records_with_z(calibrated_zs()))
    pooled = summary["brown_conrady"]["pooled"]
    assert 0.6 < pooled["within_1sigma"] < 0.76
    assert gate.coverage_failures(pooled) == []


def test_reports_bias_rms_and_coverage():
    summary = gate.summarise(records_with_z([0.5, 1.5, -0.5, -2.5]))
    pooled = summary["brown_conrady"]["pooled"]
    assert pooled["n"] == 4
    assert pooled["bias"] == pytest.approx(-0.0025)
    assert pooled["rms_error"] == pytest.approx(0.01 * (0.25 + 2.25 + 0.25 + 6.25) ** 0.5 / 2)
    assert pooled["within_1sigma"] == 0.5
    assert pooled["within_2sigma"] == 0.75
    assert "k1" in summary["brown_conrady"]["parameters"]


def test_overconfident_sigma_fails_coverage():
    zs = [3.0 * z for z in calibrated_zs()]  # reported sigma three times too small
    failures = gate.coverage_failures(gate.summarise(records_with_z(zs))["brown_conrady"]["pooled"])
    assert any("1-sigma" in f for f in failures) and any("2-sigma" in f for f in failures)


def test_underconfident_sigma_fails_coverage():
    zs = [0.2 * z for z in calibrated_zs()]  # reported sigma five times too large
    failures = gate.coverage_failures(gate.summarise(records_with_z(zs))["brown_conrady"]["pooled"])
    assert any("1-sigma" in f for f in failures)


def test_coverage_band_edges():
    def pooled(one, two):
        return {"n": 100, "within_1sigma": one, "within_2sigma": two}
    assert gate.coverage_failures(pooled(0.55, 0.90)) == []
    assert gate.coverage_failures(pooled(0.80, 0.99)) == []
    assert gate.coverage_failures(pooled(0.54, 0.95))
    assert gate.coverage_failures(pooled(0.81, 0.95))
    assert gate.coverage_failures(pooled(0.68, 0.89))
    assert gate.coverage_failures(pooled(0.68, 1.0))


def test_too_few_samples_is_a_failure():
    summary = gate.summarise(records_with_z(calibrated_zs(5)))
    assert gate.coverage_failures(summary["brown_conrady"]["pooled"])


def test_z_scores_skip_fixed_and_zero_sigma_parameters():
    params = [{"estimate": 1.1, "truth": 1.0, "sigma": 0.1, "free": True},
              {"estimate": 2.0, "truth": 1.0, "sigma": 0.0, "free": False},
              {"estimate": 2.0, "truth": 1.0, "sigma": 0.0, "free": True}]
    assert gate.z_scores(params) == [pytest.approx(1.0)]


def test_corpus_is_deterministic_and_nontrivial():
    a, b = gate.build_corpus(), gate.build_corpus()
    assert a == b
    assert {s["family"] for s in a} == set(gate.NOMINAL)
    assert len({s["id"] for s in a}) == len(a)
    assert all(any(p != 0.0 for p in s["lens_params"]) for s in a)


def test_missing_binary_is_a_setup_error(tmp_path, capsys):
    assert gate.main(["--validate-bin", str(tmp_path / "nope")]) == 2
    assert "not found" in capsys.readouterr().out


def test_real_recovery_on_one_family_when_built():
    binary = gate.find_validate_binary(None)
    if binary is None:
        pytest.skip("librecam-validate (Release) is not built (SKIPPED, not passed)")
    shot = next(s for s in gate.build_corpus() if s["family"] == "brown_conrady")
    import tempfile
    with tempfile.TemporaryDirectory() as tmp:
        _, doc, err = gate.run_shot(binary, shot, tmp)
    assert err is None
    assert doc["converged"] and not doc["rank_deficient"]
    params = doc["lens"]["parameters"]
    assert [p["name"] for p in params] == ["k1", "k2", "p1", "p2"]
    assert all(abs(p["estimate"] - p["truth"]) < 6 * p["sigma"] for p in params)
