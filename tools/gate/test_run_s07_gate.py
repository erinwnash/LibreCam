"""Tests for the S07 gate script (chunk 07R)."""
import json
import stat
import sys
from pathlib import Path

HERE = Path(__file__).parent
sys.path.insert(0, str(HERE))
import run_s07_gate as gate  # noqa: E402


def case(case_id="x", thresholds=None, **extra):
    return {"id": case_id, "metrics": ["abs_rotation_mean_deg"], "thresholds": thresholds or {},
            **extra}


def result(**metrics):
    return {"id": "x", "metrics": metrics or None, "error": None if metrics else "boom"}


def test_judge_passes_within_thresholds_and_fails_over_them():
    c = case(thresholds={"abs_rotation_mean_deg": 0.1})
    assert gate.judge(c, result(abs_rotation_mean_deg=0.05))[0] == "pass"
    status, failures = gate.judge(c, result(abs_rotation_mean_deg=0.2))
    assert status == "fail" and "abs_rotation_mean_deg" in failures[0]
    assert gate.judge(case(), result(abs_rotation_mean_deg=0.01))[0] == "fail"  # Nothing recorded.


def test_errors_and_expected_unsolved_cases():
    assert gate.judge(case(thresholds={"a": 1}), result())[0] == "error"
    unsolved = case(thresholds={"a": 1}, expected_to_solve=False)
    assert gate.judge(unsolved, result())[0] == "unsolved-expected"


def test_success_rate_ignores_expected_unsolved_cases():
    rows = [{"status": "pass"}, {"status": "pass"}, {"status": "fail"}, {"status": "unsolved-expected"}]
    assert abs(gate.success_rate(rows) - 2 / 3) < 1e-12
    assert gate.success_rate([]) == 0.0


def test_calibration_adds_margin_and_respects_floors():
    c = case()
    c["metrics"] = ["abs_rotation_mean_deg", "rel_rotation_mean_deg"]
    out = gate.calibrated(c, result(abs_rotation_mean_deg=0.2, rel_rotation_mean_deg=0.001))
    assert abs(out["abs_rotation_mean_deg"] - 0.3) < 1e-9
    assert out["rel_rotation_mean_deg"] == gate.FLOORS["rel_rotation_mean_deg"]


def test_command_carries_the_case_pipeline_options():
    args = gate.command("cli", Path("d"), case(pipeline={"variable_focal": True,
                                                         "rolling_shutter_readout": 0.5}))
    assert "--variable-focal" in args and args[args.index("--rolling-shutter-readout") + 1] == "0.5"
    assert "--variable-focal" not in gate.command("cli", Path("d"), case(pipeline={}))


def fake_cli(tmp_path, rotation):
    script = tmp_path / f"fake-validate-{rotation}"
    script.write_text(f"#!{sys.executable}\nimport json\nprint(json.dumps({{'metrics': "
                      f"{{'abs_rotation_mean_deg': {rotation}, 'rel_rotation_mean_deg': {rotation}}}}}))\n")
    script.chmod(script.stat().st_mode | stat.S_IEXEC)
    return str(script)


def tiny_corpus(tmp_path, thresholds):
    corpus = {"corpus": "t", "success_rate_target": 0.85, "cases": [
        {"id": "pure_pan", "targets_failure": "a failure worth naming here",
         "generate": {"scenario": "pan", "seed": 1, "frames": 20, "points": 30, "noise_px": 0.1},
         "pipeline": {}, "metrics": ["abs_rotation_mean_deg"], "thresholds": thresholds}]}
    path = tmp_path / "corpus.json"
    path.write_text(json.dumps(corpus))
    return path


def test_main_passes_fails_calibrates_and_records(tmp_path):
    cli = fake_cli(tmp_path, 0.05)
    results = tmp_path / "results.md"
    ok = gate.main(["--cli", cli, "--corpus", str(tiny_corpus(tmp_path, {"abs_rotation_mean_deg": 0.1})),
                    "--results", str(results), "--skip-slow-tests"])
    assert ok == 0
    text = results.read_text()
    assert "Success rate **100%**" in text and "pure_pan" in text
    bad = gate.main(["--cli", fake_cli(tmp_path, 0.5),
                     "--corpus", str(tiny_corpus(tmp_path, {"abs_rotation_mean_deg": 0.1})),
                     "--results", str(results), "--skip-slow-tests"])
    assert bad == 1
    corpus = tiny_corpus(tmp_path, {})
    assert gate.main(["--cli", cli, "--corpus", str(corpus), "--results", str(results),
                      "--calibrate", "--skip-slow-tests"]) == 0
    recorded = json.loads(corpus.read_text())["cases"][0]["thresholds"]
    assert abs(recorded["abs_rotation_mean_deg"] - 0.075) < 1e-9
    assert gate.main(["--cli", str(tmp_path / "missing"), "--corpus", str(corpus)]) == 2
