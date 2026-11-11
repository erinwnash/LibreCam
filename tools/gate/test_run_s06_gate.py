"""Tests for the S06 gate script (chunk 06H)."""
import json
import stat
import sys
from pathlib import Path

HERE = Path(__file__).parent
sys.path.insert(0, str(HERE))
import run_s06_gate as gate  # noqa: E402

BASELINES = {"classes": {}, "gate": {"interactive_fps": 10, "interactive_trackers_per_frame": 5000}}


def result(zncc, with_gpu=True):
    out = {"build": "debug", "cpu": {"device": "cpu", "trackers": 100,
                                     "results": {"zncc_trackers_per_s": 100.0}}}
    if with_gpu:
        out["gpu"] = {"device": "vulkan: Test GPU", "trackers": 5000,
                      "results": {"zncc_trackers_per_s": zncc}}
    return out


def test_summary_parsing():
    assert gate.parse_summary("test cases:  4 |  3 passed | 1 skipped") == (4, 3, 0, 1)
    assert gate.parse_summary("test cases: 12 | 10 passed | 2 failed") == (12, 10, 2, 0)
    assert gate.parse_summary("All tests passed (30 assertions in 3 test cases)") == (3, 3, 0, 0)
    assert gate.parse_summary("nothing useful") is None


def test_throughput_needs_a_vulkan_device_unless_allowed():
    ok, message = gate.check_throughput(result(0, with_gpu=False), BASELINES, False)
    assert not ok and "NOT MEASURED" in message
    ok, message = gate.check_throughput(result(0, with_gpu=False), BASELINES, True)
    assert ok and "allowed" in message


def test_throughput_threshold_comes_from_the_baselines_file():
    assert gate.check_throughput(result(60000.0), BASELINES, False)[0]
    ok, message = gate.check_throughput(result(40000.0), BASELINES, False)
    assert not ok and "50000" in message
    loose = {"classes": {}, "gate": {"interactive_fps": 1, "interactive_trackers_per_frame": 1000}}
    assert gate.check_throughput(result(40000.0), loose, False)[0]


def test_a_software_device_is_not_measured_unless_the_baselines_require_it():
    soft = result(10.0)
    soft["gpu"]["device"] = "vulkan: llvmpipe (LLVM 23, 256 bits)"
    ok, message = gate.check_throughput(soft, BASELINES, False)
    assert ok and "software device" in message
    required = dict(BASELINES, gate=dict(BASELINES["gate"], throughput_required=True))
    assert not gate.check_throughput(soft, required, False)[0]


def test_throughput_regression_against_a_recorded_baseline_fails():
    recorded = dict(BASELINES, classes={"vulkan: Test GPU/debug": {"zncc_trackers_per_s": 200000.0}})
    ok, message = gate.check_throughput(result(60000.0), recorded, False)
    assert not ok and "regression" in message


def fake_tests(tmp_path, output, code=0):
    script = tmp_path / "fake-tests"
    script.write_text(f"#!{sys.executable}\nimport sys\nprint({output!r})\nsys.exit({code})\n")
    script.chmod(script.stat().st_mode | stat.S_IEXEC)
    return str(script)


def test_skipped_gpu_parity_is_not_a_pass(tmp_path):
    skipped = fake_tests(tmp_path, "test cases:  14 |  12 passed | 2 skipped")
    ok, message = gate.check_parity(skipped, allow_no_gpu=False)
    assert not ok and "SKIPPED" in message
    ok, message = gate.check_parity(skipped, allow_no_gpu=True)
    assert ok and "allowed" in message


def test_parity_failures_fail_and_clean_runs_pass(tmp_path):
    failing = fake_tests(tmp_path, "test cases:  14 |  13 passed | 1 failed", code=1)
    assert not gate.check_parity(failing, allow_no_gpu=True)[0]
    clean = fake_tests(tmp_path, "All tests passed (200 assertions in 14 test cases)")
    assert gate.check_parity(clean, allow_no_gpu=False)[0]
    assert gate.check_fallback(clean, "linux-debug", quick=True)[0]


def test_baselines_file_in_the_repo_parses_with_the_gate_section():
    data = gate.gpu_bench.load_baselines(gate.gpu_bench.BASELINES)
    assert data["gate"]["interactive_trackers_per_frame"] >= 1000
    json.dumps(data)
