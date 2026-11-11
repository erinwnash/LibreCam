"""Tests for the GPU benchmark runner (chunk 06G)."""
import json
import stat
import sys
from pathlib import Path

HERE = Path(__file__).parent
sys.path.insert(0, str(HERE))
import gpu_bench as bench  # noqa: E402

RESULT = {
    "build": "debug",
    "cpu": {"device": "cpu", "trackers": 100,
            "results": {"zncc_trackers_per_s": 100.0, "klt_trackers_per_s": 500.0,
                        "warp_megapixels_per_s": 4.0}},
}
BASELINES = {"classes": {"cpu/debug": {"zncc_trackers_per_s": 100.0, "klt_trackers_per_s": 500.0,
                                       "warp_megapixels_per_s": 4.0}}}


def scaled(factor):
    out = json.loads(json.dumps(RESULT))
    for key in out["cpu"]["results"]:
        out["cpu"]["results"][key] *= factor
    return out


def test_only_a_large_regression_fails():
    assert bench.check(scaled(1.0), BASELINES)[0] == []
    assert bench.check(scaled(0.71), BASELINES)[0] == []  # 29 % down: noise.
    failures, _ = bench.check(scaled(0.69), BASELINES)    # 31 % down: a regression.
    assert len(failures) == 3
    assert bench.check(scaled(3.0), BASELINES)[0] == []   # Faster is fine.


def test_a_class_without_a_baseline_passes_with_a_note():
    other = json.loads(json.dumps(RESULT))
    other["gpu"] = {"device": "vulkan: Some GPU", "trackers": 2000,
                    "results": {"zncc_trackers_per_s": 1.0}}
    failures, notes = bench.check(other, BASELINES)
    assert failures == []
    assert any("vulkan: Some GPU/debug" in n and "no baseline" in n for n in notes)


def test_hardware_lines_name_the_devices():
    lines = bench.hardware_lines(RESULT)
    assert any(line.startswith("host: ") for line in lines)
    assert any("cpu device: cpu" in line for line in lines)
    assert any("none usable" in line for line in lines)


def test_record_adds_the_classes_and_round_trips_through_the_file(tmp_path):
    path = tmp_path / "baselines.md"
    path.write_text("# Baselines\n\n```json\n{\"classes\": {}}\n```\n\nNotes stay.\n")
    data = bench.record(RESULT, bench.load_baselines(path))
    bench.save_baselines(path, data)
    assert "Notes stay." in path.read_text()
    assert bench.load_baselines(path)["classes"]["cpu/debug"]["zncc_trackers_per_s"] == 100.0


def fake_bench(tmp_path, factor):
    script = tmp_path / "fake-bench"
    script.write_text(f"#!{sys.executable}\nimport json\nprint(json.dumps({json.dumps(scaled(factor))}))\n")
    script.chmod(script.stat().st_mode | stat.S_IEXEC)
    return script


def test_main_exit_codes(tmp_path, capsys):
    baselines = tmp_path / "baselines.md"
    baselines.write_text("```json\n" + json.dumps(BASELINES) + "\n```\n")
    ok = bench.main(["--bench", str(fake_bench(tmp_path, 1.0)), "--baselines", str(baselines)])
    assert ok == 0
    assert "host: " in capsys.readouterr().out
    slow = bench.main(["--bench", str(fake_bench(tmp_path, 0.5)), "--baselines", str(baselines)])
    assert slow == 1
    assert "REGRESSION" in capsys.readouterr().out
    assert bench.main(["--bench", str(tmp_path / "missing"), "--baselines", str(baselines)]) == 2
