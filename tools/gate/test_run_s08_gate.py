"""Tests for the S08 gate script (chunk 08L)."""

from __future__ import annotations

import os
from pathlib import Path
import stat
import sys
import pytest

HERE = Path(__file__).parent
sys.path.insert(0, str(HERE))
import run_s08_gate as gate  # noqa: E402


def test_find_app_binary():
    assert gate.find_app_binary("/does/not/exist") is None
    built = gate.find_app_binary()
    if built:
        assert Path(built).is_file()
        assert gate.find_app_binary(built) == built


def test_find_sample_plugin():
    assert gate.find_sample_plugin("/does/not/exist") is None
    plugin = gate.find_sample_plugin()
    assert plugin is not None
    assert Path(plugin).is_file()
    assert gate.find_sample_plugin(plugin) == plugin


def test_generate_demo_project(tmp_path):
    proj_path = gate.generate_demo_project(tmp_path)
    assert Path(proj_path).is_file()
    text = Path(proj_path).read_text(encoding="utf-8")
    assert "camera" in text


def test_missing_binary_is_reported(tmp_path, capsys):
    code = gate.main(["--gui-bin", str(tmp_path / "missing_gui")])
    assert code == 2
    err = capsys.readouterr().err
    assert "not found" in err


def test_missing_plugin_is_reported(tmp_path, capsys):
    app_bin = gate.find_app_binary()
    if not app_bin:
        pytest.skip("librecam_gui not built yet")
    code = gate.main(
        ["--gui-bin", app_bin, "--plugin", str(tmp_path / "missing_plugin.py")]
    )
    assert code == 2
    err = capsys.readouterr().err
    assert "plugin not found" in err


def test_verify_screenshots(tmp_path):
    # Empty dir fails
    ok, failures = gate.verify_screenshots(tmp_path)
    assert not ok
    assert len(failures) == len(gate.SCREENSHOT_FILES)

    # Valid PNG files pass
    dummy_png = gate.PNG_MAGIC + b"\x00" * 200
    for name in gate.SCREENSHOT_FILES:
        (tmp_path / name).write_bytes(dummy_png)

    ok, failures = gate.verify_screenshots(tmp_path)
    assert ok
    assert len(failures) == 0

    # Corrupted / invalid header fails
    (tmp_path / gate.SCREENSHOT_FILES[0]).write_bytes(b"NOT_A_PNG" + b"\x00" * 200)
    ok, failures = gate.verify_screenshots(tmp_path)
    assert not ok
    assert any("not a valid PNG" in f for f in failures)

    # Too small file fails
    (tmp_path / gate.SCREENSHOT_FILES[0]).write_bytes(gate.PNG_MAGIC)
    ok, failures = gate.verify_screenshots(tmp_path)
    assert not ok
    assert any("suspiciously small" in f for f in failures)


def make_fake_app(tmp_path: Path, script_body: str) -> str:
    script = tmp_path / "fake_gui.sh"
    script.write_text(f"#!/usr/bin/env bash\n{script_body}\n", encoding="utf-8")
    script.chmod(script.stat().st_mode | stat.S_IEXEC)
    return str(script)


def test_gate_fails_on_app_crash(tmp_path):
    fake_app = make_fake_app(tmp_path, "echo 'Segmentation fault (core dumped)' >&2\nexit 139")
    plugin = gate.find_sample_plugin()
    out_dir = tmp_path / "shots"
    code = gate.main([
        "--gui-bin", fake_app,
        "--plugin", plugin,
        "--screenshot-dir", str(out_dir),
    ])
    assert code == 1


def test_gate_fails_on_log_errors(tmp_path):
    fake_app = make_fake_app(tmp_path, "echo 'CRITICAL: unhandled exception in viewer' >&2\nexit 1")
    plugin = gate.find_sample_plugin()
    out_dir = tmp_path / "shots"
    code = gate.main([
        "--gui-bin", fake_app,
        "--plugin", plugin,
        "--screenshot-dir", str(out_dir),
    ])
    assert code == 1


def test_gate_fails_on_missing_screenshots(tmp_path):
    fake_app = make_fake_app(tmp_path, "echo 'done'; exit 0")
    plugin = gate.find_sample_plugin()
    out_dir = tmp_path / "shots"
    code = gate.main([
        "--gui-bin", fake_app,
        "--plugin", plugin,
        "--screenshot-dir", str(out_dir),
    ])
    assert code == 1


def test_full_gate_when_binary_is_built(tmp_path):
    app_bin = gate.find_app_binary()
    if not app_bin:
        pytest.skip("librecam_gui not built")
    out_dir = tmp_path / "s08_shots"
    code = gate.main(["--gui-bin", app_bin, "--screenshot-dir", str(out_dir)])
    assert code == 0
    ok, failures = gate.verify_screenshots(out_dir)
    assert ok, f"Screenshot verification failed: {failures}"
