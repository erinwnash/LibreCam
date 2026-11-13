"""Tests for the S10 gate script (chunk 10L)."""

from __future__ import annotations

from pathlib import Path
import stat
import sys

HERE = Path(__file__).parent
sys.path.insert(0, str(HERE))
import run_s10_gate as gate  # noqa: E402

KNOWN = {"a.one", "a.two", "a.three"}


def test_route_within_budget_passes():
    route = [("a.one", "key", "x"), ("a.two", "palette", "y")]
    assert gate.check_route(route, KNOWN) == []


def test_over_command_budget_fails():
    route = [("a.one", "key", "x")] * 4
    failures = gate.check_route(route, KNOWN, command_budget=3)
    assert any("budget is 3" in f for f in failures)


def test_menu_diving_fails():
    route = [("a.one", "menu", "open via menu")]
    failures = gate.check_route(route, KNOWN, menu_budget=0)
    assert any("menu steps" in f for f in failures)


def test_unregistered_command_fails():
    failures = gate.check_route([("a.missing", "key", "x")], KNOWN)
    assert any("a.missing" in f for f in failures)


def test_unknown_reach_fails():
    failures = gate.check_route([("a.one", "telepathy", "x")], KNOWN)
    assert any("unknown reach" in f for f in failures)


def test_shipped_route_passes_static():
    assert gate.check_route(gate.ROUTE, gate.registered_ids()) == []
    assert gate.main([]) == 0


def test_verify_screenshots(tmp_path):
    ok, failures = gate.verify_screenshots(tmp_path)
    assert not ok and len(failures) == len(gate.SCREENSHOT_FILES)
    for name in gate.SCREENSHOT_FILES:
        (tmp_path / name).write_bytes(gate.PNG_MAGIC + b"\x00" * 200)
    assert gate.verify_screenshots(tmp_path) == (True, [])
    (tmp_path / gate.SCREENSHOT_FILES[0]).write_bytes(b"nope" * 50)
    ok, failures = gate.verify_screenshots(tmp_path)
    assert not ok and any("not a valid PNG" in f for f in failures)


def test_live_missing_binary_is_setup_error(tmp_path):
    assert gate.main(["--live", "--gui-bin", str(tmp_path / "missing")]) == 2


def test_live_time_budget_is_enforced(tmp_path):
    script = tmp_path / "slow_gui.sh"
    script.write_text("#!/usr/bin/env bash\nsleep 30\n", encoding="utf-8")
    script.chmod(script.stat().st_mode | stat.S_IEXEC)
    code = gate.main(
        ["--live", "--gui-bin", str(script), "--screenshot-dir", str(tmp_path / "s"),
         "--time-budget", "1"]
    )
    assert code == 1


def test_live_requires_screenshots(tmp_path):
    script = tmp_path / "quiet_gui.sh"
    script.write_text("#!/usr/bin/env bash\nexit 0\n", encoding="utf-8")
    script.chmod(script.stat().st_mode | stat.S_IEXEC)
    code = gate.main(
        ["--live", "--gui-bin", str(script), "--screenshot-dir", str(tmp_path / "s")]
    )
    assert code == 1
