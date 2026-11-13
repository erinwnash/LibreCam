#!/usr/bin/env python3
"""S10 gate: tough-shot walkthrough budget (chunk 10L).

The defining scenario is: load, autotrack, solve, find worst trackers, fix, re-solve.
The scripted route is a list of command IDs, each tagged with how it is reached:
  key      direct key binding
  palette  command palette (type-to-run)
  menu     menu path; counts as menu diving
The gate fails when:
  - the route needs more commands than COMMAND_BUDGET or more than MENU_BUDGET menu steps,
  - the route uses a command ID that no source file registers,
  - the route exceeds TIME_BUDGET_S when run live.

Static mode (default) checks the route against the budgets and the command IDs registered in
src/app. Live mode (--live) also launches librecam_gui offscreen with --s10-gate <dir> and expects
the screenshots in docs/ui/s10-walkthrough.md. The app does not drive itself yet, so live mode
exits 2 (setup error) when the binary is missing and 1 when it does not finish within the time
budget; it never hangs.

Exit: 0 pass, 1 gate failure, 2 setup error.
"""

from __future__ import annotations

import argparse
import os
from pathlib import Path
import re
import subprocess
import sys
from typing import Dict, List, Optional, Tuple

REPO = Path(__file__).resolve().parents[2]

COMMAND_BUDGET = 20
MENU_BUDGET = 0
TIME_BUDGET_S = 120

# (command id, reach, step)
ROUTE: List[Tuple[str, str, str]] = [
    ("file.open", "key", "load the plate"),
    ("mode.auto_tracking", "key", "switch to auto tracking"),
    ("calc.initial_path", "key", "autotrack and initial path"),
    ("calc.solve", "key", "first solve"),
    ("panel.deviation_browser", "palette", "open the worst-tracker list"),
    ("track.select_next_point", "key", "step to the next worst tracker"),
    ("mode.manual_tracking", "key", "switch to manual tracking"),
    ("track.forward", "key", "re-track the selected tracker"),
    ("track.clear_user_keys", "palette", "drop a bad user key"),
    ("track.step_forward", "key", "inspect the next frame"),
    ("track.backward", "key", "re-track backwards"),
    ("calc.refine", "key", "refine the solve"),
    ("calc.solve", "key", "re-solve"),
    ("file.save", "key", "save"),
]

SCREENSHOT_FILES = [
    "01_loaded.png",
    "02_solved.png",
    "03_worst_trackers.png",
    "04_fixed.png",
    "05_resolved.png",
]

PNG_MAGIC = b"\x89PNG\r\n\x1a\n"
ID_RE = re.compile(r'"([a-z0-9_]+(?:\.[a-z0-9_]+)+)"')
REACHES = ("key", "palette", "menu")


def registered_ids(src_dir: Optional[Path] = None) -> set:
    """Command-like IDs that appear as string literals in src/app."""
    found = set()
    root = src_dir or REPO / "src" / "app"
    for path in root.rglob("*"):
        if path.suffix not in (".cpp", ".hpp"):
            continue
        try:
            found.update(ID_RE.findall(path.read_text(encoding="utf-8", errors="replace")))
        except OSError:
            continue
    return found


def check_route(
    route: List[Tuple[str, str, str]],
    known: set,
    command_budget: int = COMMAND_BUDGET,
    menu_budget: int = MENU_BUDGET,
) -> List[str]:
    failures: List[str] = []
    if len(route) > command_budget:
        failures.append(f"route uses {len(route)} commands, budget is {command_budget}")
    menu_steps = [step for _, reach, step in route if reach == "menu"]
    if len(menu_steps) > menu_budget:
        failures.append(
            f"route needs {len(menu_steps)} menu steps, budget is {menu_budget}: "
            + ", ".join(menu_steps)
        )
    for cmd, reach, _ in route:
        if reach not in REACHES:
            failures.append(f"{cmd}: unknown reach '{reach}'")
        if cmd not in known:
            failures.append(f"{cmd}: no registered command with this ID")
    return failures


def verify_screenshots(screenshot_dir: Path | str) -> Tuple[bool, List[str]]:
    sdir = Path(screenshot_dir)
    if not sdir.is_dir():
        return False, [f"Screenshot directory does not exist: {screenshot_dir}"]
    failures: List[str] = []
    for name in SCREENSHOT_FILES:
        path = sdir / name
        if not path.is_file():
            failures.append(f"Missing screenshot: {name}")
        elif path.stat().st_size < 100:
            failures.append(f"Screenshot {name} is suspiciously small")
        elif path.read_bytes()[:8] != PNG_MAGIC:
            failures.append(f"Screenshot {name} is not a valid PNG")
    return not failures, failures


def find_app_binary(explicit: Optional[str] = None) -> Optional[str]:
    if explicit:
        return explicit if Path(explicit).is_file() else None
    env_bin = os.environ.get("LIBRECAM_GUI")
    if env_bin and Path(env_bin).is_file():
        return env_bin
    for preset in ("linux-release", "linux-debug"):
        candidate = REPO / "build" / preset / "src" / "app" / "librecam_gui"
        if candidate.is_file():
            return str(candidate)
    return None


def run_live(app_bin: str, screenshot_dir: Path, time_budget_s: int) -> Tuple[int, str]:
    screenshot_dir.mkdir(parents=True, exist_ok=True)
    env: Dict[str, str] = dict(os.environ, QT_QPA_PLATFORM="offscreen")
    try:
        run = subprocess.run(
            [app_bin, "--s10-gate", str(screenshot_dir)],
            env=env,
            capture_output=True,
            text=True,
            timeout=time_budget_s,
        )
    except subprocess.TimeoutExpired:
        return 1, f"live run exceeded the {time_budget_s}s time budget"
    if run.returncode != 0:
        return 1, f"app exited with code {run.returncode}: {run.stderr.strip()[-400:]}"
    return 0, ""


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--live", action="store_true", help="also run the app offscreen")
    parser.add_argument("--gui-bin", help="Path to librecam_gui binary")
    parser.add_argument("--screenshot-dir")
    parser.add_argument("--time-budget", type=int, default=TIME_BUDGET_S)
    args = parser.parse_args(argv)

    failures = check_route(ROUTE, registered_ids())
    if failures:
        print("S10 gate failed:", file=sys.stderr)
        for failure in failures:
            print(f"  {failure}", file=sys.stderr)
        return 1

    if args.live:
        app_bin = find_app_binary(args.gui_bin)
        if not app_bin:
            print("librecam_gui binary not found (setup error)", file=sys.stderr)
            return 2
        sdir = Path(args.screenshot_dir) if args.screenshot_dir else REPO / "out" / "gate" / "s10"
        code, message = run_live(app_bin, sdir, args.time_budget)
        if code != 0:
            print(f"S10 gate failed: {message}", file=sys.stderr)
            return 1
        ok, shot_failures = verify_screenshots(sdir)
        if not ok:
            print("S10 gate failed: screenshots:", file=sys.stderr)
            for failure in shot_failures:
                print(f"  {failure}", file=sys.stderr)
            return 1

    mode = "live" if args.live else "static"
    print(f"S10 Gate PASS ({mode}): {len(ROUTE)}/{COMMAND_BUDGET} commands, 0 menu steps")
    return 0


if __name__ == "__main__":
    sys.exit(main())
