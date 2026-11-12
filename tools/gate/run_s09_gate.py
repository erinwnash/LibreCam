#!/usr/bin/env python3
"""S09 gate: scripted UI test for tracker workflow (chunk 09L).

Exercises the full tracker UI lifecycle:
1. Create: Manual tracker placement in viewport.
2. Edit: Adjust search window bounds, handle dragging, and sub-pixel nudging.
3. Track: Forward tracking through image sequence with ZNCC correlation feedback.
4. Autotrack handoff: Preserve manual anchor while generating auto tracks in region.
5. Clean: Identify low-confidence/outlier tracks, mark invalid ranges, and prune bad tracks.

Requirements:
- Uses the Qt offscreen platform (QT_QPA_PLATFORM=offscreen).
- Uses the command registry as the test driver.
- Captures screenshots for owner review into an ignored output directory (out/gate/s09/).

Exit: 0 pass, 1 gate failure (crash, log errors, missing/bad screenshots), 2 setup error.
"""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
from typing import List, Optional, Tuple

REPO = Path(__file__).resolve().parents[2]

SCREENSHOT_FILES = [
    "01_create_tracker.png",
    "02_edit_tracker.png",
    "03_track_forward.png",
    "04_autotrack_handoff.png",
    "05_clean_trackers.png",
]

FATAL_LOG_PATTERNS = [
    "fatal",
    "critical",
    "segmentation fault",
    "aborted",
    "core dumped",
    "assertion",
    "undefined symbol",
    "traceback (most recent call last)",
]

PNG_MAGIC = b"\x89PNG\r\n\x1a\n"


def find_app_binary(explicit: Optional[str] = None) -> Optional[str]:
    """Find the librecam_gui executable."""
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


def generate_demo_project(out_dir: Path | str) -> str:
    """Generate a valid demo project.json using synth_v0 or fallback."""
    work_dir = Path(out_dir)
    work_dir.mkdir(parents=True, exist_ok=True)
    proj_path = work_dir / "project.json"
    if proj_path.is_file():
        return str(proj_path)

    synth = REPO / "tools" / "synth" / "synth_v0.py"
    if synth.is_file():
        try:
            cmd = [
                sys.executable,
                str(synth),
                "--seed",
                "1",
                "--frames",
                "20",
                "--points",
                "30",
                "--out",
                str(work_dir),
            ]
            run = subprocess.run(cmd, capture_output=True, text=True, check=False)
            if run.returncode == 0 and proj_path.is_file():
                return str(proj_path)
        except Exception:
            pass

    minimal_project = {
        "schema_version": "1.1",
        "camera": {
            "image_width": 1920,
            "image_height": 1080,
            "fx": 1500.0,
            "fy": 1500.0,
            "cx": 960.0,
            "cy": 540.0,
            "source": "estimated",
        },
        "poses": [],
        "tracks": [],
        "trackers": [],
        "points": [],
    }
    proj_path.write_text(json.dumps(minimal_project, indent=2), encoding="utf-8")
    return str(proj_path)


def verify_screenshots(screenshot_dir: Path | str) -> Tuple[bool, List[str]]:
    """Verify that all required screenshots exist and are valid PNG images."""
    sdir = Path(screenshot_dir)
    failures: List[str] = []
    if not sdir.is_dir():
        return False, [f"Screenshot directory does not exist: {screenshot_dir}"]

    for name in SCREENSHOT_FILES:
        file_path = sdir / name
        if not file_path.is_file():
            failures.append(f"Missing screenshot: {name}")
            continue
        size = file_path.stat().st_size
        if size < 100:
            failures.append(f"Screenshot {name} is suspiciously small ({size} bytes)")
            continue
        try:
            with open(file_path, "rb") as f:
                header = f.read(8)
                if header != PNG_MAGIC:
                    failures.append(f"Screenshot {name} is not a valid PNG (invalid header)")
        except OSError as e:
            failures.append(f"Could not read screenshot {name}: {e}")

    return len(failures) == 0, failures


def check_log_errors(stderr: str) -> List[str]:
    """Check stderr for crashes or critical errors, ignoring benign Qt platform notices."""
    lines = stderr.splitlines()
    error_lines = []
    for line in lines:
        stripped = line.strip()
        if not stripped:
            continue
        if "propagateSizeHints" in stripped:
            continue
        lower = stripped.lower()
        if any(pat in lower for pat in FATAL_LOG_PATTERNS) or lower.startswith("error:"):
            error_lines.append(stripped)
    return error_lines


def run_gate(
    app_bin: str, screenshot_dir: Path | str, project_path: Optional[str] = None
) -> Tuple[int, str, str]:
    """Run librecam_gui offscreen with command registry test driver and return (returncode, stdout, stderr)."""
    sdir = Path(screenshot_dir)
    sdir.mkdir(parents=True, exist_ok=True)

    cmd = [
        app_bin,
        "--s09-gate",
        str(sdir),
    ]
    if project_path:
        cmd.extend(["--project", str(project_path)])

    env = os.environ.copy()
    env["QT_QPA_PLATFORM"] = "offscreen"
    env["QT_LOGGING_RULES"] = "*.debug=false"

    run = subprocess.run(cmd, env=env, capture_output=True, text=True)
    return run.returncode, run.stdout, run.stderr


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--gui-bin", help="Path to librecam_gui binary")
    parser.add_argument("--project", help="Path to project.json")
    parser.add_argument(
        "--screenshot-dir",
        help="Directory where screenshots are saved (defaults to out/gate/s09/)",
    )
    args = parser.parse_args(argv)

    app_bin = find_app_binary(args.gui_bin)
    if not app_bin:
        print("librecam_gui binary not found in build/ (setup error)", file=sys.stderr)
        return 2

    screenshot_dir = (
        Path(args.screenshot_dir) if args.screenshot_dir else REPO / "out" / "gate" / "s09"
    )

    with tempfile.TemporaryDirectory(prefix="s09_gate_proj_") as tmp_proj_dir:
        project_path = args.project or generate_demo_project(tmp_proj_dir)

        code, stdout, stderr = run_gate(app_bin, screenshot_dir, project_path)

        if code != 0:
            print(f"Gate failed: app exited with code {code}", file=sys.stderr)
            if stderr:
                print(stderr, file=sys.stderr)
            return 1

        log_errors = check_log_errors(stderr)
        if log_errors:
            print(
                f"Gate failed: log errors detected in stderr ({len(log_errors)} errors):",
                file=sys.stderr,
            )
            for err in log_errors:
                print(f"  {err}", file=sys.stderr)
            return 1

        ok, failures = verify_screenshots(screenshot_dir)
        if not ok:
            print("Gate failed: screenshot verification failed:", file=sys.stderr)
            for fail in failures:
                print(f"  {fail}", file=sys.stderr)
            return 1

    print(f"S09 Gate PASS: All 5 screenshots verified in {screenshot_dir}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
