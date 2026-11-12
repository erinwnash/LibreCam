#!/usr/bin/env python3
"""S08 gate: headless desktop verification of the GUI application (chunk 08L).

1. Starts the app offscreen (QT_QPA_PLATFORM=offscreen).
2. Loads a project JSON file (synthetic or user-specified).
3. Opens each named workspace: Tracking, Camera, Lens, QA, 3D.
4. Toggles overlays (safe areas, trackers, residuals, lens grid, horizon).
5. Loads and runs the sample Python plugin (examples/plugins/sample_plugin.py).
6. Captures screenshots for human review into an ignored output directory (out/gate/s08/).
7. Validates screenshots and fails on any crash or log error.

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
    "01_workspace_tracking.png",
    "02_workspace_camera.png",
    "03_workspace_lens.png",
    "04_workspace_qa.png",
    "05_workspace_3d.png",
    "06_overlays_enabled.png",
    "07_overlays_disabled.png",
    "08_python_plugin.png",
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


SAMPLE_PLUGIN_CONTENT = '''"""Sample LibreCam Python plugin (chunk S08 08J).

Demonstrates registering:
1. A custom UI panel
2. A custom viewport overlay with vector primitives
3. A custom tool action
"""

try:
    from librecam.ui import (
        DrawCommand,
        Overlay,
        OverlayContext,
        Point2,
        register_overlay,
        register_panel,
        register_tool,
    )

    class SamplePanelWidget:
        def __init__(self):
            self.title = "LibreCam Sample Plugin Panel"

    @register_panel("sample.custom_panel", "Sample Plugin Panel")
    def create_sample_panel():
        return SamplePanelWidget()

    @register_overlay("sample.custom_overlay", "Sample Crosshair Overlay")
    class SampleOverlay(Overlay):
        def __init__(self):
            super().__init__("sample.custom_overlay", "Sample Crosshair Overlay")

        def draw(self, context: OverlayContext, out: list[DrawCommand]) -> None:
            cx = context.image_width / 2.0
            cy = context.image_height / 2.0
            out.append(
                DrawCommand(
                    kind="line",
                    a=Point2(0.0, cy),
                    b=Point2(float(context.image_width), cy),
                    colour="accent",
                )
            )
            out.append(
                DrawCommand(
                    kind="line",
                    a=Point2(cx, 0.0),
                    b=Point2(cx, float(context.image_height)),
                    colour="accent",
                )
            )
            out.append(
                DrawCommand(
                    kind="circle",
                    a=Point2(cx, cy),
                    radius=25.0,
                    colour="warning",
                )
            )

    @register_tool("sample.tool", "Sample Plugin Tool")
    def sample_tool_action():
        print("Sample plugin tool executed successfully.")
except ImportError:
    pass
'''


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


def find_sample_plugin(explicit: Optional[str] = None) -> Optional[str]:
    """Find the sample Python plugin, creating a fallback in the ignored gate directory."""
    if explicit:
        return explicit if Path(explicit).is_file() else None
    candidate = REPO / "examples" / "plugins" / "sample_plugin.py"
    if candidate.is_file():
        return str(candidate)
    out_candidate = REPO / "out" / "gate" / "s08" / "sample_plugin.py"
    if not out_candidate.is_file():
        out_candidate.parent.mkdir(parents=True, exist_ok=True)
        out_candidate.write_text(SAMPLE_PLUGIN_CONTENT, encoding="utf-8")
    return str(out_candidate)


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
                "30",
                "--points",
                "50",
                "--out",
                str(work_dir),
            ]
            run = subprocess.run(cmd, capture_output=True, text=True, check=False)
            if run.returncode == 0 and proj_path.is_file():
                return str(proj_path)
        except Exception:
            pass

    # Minimal project json fallback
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
        # Ignore benign Qt offscreen platform remarks
        if "propagateSizeHints" in stripped:
            continue
        lower = stripped.lower()
        if any(pat in lower for pat in FATAL_LOG_PATTERNS) or lower.startswith("error:"):
            error_lines.append(stripped)
    return error_lines


def run_gate(
    app_bin: str, project_path: str, plugin_path: str, screenshot_dir: Path | str
) -> Tuple[int, str, str]:
    """Run librecam_gui offscreen and return (returncode, stdout, stderr)."""
    sdir = Path(screenshot_dir)
    sdir.mkdir(parents=True, exist_ok=True)

    cmd = [
        app_bin,
        "--project",
        str(project_path),
        "--plugin",
        str(plugin_path),
        "--headless-gate",
        str(sdir),
    ]

    env = os.environ.copy()
    env["QT_QPA_PLATFORM"] = "offscreen"
    env["QT_LOGGING_RULES"] = "*.debug=false"

    run = subprocess.run(cmd, env=env, capture_output=True, text=True)
    return run.returncode, run.stdout, run.stderr


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--gui-bin", help="Path to librecam_gui binary")
    parser.add_argument("--project", help="Path to project.json")
    parser.add_argument("--plugin", help="Path to sample python plugin")
    parser.add_argument(
        "--screenshot-dir",
        help="Directory where screenshots are saved (defaults to out/gate/s08/)",
    )
    args = parser.parse_args(argv)

    app_bin = find_app_binary(args.gui_bin)
    if not app_bin:
        print("librecam_gui binary not found in build/ (setup error)", file=sys.stderr)
        return 2

    plugin_path = find_sample_plugin(args.plugin)
    if not plugin_path:
        print("sample plugin not found (setup error)", file=sys.stderr)
        return 2

    screenshot_dir = (
        Path(args.screenshot_dir) if args.screenshot_dir else REPO / "out" / "gate" / "s08"
    )

    with tempfile.TemporaryDirectory(prefix="s08_gate_proj_") as tmp_proj_dir:
        project_path = args.project or generate_demo_project(tmp_proj_dir)

        code, stdout, stderr = run_gate(app_bin, project_path, plugin_path, screenshot_dir)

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

    print(f"S08 Gate PASS: All 8 screenshots verified in {screenshot_dir}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
