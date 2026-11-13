"""The grid-check tool finds a checkerboard in an image and refuses a folder with none."""
import json
import os
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "tools" / "synth"))
import render_plate  # noqa: E402


def find_tool():
    override = os.environ.get("LIBRECAM_GRID_CHECK")
    if override:
        return Path(override)
    for preset in ("linux-release", "windows-release", "linux-debug", "windows-debug"):
        for sub in ("src/calib", "src/calib/Release", "src/calib/Debug"):
            for name in ("librecam-grid-check", "librecam-grid-check.exe"):
                p = REPO / "build" / preset / sub / name
                if p.is_file():
                    return p
    return None


TOOL = find_tool()
pytestmark = pytest.mark.skipif(TOOL is None, reason="librecam-grid-check is not built (SKIPPED)")


def board(cols, rows, square=40, margin=60):
    """A frontal checkerboard of cols+1 by rows+1 squares on a white page."""
    h, w = (rows + 1) * square + 2 * margin, (cols + 1) * square + 2 * margin
    img = np.ones((h, w))
    for r in range(rows + 1):
        for c in range(cols + 1):
            if (r + c) % 2 == 0:
                y, x = margin + r * square, margin + c * square
                img[y:y + square, x:x + square] = 0.05
    return img


def run(folder, *args):
    return subprocess.run([str(TOOL), str(folder), *args], capture_output=True, text=True)


def test_finds_a_known_board(tmp_path):
    render_plate.write_png16(tmp_path / "a.png", board(9, 6))
    proc = run(tmp_path, "--cols", "9", "--rows", "6", "--scale", "1")
    assert proc.returncode == 0, proc.stderr
    report = json.loads(proc.stdout)
    assert report["detected"] == 1 and report["total"] == 1
    assert report["images"][0]["found"] is True


def test_a_wrong_board_size_finds_nothing(tmp_path):
    render_plate.write_png16(tmp_path / "a.png", board(9, 6))
    proc = run(tmp_path, "--cols", "12", "--rows", "8", "--scale", "1")
    assert proc.returncode == 1
    assert json.loads(proc.stdout)["detected"] == 0


def test_usage_errors(tmp_path):
    assert run(tmp_path).returncode == 2  # no images
    render_plate.write_png16(tmp_path / "a.png", board(9, 6))
    assert run(tmp_path).returncode == 2  # no board size
