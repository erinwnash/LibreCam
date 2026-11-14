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


def report_of(proc):
    """The JSON report on stdout; a debug OpenCV prints a log line before it."""
    return json.loads(proc.stdout[proc.stdout.index("{"):])


def run(folder, *args):
    return subprocess.run([str(TOOL), str(folder), *args], capture_output=True, text=True)


def test_finds_a_known_board(tmp_path):
    render_plate.write_png16(tmp_path / "a.png", board(9, 6))
    proc = run(tmp_path, "--cols", "9", "--rows", "6", "--scale", "1")
    assert proc.returncode == 0, proc.stderr
    report = report_of(proc)
    assert report["detected"] == 1 and report["total"] == 1
    assert report["images"][0]["found"] is True


def test_a_wrong_board_size_finds_nothing(tmp_path):
    render_plate.write_png16(tmp_path / "a.png", board(9, 6))
    proc = run(tmp_path, "--cols", "12", "--rows", "8", "--scale", "1")
    assert proc.returncode == 1
    assert report_of(proc)["detected"] == 0


def test_usage_errors(tmp_path):
    assert run(tmp_path).returncode == 2  # no images
    render_plate.write_png16(tmp_path / "a.png", board(9, 6))
    assert run(tmp_path).returncode == 2  # no board size


def tilted_view(cols, rows, yaw, pitch, k1, size=(480, 640), focal=700.0, square=0.065):
    """A board seen at an angle through a lens with radial term k1 (normalised by the focal length)."""
    h, w = size
    ys, xs = np.mgrid[0:h, 0:w].astype(float)
    xd, yd = (xs - 0.5 * (w - 1)) / focal, (ys - 0.5 * (h - 1)) / focal
    xu, yu = xd.copy(), yd.copy()
    for _ in range(30):  # invert x_d = x_u (1 + k1 r_u^2)
        scale = 1.0 + k1 * (xu * xu + yu * yu)
        xu, yu = xd / scale, yd / scale
    cy_, sy_, cp, sp = np.cos(yaw), np.sin(yaw), np.cos(pitch), np.sin(pitch)
    rot = np.array([[cy_, 0, sy_], [0, 1, 0], [-sy_, 0, cy_]]) @ np.array([[1, 0, 0], [0, cp, -sp], [0, sp, cp]])
    # Board plane z = 0 in its own frame, placed 1 m in front of the camera.
    rays = np.stack([xu, yu, np.ones_like(xu)], axis=-1) @ rot  # rotate rays into board axes
    origin = rot.T @ np.array([0.0, 0.0, -1.0])
    t = -origin[2] / rays[..., 2]
    bx = origin[0] + t * rays[..., 0]
    by = origin[1] + t * rays[..., 1]
    page = (cols + 1) * square, (rows + 1) * square
    u = (bx + 0.5 * page[0]) / square  # square index across, from the page's left edge
    v = (by + 0.5 * page[1]) / square
    inside = (u >= 0) & (u < cols + 1) & (v >= 0) & (v < rows + 1)
    check = ((np.floor(u) + np.floor(v)) % 2 == 0)
    img = np.where(inside, np.where(check, 0.05, 0.95), 0.6)
    return img


def test_a_grid_calibration_is_written_as_a_profile_the_solver_can_load(tmp_path):
    k1 = -0.1
    for i, (yaw, pitch) in enumerate([(0.0, 0.0), (0.35, 0.1), (-0.3, 0.15), (0.2, -0.3), (-0.25, -0.2)]):
        render_plate.write_png16(tmp_path / f"v{i}.png", tilted_view(9, 6, yaw, pitch, k1))
    out = tmp_path / "lens.json"
    proc = run(tmp_path, "--cols", "9", "--rows", "6", "--scale", "1", "--profile-out", str(out))
    assert proc.returncode == 0, proc.stderr
    report = report_of(proc)
    assert report["detected"] >= 3, report
    assert report.get("profile_out") == str(out), report
    data = json.loads(out.read_text())
    flat = json.dumps(data)
    assert "brown_conrady" in flat and "measured" in flat
    params = data["profile"]["parameters"] if "profile" in data else data["parameters"]
    assert len(params) == 4
    assert abs(params[0] - k1) < 0.05, params  # k1 recovered to within a few hundredths
    assert abs(params[1]) < 0.5, params  # and k2 is not driven to its bound
    assert data["capture"]["software"] == "librecam-grid-check"
    sigma = report["calibration"]["params_sigma"]
    assert len(sigma) == 4 and all(x >= 0 for x in sigma), sigma
