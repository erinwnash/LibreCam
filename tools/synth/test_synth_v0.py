"""Tests for the v0 synthetic pinhole shot generator (chunk 00E)."""
import json
import subprocess
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).parent
SCRIPT = HERE / "synth_v0.py"
sys.path.insert(0, str(HERE))
import synth_v0  # noqa: E402


def run_cli(out_dir, *extra):
    cmd = [sys.executable, "-I", str(SCRIPT), "--out", str(out_dir), *map(str, extra)]
    subprocess.run(cmd, check=True, capture_output=True)
    return (Path(out_dir) / "project.json", Path(out_dir) / "truth.json")


def test_same_seed_is_byte_identical(tmp_path):
    a = run_cli(tmp_path / "a", "--seed", 3, "--frames", 20, "--points", 50, "--noise", 0.3)
    b = run_cli(tmp_path / "b", "--seed", 3, "--frames", 20, "--points", 50, "--noise", 0.3)
    assert a[0].read_bytes() == b[0].read_bytes()
    assert a[1].read_bytes() == b[1].read_bytes()


def test_different_seed_differs(tmp_path):
    a = run_cli(tmp_path / "a", "--seed", 1, "--frames", 10, "--points", 30)
    b = run_cli(tmp_path / "b", "--seed", 2, "--frames", 10, "--points", 30)
    assert a[1].read_bytes() != b[1].read_bytes()


def test_noiseless_projections_match_independent_projection(tmp_path):
    proj_path, truth_path = run_cli(tmp_path, "--seed", 5, "--frames", 15, "--points", 40, "--noise", 0)
    project = json.loads(proj_path.read_text())
    truth = json.loads(truth_path.read_text())
    cam = truth["camera"]
    K = np.array([[cam["fx"], 0, cam["cx"]], [0, cam["fy"], cam["cy"]], [0, 0, 1]])
    poses = {p["frame"]: p for p in truth["poses"]}
    points = {p["track"]: np.array(p["xyz"]) for p in truth["points"]}
    checked = 0
    for tr in project["tracks"]:
        X = points[tr["id"]]
        for frame, u, v in tr["obs"]:
            q = poses[frame]["q"]
            R = synth_v0.quat_to_matrix(q)
            xc = R @ X + np.array(poses[frame]["t"])
            assert xc[2] > 0
            uvw = K @ xc
            assert abs(uvw[0] / uvw[2] - u) < 1e-9
            assert abs(uvw[1] / uvw[2] - v) < 1e-9
            assert 0 <= u < cam["image_width"] and 0 <= v < cam["image_height"]
            checked += 1
    assert checked > 100


def test_noise_std_matches_request(tmp_path):
    clean = run_cli(tmp_path / "c", "--seed", 9, "--frames", 60, "--points", 150, "--noise", 0)
    noisy = run_cli(tmp_path / "n", "--seed", 9, "--frames", 60, "--points", 150, "--noise", 0.5)
    c = json.loads(clean[0].read_text())["tracks"]
    n = json.loads(noisy[0].read_text())["tracks"]
    diffs = []
    for tc, tn in zip(c, n):
        assert tc["id"] == tn["id"]
        cmap = {f: (u, v) for f, u, v in tc["obs"]}
        for f, u, v in tn["obs"]:
            if f in cmap:
                diffs += [u - cmap[f][0], v - cmap[f][1]]
    diffs = np.array(diffs)
    assert len(diffs) > 2000
    assert abs(diffs.std() - 0.5) < 0.03
    assert abs(diffs.mean()) < 0.03


def test_tracks_start_and_stop_naturally(tmp_path):
    proj_path, _ = run_cli(tmp_path, "--seed", 4, "--frames", 80, "--points", 120, "--noise", 0)
    tracks = json.loads(proj_path.read_text())["tracks"]
    lengths = [len(t["obs"]) for t in tracks]
    assert min(lengths) < 80 <= max(lengths) or min(lengths) < max(lengths)


def test_outliers_are_flagged_in_truth(tmp_path):
    _, truth_path = run_cli(tmp_path, "--seed", 6, "--frames", 30, "--points", 80, "--outliers", 0.1)
    truth = json.loads(truth_path.read_text())
    assert truth["settings"]["outlier_fraction"] == 0.1
    assert 0.05 < truth["outlier_count"] / truth["observation_count"] < 0.15
