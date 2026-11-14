"""Tests for the reference comparison (chunk 13E)."""
import json
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).parent))
import compare_reference as cr  # noqa: E402


def path_doc(n=12, scale=1.0, shift=(0.0, 0.0, 0.0), yaw=0.0, noise=0.0, drop=0, focal=500.0, seed=1):
    rng = np.random.default_rng(seed)
    c, s = np.cos(yaw), np.sin(yaw)
    rz = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    frames = {}
    for i in range(n - drop):
        centre = np.array([np.sin(i / 3.0), 0.1 * i, np.cos(i / 4.0)])
        rot = np.eye(3)
        centre = scale * rz @ centre + np.array(shift) + rng.normal(0, noise, 3)
        frames[str(i + 1)] = {"centre": centre.tolist(), "rotation": (rz @ rot).tolist()}
    return {"format": cr.FORMAT, "frames_total": n, "focal_px": focal, "frames": frames,
            "lens": None, "residual_rms_px": 0.3}


def test_the_same_path_in_another_frame_and_scale_compares_as_equal():
    a = path_doc()
    b = path_doc(scale=2.5, shift=(3.0, -1.0, 7.0), yaw=0.7)
    r = cr.compare(a, b)
    assert r["common_frames"] == 12
    assert r["path_error_fraction"] < 1e-9
    assert r["rotation_error_max_deg"] < 1e-6


def test_noise_shows_up_as_path_error_and_a_dropped_frame_as_robustness():
    a = path_doc(noise=0.02)
    b = path_doc()
    assert 0.001 < cr.compare(a, b)["path_error_fraction"] < 0.1
    lost = path_doc(drop=4)
    report = cr.summarise(lost, b)
    assert report["robustness"]["ours"] == pytest.approx(8 / 12)
    assert report["robustness"]["reference"] == 1.0


def test_focal_and_lens_errors():
    a, b = path_doc(focal=510.0), path_doc(focal=500.0)
    a["lens"] = {"model": "brown_conrady", "params": [-0.10, 0.0, 0.0, 0.0]}
    b["lens"] = {"model": "brown_conrady", "params": [-0.12, 0.01, 0.0, 0.0]}
    r = cr.compare(a, b)
    assert r["focal_error_relative"] == pytest.approx(0.02)
    assert r["lens_error_max"] == pytest.approx(0.02)
    b["lens"]["model"] = "division"
    assert cr.compare(a, b)["lens_error_max"] is None


def test_too_few_common_frames_is_reported_not_guessed():
    a = path_doc(n=2)
    assert "error" in cr.compare(a, path_doc(n=2))


def test_project_conversion_gives_camera_centres(tmp_path):
    # camera_from_world with identity rotation and t = -centre
    doc = {"camera": {"fx": 400.0}, "tracks": [{"id": 1, "obs": [[1, 0, 0], [2, 0, 0], [3, 0, 0]]}],
           "poses": [{"frame": f, "q": [1, 0, 0, 0], "t": [-float(f), 0, 0]} for f in (1, 2, 3)]}
    rec = cr.from_project(doc)
    assert rec["frames"]["2"]["centre"] == [2.0, 0.0, 0.0]
    assert rec["frames_total"] == 3 and rec["focal_px"] == 400.0


def test_a_bad_reference_file_is_a_usage_error(tmp_path):
    proj = tmp_path / "p.json"
    proj.write_text(json.dumps({"camera": {}, "poses": [], "tracks": []}))
    ref = tmp_path / "r.json"
    ref.write_text(json.dumps({"format": "something.else"}))
    assert cr.main([str(proj), str(ref), "--out", str(tmp_path / "o")]) == 2
    ref.write_text(json.dumps(path_doc()))
    assert cr.main([str(proj), str(ref), "--out", str(tmp_path / "o")]) == 0
    assert (tmp_path / "o" / "report.json").is_file()
