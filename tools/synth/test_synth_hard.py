"""Tests for the hard-shot corpus (chunk 07P)."""
import json
import subprocess
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).parent
sys.path.insert(0, str(HERE))
import synth_hard  # noqa: E402

REQUIRED = {"pure_pan", "planar_orbit", "planar_dolly", "low_parallax", "long_drift",
            "heavy_turnover", "zoom", "rolling_shutter"}


def cases():
    return {c["id"]: c for c in synth_hard.load_corpus()["cases"]}


def test_every_case_names_the_failure_it_targets():
    corpus = synth_hard.load_corpus()
    assert REQUIRED <= set(cases())
    for c in corpus["cases"]:
        assert len(c["targets_failure"]) > 20, c["id"]
        assert c["generate"]["frames"] >= 20 and c["metrics"], c["id"]
        assert "thresholds" in c
    assert len({c["id"] for c in corpus["cases"]}) == len(corpus["cases"])


def test_readme_explains_how_real_failures_become_cases():
    text = (HERE / "README_hard.md").read_text(encoding="utf-8")
    assert "How a real failure becomes a regression case" in text
    for case_id in REQUIRED:
        assert case_id in text


def test_pure_pan_never_moves_the_camera():
    _, truth = synth_hard.build_shot(cases()["pure_pan"])
    assert all(np.allclose(p["t"], 0.0) for p in truth["poses"])
    yaws = [np.array(p["q"]) for p in truth["poses"]]
    assert not np.allclose(yaws[0], yaws[-1])  # ...but it does turn.


def test_planar_cases_put_every_point_on_one_plane():
    for case_id in ("planar_orbit", "planar_dolly"):
        _, truth = synth_hard.build_shot(cases()[case_id])
        z = [p["xyz"][2] for p in truth["points"]]
        assert max(z) - min(z) < 1e-9, case_id


def test_far_scene_has_small_parallax_and_zoom_changes_focal():
    _, near = synth_hard.build_shot({**cases()["low_parallax"],
                                     "generate": {**cases()["low_parallax"]["generate"], "depth_scale": 1.0}})
    _, far = synth_hard.build_shot(cases()["low_parallax"])
    depth = lambda t: np.median([p["xyz"][2] for p in t["points"]])
    assert depth(far) > 4 * depth(near)
    _, zoom = synth_hard.build_shot(cases()["zoom"])
    focals = [p["focal"] for p in zoom["poses"]]
    assert focals[-1] > 1.4 * focals[0]


def test_rolling_shutter_case_shears_the_image():
    _, truth = synth_hard.build_shot(cases()["rolling_shutter"])
    assert truth["settings"]["rolling_shutter"]["max_per_row_exposure_offset_px"] > 1.0


def test_generation_is_deterministic_and_cli_works(tmp_path):
    a, b = tmp_path / "a", tmp_path / "b"
    for d in (a, b):
        subprocess.run([sys.executable, "-I", str(HERE / "synth_hard.py"), "--case", "planar_orbit",
                        "--out", str(d)], check=True, capture_output=True)
    for name in ("project.json", "truth.json"):
        assert (a / name).read_bytes() == (b / name).read_bytes()
    project = json.loads((a / "project.json").read_text(encoding="utf-8"))
    assert project["provenance"]["case"] == "planar_orbit" and project["tracks"]
    listing = subprocess.run([sys.executable, "-I", str(HERE / "synth_hard.py"), "--list"], check=True,
                             capture_output=True, text=True).stdout
    assert "pure_pan" in listing
