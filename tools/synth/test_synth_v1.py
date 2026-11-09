"""Tests for the v1 synthetic generator and corpus manifest (chunk 01I)."""
import json
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).parent
sys.path.insert(0, str(HERE))
import synth_v0  # noqa: E402
import synth_v1  # noqa: E402

CORPUS = HERE / "corpus_v1.json"


def run_cli(*args):
    subprocess.run([sys.executable, "-I", str(HERE / "synth_v1.py"), *map(str, args)], check=True, capture_output=True)


def test_same_seed_is_byte_identical(tmp_path):
    for scenario in synth_v1.SCENARIOS:
        a, b = tmp_path / f"a_{scenario}", tmp_path / f"b_{scenario}"
        for d in (a, b):
            run_cli("--scenario", scenario, "--seed", 3, "--frames", 20, "--points", 40, "--noise", 0.3, "--out", d)
        for name in ("project.json", "truth.json"):
            assert (a / name).read_bytes() == (b / name).read_bytes(), (scenario, name)


def test_scenarios_produce_different_paths():
    centers = {}
    for s in synth_v1.SCENARIOS:
        project, truth = synth_v1.generate(s, 1, 30, 60, 0.0, 0.0, 1920, 1080, 1500.0)
        poses = truth["poses"]
        centers[s] = np.array([-synth_v0.quat_to_matrix(p["q"]).T @ np.array(p["t"]) for p in poses])
    names = list(centers)
    for i in range(len(names)):
        for j in range(i + 1, len(names)):
            assert np.abs(centers[names[i]] - centers[names[j]]).max() > 0.005


def test_orbit_always_looks_at_the_target():
    _, truth = synth_v1.generate("orbit", 2, 25, 40, 0.0, 0.0, 1920, 1080, 1500.0)
    target = np.array(synth_v1.ORBIT_TARGET)
    for p in truth["poses"]:
        r = synth_v0.quat_to_matrix(p["q"])
        center = -r.T @ np.array(p["t"])
        axis_world = r.T @ np.array([0.0, 0.0, 1.0])
        to_target = (target - center) / np.linalg.norm(target - center)
        assert np.linalg.norm(axis_world - to_target) < 1e-9


def test_handheld_is_rougher_than_dolly():
    def roughness(scenario):
        _, truth = synth_v1.generate(scenario, 5, 60, 40, 0.0, 0.0, 1920, 1080, 1500.0)
        c = np.array([-synth_v0.quat_to_matrix(p["q"]).T @ np.array(p["t"]) for p in truth["poses"]])
        return np.abs(np.diff(c, n=2, axis=0)).mean()

    assert roughness("handheld") > 3.0 * roughness("dolly")


def test_turnover_scenario_has_short_tracks():
    project, _ = synth_v1.generate("turnover", 6, 150, 300, 0.0, 0.0, 1920, 1080, 1500.0)
    lengths = [len(t["obs"]) for t in project["tracks"]]
    assert np.median(lengths) < 150 * 0.6
    assert max(lengths) > min(lengths) * 2


def test_corpus_manifest_is_well_formed():
    corpus = json.loads(CORPUS.read_text())
    shots = corpus["shots"]
    assert len(shots) >= 24
    ids = [s["id"] for s in shots]
    assert len(ids) == len(set(ids))
    for s in shots:
        assert s["scenario"] in synth_v1.SCENARIOS
        assert s["noise_px"] in (0.1, 0.5, 1.0)
        assert 0.0 <= s["outlier_fraction"] <= 0.15
        assert isinstance(s["seed"], int)


def test_corpus_generates_quickly_and_deterministically(tmp_path):
    start = time.time()
    run_cli("--corpus", CORPUS, "--out-root", tmp_path / "one")
    elapsed = time.time() - start
    assert elapsed < 60.0, f"corpus took {elapsed:.1f}s"
    run_cli("--corpus", CORPUS, "--out-root", tmp_path / "two")
    shots = json.loads(CORPUS.read_text())["shots"]
    for s in shots[:6]:
        for name in ("project.json", "truth.json"):
            assert (tmp_path / "one" / s["id"] / name).read_bytes() == (tmp_path / "two" / s["id"] / name).read_bytes()


def test_noise_does_not_change_geometry():
    _, a = synth_v1.generate("dolly", 4, 20, 30, 0.0, 0.0, 1920, 1080, 1500.0)
    _, b = synth_v1.generate("dolly", 4, 20, 30, 1.0, 0.0, 1920, 1080, 1500.0)
    assert a["points"] == b["points"] and a["poses"] == b["poses"]
