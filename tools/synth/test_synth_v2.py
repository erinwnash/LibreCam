"""Tests for the v2 synthetic generator and corpus manifest (chunk 03J)."""
import json
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).parent
sys.path.insert(0, str(HERE))
import synth_v0  # noqa: E402
import synth_v2  # noqa: E402

CORPUS = HERE / "corpus_v2.json"


def run_cli(*args):
    subprocess.run([sys.executable, "-I", str(HERE / "synth_v2.py"), *map(str, args)],
                   check=True, capture_output=True)


def _generate(scenario, **kw):
    return synth_v2.generate(scenario, kw.pop("seed", 1), kw.pop("frames", 20),
                             kw.pop("points", 30), kw.pop("noise", 0.0),
                             kw.pop("outliers", 0.0), kw.pop("width", 1920),
                             kw.pop("height", 1080), kw.pop("focal", 1500.0), **kw)


def test_same_seed_is_byte_identical(tmp_path):
    for scenario in synth_v2.SCENARIOS:
        a, b = tmp_path / f"a_{scenario}", tmp_path / f"b_{scenario}"
        for d in (a, b):
            run_cli("--scenario", scenario, "--seed", 3, "--frames", 20,
                    "--points", 40, "--noise", 0.3, "--out", d)
        for name in ("project.json", "truth.json"):
            assert (a / name).read_bytes() == (b / name).read_bytes(), (scenario, name)


def test_scenarios_produce_different_paths():
    centers = {}
    # zoom and rack reuse the dolly camera path by design; they differ in focal length and
    # point depths, which test_zoom_curve_varies_focal_length / test_rack_focus_* cover.
    for s in ("dolly", "orbit", "handheld", "turnover"):
        project, truth = _generate(s, seed=1, frames=30, points=60)
        poses = truth["poses"]
        centers[s] = np.array([-synth_v0.quat_to_matrix(p["q"]).T @ np.array(p["t"])
                               for p in poses])
    names = list(centers)
    for i in range(len(names)):
        for j in range(i + 1, len(names)):
            assert np.abs(centers[names[i]] - centers[names[j]]).max() > 0.005


def test_orbit_always_looks_at_the_target():
    _, truth = _generate("orbit", seed=2, frames=25, points=40)
    target = np.array(synth_v2.ORBIT_TARGET)
    for p in truth["poses"]:
        r = synth_v0.quat_to_matrix(p["q"])
        center = -r.T @ np.array(p["t"])
        axis_world = r.T @ np.array([0.0, 0.0, 1.0])
        to_target = (target - center) / np.linalg.norm(target - center)
        assert np.linalg.norm(axis_world - to_target) < 1e-9


def test_every_shot_records_the_lens():
    for scenario in synth_v2.SCENARIOS:
        _, truth = _generate(scenario, seed=9, frames=12, points=20)
        lens = truth["lens"]
        assert set(lens) >= {"id", "model_version", "parameters"}
        layout = synth_v2.LENS_LAYOUT[lens["id"]]
        assert len(lens["parameters"]) == len(layout[1]), lens
        assert lens["model_version"] == layout[0]


def test_rolling_shutter_offsets_with_interpolated_motion():
    _, with_rs = _generate("dolly", seed=11, frames=24, points=30, rolling_shutter=True,
                           height=32)
    _, without = _generate("dolly", seed=11, frames=24, points=30,
                           rolling_shutter=False, height=32)
    rs = with_rs["settings"]["rolling_shutter"]
    assert rs["rows"] == 32
    assert rs["max_per_row_exposure_offset_px"] != 0.0
    assert without["settings"]["rolling_shutter"]["max_per_row_exposure_offset_px"] == 0.0


def test_zoom_curve_varies_focal_length():
    _, truth = _generate("zoom", seed=5, frames=20, points=10, zoom_start=900.0, zoom_end=1600.0)
    focals = [p["focal"] for p in truth["poses"]]
    assert focals[0] == 900.0 and focals[-1] > focals[0]
    assert truth["settings"]["zoom_curve"]["function"] == "smoothstep"


def test_rack_focus_modifies_point_depths():
    _, truth = _generate("rack", seed=8, frames=15, points=50)
    z = [pt["xyz"][2] for pt in truth["points"]]
    assert abs(max(z) - min(z)) > 1e-9


def test_handheld_is_rougher_than_dolly():
    def roughness(scenario):
        _, truth = _generate(scenario, seed=5, frames=60, points=40)
        c = np.array([-synth_v0.quat_to_matrix(p["q"]).T @ np.array(p["t"])
                      for p in truth["poses"]])
        return np.abs(np.diff(c, n=2, axis=0)).mean()

    assert roughness("handheld") > 3.0 * roughness("dolly")


def test_turnover_scenario_has_short_tracks():
    project, _ = _generate("turnover", seed=6, frames=150, points=300)
    lengths = [len(t["obs"]) for t in project["tracks"]]
    assert np.median(lengths) < 150 * 0.6
    assert max(lengths) > min(lengths) * 2


def test_corpus_manifest_is_well_formed():
    corpus = json.loads(CORPUS.read_text())
    shots = corpus["shots"]
    assert corpus["corpus"] == "v2"
    assert len(shots) >= 24
    ids = [s["id"] for s in shots]
    assert len(ids) == len(set(ids))
    for s in shots:
        assert s["scenario"] in synth_v2.SCENARIOS
        assert s["noise_px"] in (0.1, 0.5, 1.0)
        assert 0.0 <= s["outlier_fraction"] <= 0.15
        assert isinstance(s["seed"], int)
        assert s["lens"] in synth_v2.LENS_LAYOUT


def test_corpus_generates_quickly_and_deterministically(tmp_path):
    start = time.time()
    run_cli("--corpus", CORPUS, "--out-root", tmp_path / "one")
    elapsed = time.time() - start
    assert elapsed < 60.0, f"corpus took {elapsed:.1f}s"
    run_cli("--corpus", CORPUS, "--out-root", tmp_path / "two")
    for s in json.loads(CORPUS.read_text())["shots"][:6]:
        for name in ("project.json", "truth.json"):
            assert (tmp_path / "one" / s["id"] / name).read_bytes() == \
                (tmp_path / "two" / s["id"] / name).read_bytes()


def test_noise_does_not_change_geometry():
    _, a = _generate("dolly", seed=4, frames=20, points=30, noise=0.0)
    _, b = _generate("dolly", seed=4, frames=20, points=30, noise=1.0)
    assert a["points"] == b["points"] and a["poses"] == b["poses"]


def test_blender_path_is_optional_and_numeric_untouched(tmp_path):
    out = tmp_path / "n"
    run_cli("--scenario", "dolly", "--seed", 1, "--frames", 10, "--points", 20,
            "--out", out)
    base = {p.name: p.read_bytes() for p in out.iterdir()}
    out2 = tmp_path / "b"
    run_cli("--scenario", "dolly", "--seed", 1, "--frames", 10, "--points", 20,
            "--out", out2, "--blender", str(out2))
    extra = (out2 / "render_note.json").read_text()
    assert "documented-only" in extra
    for name in ("project.json", "truth.json"):
        assert base[name] == (out2 / name).read_bytes()
