"""Tests for the nanobind Python module (chunk 01M)."""
import glob
import json
import sys
from pathlib import Path

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "tools" / "synth"))
import synth_v1  # noqa: E402


def find_module_dir():
    for pattern in ("build/*/src/python/Release/librecam*.pyd", "build/*/src/python/librecam*.so",
                    "build/*/src/python/librecam*.pyd"):
        hits = glob.glob(str(REPO / pattern))
        if hits:
            return str(Path(hits[0]).parent)
    return None


MODULE_DIR = find_module_dir()
pytestmark = pytest.mark.skipif(MODULE_DIR is None, reason="Python module not built (SKIPPED, not passed)")

if MODULE_DIR:
    sys.path.insert(0, MODULE_DIR)
    import librecam  # noqa: E402


def initialised_project(noise=0.5, sigma=0.02):
    project, truth = synth_v1.generate("dolly", 3, 20, 60, noise, 0.0, 1920, 1080, 1500.0)
    rng = np.random.default_rng(0)
    for p in truth["poses"]:
        t = np.array(p["t"]) + rng.normal(0, sigma, 3)
        project["poses"].append({"frame": p["frame"], "q": p["q"], "t": t.tolist()})
    have = {t["id"] for t in project["tracks"]}
    for pt in truth["points"]:
        if pt["track"] in have:
            project["points"].append({"track": pt["track"], "xyz": (np.array(pt["xyz"]) + rng.normal(0, 2 * sigma, 3)).tolist()})
    return project, truth


def test_version_matches_core():
    assert librecam.version().count(".") == 2


def test_normalize_project_round_trips_and_keeps_unknown_fields():
    project, _ = initialised_project()
    project["future_field"] = {"keep": True}
    out = json.loads(librecam.normalize_project(json.dumps(project)))
    assert out["future_field"] == {"keep": True}
    assert len(out["tracks"]) == len(project["tracks"])


def test_invalid_json_raises_value_error():
    with pytest.raises(ValueError):
        librecam.normalize_project("not json")
    with pytest.raises(ValueError, match="unsupported"):
        librecam.normalize_project(json.dumps({"schema_version": "9.0", "camera": {}}))


def test_solve_returns_solved_project_and_numpy_residuals():
    project, _ = initialised_project()
    solved_json, summary = librecam.solve(json.dumps(project), loss="cauchy", fix_intrinsics=True)
    solved = json.loads(solved_json)
    assert solved["camera"]["source"] == "solved"
    assert summary["status"] == "converged"
    assert 0.4 < summary["rms_px"] < 0.9
    res = summary["residuals_px"]
    assert isinstance(res, np.ndarray) and res.dtype == np.float64 and res.ndim == 1
    n_obs = sum(len(t["obs"]) for t in project["tracks"])
    assert res.shape == (2 * n_obs,)
    assert np.sqrt(np.mean(res ** 2)) == pytest.approx(summary["rms_px"], rel=1e-9)


def test_missing_initial_poses_raises_value_error():
    project, _ = synth_v1.generate("dolly", 3, 10, 30, 0.3, 0.0, 1920, 1080, 1500.0)
    with pytest.raises(ValueError):
        librecam.solve(json.dumps(project))


def test_bad_loss_name_raises_value_error():
    project, _ = initialised_project()
    with pytest.raises(ValueError, match="loss"):
        librecam.solve(json.dumps(project), loss="bogus")
