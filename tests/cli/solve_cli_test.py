"""Tests for the `librecam solve` command line (chunk 01L)."""
import json
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "tools" / "synth"))
import synth_v0  # noqa: E402
import synth_v1  # noqa: E402


def find_cli():
    names = ["librecam.exe", "librecam"]
    for preset in ("windows-release", "linux-release", "windows-debug", "linux-debug"):
        for sub in ("src/cli/Release", "src/cli", "src/cli/Debug"):
            for name in names:
                p = REPO / "build" / preset / sub / name
                if p.is_file():
                    return p
    return None


CLI = find_cli()
pytestmark = pytest.mark.skipif(CLI is None, reason="librecam CLI is not built (SKIPPED, not passed)")


def perturbed_project(tmp_path, noise=0.5, sigma=0.02):
    """Generate a shot and add perturbed truth as the initial poses and points."""
    project, truth = synth_v1.generate("dolly", 3, 20, 60, noise, 0.0, 1920, 1080, 1500.0)
    rng = np.random.default_rng(0)
    for p in truth["poses"]:
        t = np.array(p["t"]) + rng.normal(0, sigma, 3)
        project["poses"].append({"frame": p["frame"], "q": p["q"], "t": t.tolist()})
    have = {t["id"] for t in project["tracks"]}
    for pt in truth["points"]:
        if pt["track"] in have:
            xyz = np.array(pt["xyz"]) + rng.normal(0, 2 * sigma, 3)
            project["points"].append({"track": pt["track"], "xyz": xyz.tolist()})
    path = tmp_path / "in.json"
    path.write_text(json.dumps(project))
    return path, truth


def run(*args):
    return subprocess.run([str(CLI), *map(str, args)], capture_output=True, text=True)


def events(proc):
    return [json.loads(l) for l in proc.stderr.splitlines() if l.startswith("{")]


def test_version_prints_semver():
    proc = run("version")
    assert proc.returncode == 0
    assert proc.stdout.strip().count(".") == 2


def test_solve_writes_a_solved_project_and_progress_lines(tmp_path):
    src, _ = perturbed_project(tmp_path)
    out = tmp_path / "out.json"
    proc = run("solve", src, "-o", out, "--loss", "cauchy", "--fix-intrinsics")
    assert proc.returncode == 0, proc.stderr
    names = [e["event"] for e in events(proc)]
    assert names == ["loaded", "solving", "solved", "saved"]
    solved = next(e for e in events(proc) if e["event"] == "solved")
    assert solved["status"] == "converged"
    assert 0.4 < solved["rms_px"] < 0.9  # about the 0.5 px noise (norm of two components)
    project = json.loads(out.read_text())
    assert project["camera"]["source"] == "solved"
    assert project["provenance"]["solve"]["status"] == "converged"
    assert len(project["poses"]) == 20


def test_solve_log_directory_is_written(tmp_path):
    src, _ = perturbed_project(tmp_path)
    logdir = tmp_path / "log"
    proc = run("solve", src, "-o", tmp_path / "o.json", "--log", logdir, "--fix-intrinsics")
    assert proc.returncode == 0, proc.stderr
    log = json.loads((logdir / "solve_log.json").read_text())
    assert (logdir / log["input"]["sidecar"]).is_file()
    assert log["summary"]["status"] == "converged"


def test_missing_initial_poses_is_an_input_error(tmp_path):
    project, _ = synth_v1.generate("dolly", 3, 10, 30, 0.3, 0.0, 1920, 1080, 1500.0)
    src = tmp_path / "bare.json"
    src.write_text(json.dumps(project))
    proc = run("solve", src, "-o", tmp_path / "o.json")
    assert proc.returncode == 3
    assert "initial poses" in proc.stderr


def test_usage_errors_exit_2(tmp_path):
    assert run().returncode == 2
    assert run("solve").returncode == 2
    assert run("solve", "x.json").returncode == 2  # no -o
    assert run("solve", "x.json", "-o", "y.json", "--bogus").returncode == 2
    assert run("solve", "x.json", "-o", "y.json", "--loss", "nope").returncode == 2
    assert run("frobnicate").returncode == 2


def test_unreadable_project_is_an_input_error(tmp_path):
    proc = run("solve", tmp_path / "does_not_exist.json", "-o", tmp_path / "o.json")
    assert proc.returncode == 3
