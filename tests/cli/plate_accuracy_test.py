"""End-to-end accuracy of `librecam run` on a rendered plate with known camera truth.

A ground plane and a back wall, a camera that slides and pans, sensor noise. The recovered camera
path is aligned to truth by a similarity (a solve from images alone has no absolute scale or
origin) and the leftover error is measured, so a regression in tracking or solving shows here.
"""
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

sys.path.insert(0, str(Path(__file__).resolve().parent))
from track_cli_test import CLI  # noqa: E402

pytestmark = pytest.mark.skipif(CLI is None, reason="librecam CLI is not built (SKIPPED, not passed)")

FRAMES = 16


def umeyama(src, dst):
    """Similarity (s, R, t) minimising |dst - (s R src + t)|."""
    mu_s, mu_d = src.mean(0), dst.mean(0)
    xs, xd = src - mu_s, dst - mu_d
    u, d, vt = np.linalg.svd(xd.T @ xs / len(src))
    sign = np.eye(3)
    if np.linalg.det(u) * np.linalg.det(vt) < 0:
        sign[2, 2] = -1
    r = u @ sign @ vt
    s = np.trace(np.diag(d) @ sign) / (xs ** 2).sum() * len(src)
    return s, r, mu_d - s * r @ mu_s


def quat_to_matrix(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


K1 = -0.15  # the distorted plate


def make_solved(tmp_path_factory, k1, *extra):
    folder = tmp_path_factory.mktemp("plate")
    rng = np.random.default_rng(0)
    truth = {"frames": []}
    for f in range(FRAMES):
        render_plate.write_png16(folder / f"shot.{f + 1:04d}.png",
                                 render_plate.render(f, FRAMES, rng, 0.004, k1))
        c, r = render_plate.camera(f, FRAMES)
        truth["frames"].append((c, r))
    out = folder / "solved.json"
    proc = subprocess.run([str(CLI), "run", str(folder), "-o", str(out), *extra],
                          capture_output=True, text=True)
    assert proc.returncode == 0, proc.stderr[-800:]
    return json.loads(out.read_text()), truth


@pytest.fixture(scope="module")
def solved(tmp_path_factory):
    return make_solved(tmp_path_factory, 0.0)


@pytest.fixture(scope="module")
def solved_distorted(tmp_path_factory):
    return make_solved(tmp_path_factory, K1)


def test_camera_path_and_focal_against_truth(solved):
    project, truth = solved
    assert "lens" not in project, "a lens was invented for an undistorted plate"
    check_against_truth(project, truth, centre_max=0.05, rotation_max=1.0, focal_max=10.0)


def test_a_distorted_plate_recovers_the_lens_and_the_camera(solved_distorted):
    project, truth = solved_distorted
    lens = project["lens"]
    assert lens["source"] == "estimated"
    assert abs(lens["params"][0] - K1) < 0.02
    check_against_truth(project, truth, centre_max=0.02, rotation_max=0.5, focal_max=3.0)


def check_against_truth(project, truth, centre_max, rotation_max, focal_max):
    poses = sorted(project["poses"], key=lambda p: p["frame"])
    assert len(poses) == FRAMES
    est_c, est_r = [], []
    for p in poses:
        r_cw = quat_to_matrix(p["q"])
        est_c.append(-r_cw.T @ np.array(p["t"]))
        est_r.append(r_cw.T)
    est_c = np.array(est_c)
    true_c = np.array([c for c, _ in truth["frames"]])
    # The path is nearly a straight line, so its centres alone leave the rotation about it free.
    # The world rotation comes from the camera orientations; scale and offset from the centres.
    m = sum(r_true @ r_est.T for (_, r_true), r_est in zip(truth["frames"], est_r))
    u, _, vt = np.linalg.svd(m)
    r_a = u @ np.diag([1, 1, np.linalg.det(u @ vt)]) @ vt
    rot_c = est_c @ r_a.T
    s = (((true_c - true_c.mean(0)) * (rot_c - rot_c.mean(0))).sum()
         / ((rot_c - rot_c.mean(0)) ** 2).sum())
    t_a = true_c.mean(0) - s * r_a @ est_c.mean(0)
    aligned = (s * (r_a @ est_c.T)).T + t_a
    path_length = np.linalg.norm(np.diff(true_c, axis=0), axis=1).sum()
    centre_err = np.linalg.norm(aligned - true_c, axis=1)
    rot_err = []
    for (_, r_true), r_est in zip(truth["frames"], est_r):
        r_rel = (r_a @ r_est).T @ r_true  # identity when the orientation is right
        rot_err.append(np.degrees(np.arccos(np.clip((np.trace(r_rel) - 1) / 2, -1, 1))))
    focal = project["camera"]["fx"]
    report = {"centre_rmse_over_path": float(np.sqrt((centre_err ** 2).mean()) / path_length),
              "rotation_max_deg": float(max(rot_err)), "focal_px": focal,
              "focal_error_pct": 100 * abs(focal - render_plate.FOCAL) / render_plate.FOCAL}
    print("ACCURACY", json.dumps(report))
    assert report["centre_rmse_over_path"] < centre_max
    assert report["rotation_max_deg"] < rotation_max
    assert report["focal_error_pct"] < focal_max


def write_profile(path, like, **override):
    """A bare lens profile with the parameter count of `like` (a solved project's lens)."""
    params = [0.0] * len(like["params"])
    for index, value in override.items():
        params[int(index[1:])] = value
    path.write_text(json.dumps({"schema_version": "0.1", "model": {"id": like["model"], "version": like["version"]},
                                "parameters": params, "provenance": "measured"}))


def test_a_measured_lens_profile_gives_the_same_accuracy(solved_distorted, tmp_path_factory):
    like = solved_distorted[0]["lens"]
    profile = tmp_path_factory.mktemp("profile") / "lens.json"
    write_profile(profile, like, i0=K1)
    project, truth = make_solved(tmp_path_factory, K1, "--lens-profile", str(profile))
    assert project["lens"]["source"] == "solved"  # adjusted by this shot, so never "known"
    assert abs(project["lens"]["params"][0] - K1) < 0.02
    check_against_truth(project, truth, centre_max=0.02, rotation_max=0.5, focal_max=3.0)


def test_a_stale_lens_profile_is_corrected_by_the_shot(solved_distorted, tmp_path_factory):
    """The lens was re-mounted since the grid was shot: a quarter off in k1 and a decentring that
    is not there. The profile is a prior, so the shot pulls it back."""
    like = solved_distorted[0]["lens"]
    profile = tmp_path_factory.mktemp("profile") / "lens.json"
    write_profile(profile, like, i0=K1 * 0.75, i2=0.002)
    project, truth = make_solved(tmp_path_factory, K1, "--lens-profile", str(profile))
    assert abs(project["lens"]["params"][0] - K1) < 0.02
    check_against_truth(project, truth, centre_max=0.01, rotation_max=0.5, focal_max=3.0)
