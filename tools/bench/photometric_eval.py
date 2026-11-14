#!/usr/bin/env python3
"""Does photometric refinement improve a feature solve? The experiment behind ADR 0003 (chunk 13D).

For each case: render a textured plate with known camera truth (tools/synth/render_plate.py), solve it
with `librecam run`, refine the solved poses photometrically (the hidden `[.photometric_eval]` test),
and score both against truth: camera-path error as a fraction of the path, and the largest
orientation error in degrees, after aligning the solve to truth.

THRESHOLDS were written before the first run. Graduation needs ALL of:
  * in at least 3 of the 4 cases, the path error falls by at least 20 % and the orientation error by
    at least 20 %;
  * in no case does either error rise by more than 10 %.
Otherwise the decision is no-go for the default pipeline.

  photometric_eval.py [--cli PATH] [--tests PATH] [--out DIR]
"""
import argparse
import json
import os
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "tools" / "synth"))
import render_plate  # noqa: E402

FRAMES = 16
CASES = [  # name, sensor noise, k1
    ("clean", 0.004, 0.0),
    ("clean + lens", 0.004, -0.15),
    ("noisy", 0.03, 0.0),
    ("noisy + lens", 0.03, -0.15),
]
GAIN_NEEDED = 0.20
WORSE_ALLOWED = 0.10
CASES_NEEDED = 3


def quat_to_matrix(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def score(project, truth):
    poses = sorted(project["poses"], key=lambda p: p["frame"])
    est_c, est_r = [], []
    for p in poses:
        r_cw = quat_to_matrix(p["q"])
        est_c.append(-r_cw.T @ np.array(p["t"]))
        est_r.append(r_cw.T)
    est_c = np.array(est_c)
    true_c = np.array([c for c, _ in truth])
    m = sum(r_true @ r_est.T for (_, r_true), r_est in zip(truth, est_r))
    u, _, vt = np.linalg.svd(m)
    r_a = u @ np.diag([1, 1, np.linalg.det(u @ vt)]) @ vt
    rot_c = est_c @ r_a.T
    s = (((true_c - true_c.mean(0)) * (rot_c - rot_c.mean(0))).sum() / ((rot_c - rot_c.mean(0)) ** 2).sum())
    t_a = true_c.mean(0) - s * r_a @ est_c.mean(0)
    aligned = (s * (r_a @ est_c.T)).T + t_a
    path = np.linalg.norm(np.diff(true_c, axis=0), axis=1).sum()
    centre = float(np.sqrt((np.linalg.norm(aligned - true_c, axis=1) ** 2).mean()) / path)
    rot = []
    for (_, r_true), r_est in zip(truth, est_r):
        r_rel = (r_a @ r_est).T @ r_true
        rot.append(np.degrees(np.arccos(np.clip((np.trace(r_rel) - 1) / 2, -1, 1))))
    return centre, float(max(rot))


def judge(rows):
    """(go, reasons) from rows of before/after figures."""
    good = 0
    reasons = []
    for r in rows:
        dc = 1 - r["after_centre"] / r["before_centre"]
        dr = 1 - r["after_rot"] / r["before_rot"]
        r["centre_gain"], r["rot_gain"] = dc, dr
        if dc >= GAIN_NEEDED and dr >= GAIN_NEEDED:
            good += 1
        if dc < -WORSE_ALLOWED or dr < -WORSE_ALLOWED:
            reasons.append(f"{r['case']}: an error rose by more than {WORSE_ALLOWED:.0%}")
    if good < CASES_NEEDED:
        reasons.append(f"only {good} of {len(rows)} cases improved both errors by {GAIN_NEEDED:.0%}; {CASES_NEEDED} needed")
    return not reasons, reasons


def find(name, override, subdirs):
    if override:
        return Path(override)
    for preset in ("linux-release", "windows-release"):
        for sub in subdirs:
            for exe in (name, name + ".exe"):
                p = REPO / "build" / preset / sub / exe
                if p.is_file():
                    return p
    return None


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--cli")
    ap.add_argument("--tests")
    ap.add_argument("--out", default=str(REPO / "build" / "photometric-eval"))
    args = ap.parse_args(argv)
    cli = find("librecam", args.cli, ["src/cli", "src/cli/Release"])
    tests = find("librecam_tests", args.tests, ["tests", "tests/Release"])
    if cli is None or tests is None:
        print("build librecam and librecam_tests in Release first", file=sys.stderr)
        return 2
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    rows = []
    for name, noise, k1 in CASES:
        folder = Path(tempfile.mkdtemp(prefix="photo_", dir=out))
        rng = np.random.default_rng(0)
        truth = []
        for f in range(FRAMES):
            render_plate.write_png16(folder / f"shot.{f + 1:04d}.png", render_plate.render(f, FRAMES, rng, noise, k1))
            truth.append(render_plate.camera(f, FRAMES))
        solved, refined = folder / "solved.json", folder / "refined.json"
        run = subprocess.run([str(cli), "run", str(folder), "-o", str(solved)], capture_output=True, text=True)
        if run.returncode != 0:
            print(f"{name}: solve failed\n{run.stderr[-400:]}", file=sys.stderr)
            return 1
        env = {**os.environ, "LIBRECAM_PHOTO_IMAGES": str(folder), "LIBRECAM_PHOTO_PROJECT": str(solved),
               "LIBRECAM_PHOTO_OUT": str(refined)}
        ref = subprocess.run([str(tests), "[.photometric_eval]"], capture_output=True, text=True, env=env, timeout=3600)
        if ref.returncode != 0 or not refined.is_file():
            print(f"{name}: refinement failed\n{ref.stdout[-600:]}", file=sys.stderr)
            return 1
        b = score(json.loads(solved.read_text()), truth)
        a = score(json.loads(refined.read_text()), truth)
        rows.append({"case": name, "before_centre": b[0], "after_centre": a[0], "before_rot": b[1], "after_rot": a[1]})
        print(f"{name:14s} path error {b[0]:.4%} -> {a[0]:.4%}   orientation max {b[1]:.3f} -> {a[1]:.3f} deg", flush=True)
    go, reasons = judge(rows)
    (out / "result.json").write_text(json.dumps({"rows": rows, "go": go, "reasons": reasons}, indent=2))
    print("DECISION:", "GO" if go else "NO-GO", "; ".join(reasons))
    return 0


if __name__ == "__main__":
    sys.exit(main())
