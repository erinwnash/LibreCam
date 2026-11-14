#!/usr/bin/env python3
"""Compare a LibreCam solve with the result of an external tracker run on the same plates.

The external result is read from a neutral interchange file (documented in
docs/perf/reference-comparison.md), so no reference tool is bundled, named or called. The owner runs
their tracker on identical plates and writes the file. Ours is read from a project file.

  compare_reference.py PROJECT.json REFERENCE.json [--truth TRUTH.json] [--out DIR]

Reports, per solve, after aligning each camera path to a common frame with a similarity transform:
  path error      RMS distance between camera centres, as a fraction of the path length
  rotation error  largest angle between corresponding camera rotations, degrees
  focal error     relative difference of the focal length in pixels
  lens error      largest difference between lens parameters (same model only)
  residual        each solve's own reported RMS reprojection error, pixels
  robustness      fraction of frames each solve registered
With --truth (the synthetic generator's truth.json) the same figures are also given against truth for
both solves, which is what says who is right when they differ. The report goes to --out (default
`build/reference-comparison`, which is not tracked). Standard library plus numpy.
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np

FORMAT = "librecam.reference.v1"


def quat_to_matrix(q):
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def from_project(doc):
    """A LibreCam project file as an interchange record (camera centres and rotations in the world)."""
    frames = {}
    for pose in doc.get("poses", []):
        r = quat_to_matrix(pose["q"])  # camera from world
        t = np.array(pose["t"], dtype=float)
        frames[int(pose["frame"])] = {"centre": (-r.T @ t).tolist(), "rotation": r.T.tolist()}
    cam = doc.get("camera", {})
    lens = doc.get("lens")
    return {
        "format": FORMAT,
        "frames_total": len({o[0] for t in doc.get("tracks", []) for o in t["obs"]}),
        "focal_px": cam.get("fx"),
        "frames": {str(k): v for k, v in sorted(frames.items())},
        "lens": None if not lens else {"model": lens["model"], "params": lens["params"]},
        "residual_rms_px": doc.get("provenance", {}).get("rms_px"),
    }


def from_truth(doc):
    centres = doc["centres"]
    rots = doc["rotations"]
    return {
        "format": FORMAT,
        "frames_total": len(centres),
        "focal_px": doc.get("focal"),
        "frames": {str(i + 1): {"centre": centres[i], "rotation": rots[i]} for i in range(len(centres))},
        "lens": None,
        "residual_rms_px": 0.0,
    }


def load_reference(doc):
    if doc.get("format") != FORMAT:
        raise ValueError(f"reference file must have format '{FORMAT}'")
    for key in ("frames", "frames_total"):
        if key not in doc:
            raise ValueError(f"reference file lacks '{key}'")
    for f, v in doc["frames"].items():
        if len(v["centre"]) != 3 or np.array(v["rotation"]).shape != (3, 3):
            raise ValueError(f"frame {f}: centre must have 3 numbers and rotation be 3x3")
    return doc


def umeyama(src, dst):
    """Similarity (scale, R, t) minimising |dst - (s R src + t)|."""
    mu_s, mu_d = src.mean(0), dst.mean(0)
    xs, xd = src - mu_s, dst - mu_d
    cov = xd.T @ xs / len(src)
    u, d, vt = np.linalg.svd(cov)
    s_mat = np.eye(3)
    if np.linalg.det(u) * np.linalg.det(vt) < 0:
        s_mat[2, 2] = -1
    r = u @ s_mat @ vt
    var = (xs ** 2).sum() / len(src)
    scale = (d * np.diag(s_mat)).sum() / var if var > 0 else 1.0
    return scale, r, mu_d - scale * r @ mu_s


def angle_deg(ra, rb):
    c = (np.trace(ra.T @ rb) - 1) / 2
    return float(np.degrees(np.arccos(np.clip(c, -1, 1))))


def compare(a, b):
    """Figures for solve `a` against solve `b` (b is the reference), over the frames both have."""
    common = sorted(set(a["frames"]) & set(b["frames"]), key=int)
    out = {"common_frames": len(common)}
    if len(common) < 3:
        out["error"] = "fewer than 3 frames in common; nothing to align"
        return out
    ca = np.array([a["frames"][f]["centre"] for f in common], dtype=float)
    cb = np.array([b["frames"][f]["centre"] for f in common], dtype=float)
    scale, r, t = umeyama(ca, cb)
    aligned = (scale * (r @ ca.T)).T + t
    path = float(np.linalg.norm(np.diff(cb, axis=0), axis=1).sum())
    out["path_error_fraction"] = float(np.sqrt(((aligned - cb) ** 2).sum(1).mean()) / path) if path > 0 else None
    rot = [angle_deg(r @ np.array(a["frames"][f]["rotation"]), np.array(b["frames"][f]["rotation"])) for f in common]
    out["rotation_error_max_deg"] = max(rot)
    out["rotation_error_mean_deg"] = float(np.mean(rot))
    if a.get("focal_px") and b.get("focal_px"):
        out["focal_error_relative"] = abs(a["focal_px"] - b["focal_px"]) / b["focal_px"]
    la, lb = a.get("lens"), b.get("lens")
    if la and lb and la["model"] == lb["model"] and len(la["params"]) == len(lb["params"]):
        out["lens_error_max"] = float(max(abs(x - y) for x, y in zip(la["params"], lb["params"])))
    elif la or lb:
        out["lens_error_max"] = None
        out["lens_note"] = "lens models differ or one solve has none; not compared"
    return out


def summarise(ours, ref, truth=None):
    report = {
        "frames_total": ours["frames_total"],
        "registered": {"ours": len(ours["frames"]), "reference": len(ref["frames"])},
        "robustness": {
            "ours": len(ours["frames"]) / max(ours["frames_total"], 1),
            "reference": len(ref["frames"]) / max(ref["frames_total"], 1),
        },
        "residual_rms_px": {"ours": ours.get("residual_rms_px"), "reference": ref.get("residual_rms_px")},
        "ours_vs_reference": compare(ours, ref),
    }
    if truth is not None:
        report["ours_vs_truth"] = compare(ours, truth)
        report["reference_vs_truth"] = compare(ref, truth)
    return report


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("project")
    ap.add_argument("reference")
    ap.add_argument("--truth")
    ap.add_argument("--out", default="build/reference-comparison")
    args = ap.parse_args(argv)
    try:
        ours = from_project(json.loads(Path(args.project).read_text()))
        ref = load_reference(json.loads(Path(args.reference).read_text()))
        truth = from_truth(json.loads(Path(args.truth).read_text())) if args.truth else None
    except (OSError, ValueError, KeyError) as e:
        print(f"error: {e}", file=sys.stderr)
        return 2
    report = summarise(ours, ref, truth)
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    (out / "report.json").write_text(json.dumps(report, indent=2))
    print(json.dumps(report, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
