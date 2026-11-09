#!/usr/bin/env python3
"""Deterministic synthetic pinhole shot generator (no rendering). Chunk 00E.

Writes project.json (solver input: camera guess + 2D tracks, no poses) and truth.json (exact
cameras, 3D points, settings). Geometry and noise use independent seeded streams, so changing the
noise level never changes the geometry.
"""
import argparse
import json
import math
from pathlib import Path

import numpy as np

SCHEMA_VERSION = "0.1"


def rotation_from_yaw_pitch_roll(yaw, pitch, roll):
    cy, sy = math.cos(yaw), math.sin(yaw)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cr, sr = math.cos(roll), math.sin(roll)
    ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
    rx = np.array([[1, 0, 0], [0, cp, -sp], [0, sp, cp]])
    rz = np.array([[cr, -sr, 0], [sr, cr, 0], [0, 0, 1]])
    return rz @ rx @ ry


def matrix_to_quat(r):
    """Rotation matrix to unit quaternion [w, x, y, z] with w >= 0."""
    t = np.trace(r)
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        q = [0.25 * s, (r[2, 1] - r[1, 2]) / s, (r[0, 2] - r[2, 0]) / s, (r[1, 0] - r[0, 1]) / s]
    elif r[0, 0] > r[1, 1] and r[0, 0] > r[2, 2]:
        s = math.sqrt(1.0 + r[0, 0] - r[1, 1] - r[2, 2]) * 2
        q = [(r[2, 1] - r[1, 2]) / s, 0.25 * s, (r[0, 1] + r[1, 0]) / s, (r[0, 2] + r[2, 0]) / s]
    elif r[1, 1] > r[2, 2]:
        s = math.sqrt(1.0 + r[1, 1] - r[0, 0] - r[2, 2]) * 2
        q = [(r[0, 2] - r[2, 0]) / s, (r[0, 1] + r[1, 0]) / s, 0.25 * s, (r[1, 2] + r[2, 1]) / s]
    else:
        s = math.sqrt(1.0 + r[2, 2] - r[0, 0] - r[1, 1]) * 2
        q = [(r[1, 0] - r[0, 1]) / s, (r[0, 2] + r[2, 0]) / s, (r[1, 2] + r[2, 1]) / s, 0.25 * s]
    q = np.array(q)
    q = q / np.linalg.norm(q)
    return (-q if q[0] < 0 else q).tolist()


def quat_to_matrix(q):
    w, x, y, z = q
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def generate(seed, frames, points, noise, outlier_fraction, width, height, focal):
    ss = np.random.SeedSequence(seed)
    geo_ss, noise_ss, outlier_ss = ss.spawn(3)
    geo = np.random.default_rng(geo_ss)
    noise_rng = np.random.default_rng(noise_ss)
    out_rng = np.random.default_rng(outlier_ss)

    # Scene: points in a box in front of the start of the path.
    pts = np.column_stack(
        [geo.uniform(-3.0, 3.0, points), geo.uniform(-2.0, 2.0, points), geo.uniform(4.0, 10.0, points)]
    )
    # Smooth camera path: lateral dolly with gentle yaw/pitch/roll, parameter s in [0, 1].
    phase = geo.uniform(0, 2 * math.pi, 3)
    cx, cy = width / 2.0, height / 2.0
    k = np.array([[focal, 0, cx], [0, focal, cy], [0, 0, 1.0]])

    poses = []
    for f in range(frames):
        s = f / max(frames - 1, 1)
        pos = np.array([-1.5 + 3.0 * s, 0.3 * math.sin(2 * math.pi * s + phase[0]), 0.6 * s])
        yaw = 0.12 * math.sin(2 * math.pi * s + phase[1])
        pitch = 0.04 * math.sin(2 * math.pi * 2 * s + phase[2])
        roll = 0.02 * math.sin(2 * math.pi * s)
        r = rotation_from_yaw_pitch_roll(yaw, pitch, roll)
        t = -r @ pos
        poses.append({"frame": f, "q": matrix_to_quat(r), "t": t.tolist(), "_r": r})

    tracks = [{"id": i, "obs": []} for i in range(points)]
    outlier_count = 0
    obs_count = 0
    for p in poses:
        r = p.pop("_r")
        xc = pts @ r.T + np.array(p["t"])
        for i in range(points):
            if xc[i, 2] <= 0.1:
                continue
            u = focal * xc[i, 0] / xc[i, 2] + cx
            v = focal * xc[i, 1] / xc[i, 2] + cy
            if not (0 <= u < width and 0 <= v < height):
                continue
            if noise > 0:
                u += noise_rng.normal(0.0, noise)
                v += noise_rng.normal(0.0, noise)
            if outlier_fraction > 0 and out_rng.random() < outlier_fraction:
                u, v = out_rng.uniform(0, width), out_rng.uniform(0, height)
                outlier_count += 1
            obs_count += 1
            tracks[i]["obs"].append([p["frame"], float(u), float(v)])
    tracks = [t for t in tracks if len(t["obs"]) >= 2]

    camera_truth = {"image_width": width, "image_height": height, "fx": focal, "fy": focal, "cx": cx, "cy": cy}
    settings = {
        "seed": seed, "frames": frames, "points": points, "noise_px": noise,
        "outlier_fraction": outlier_fraction,
    }
    project = {
        "schema_version": SCHEMA_VERSION,
        "camera": {**camera_truth, "source": "estimated"},
        "poses": [],
        "tracks": tracks,
        "points": [],
        "provenance": {"generator": "synth_v0", "settings": settings},
    }
    truth = {
        "schema_version": SCHEMA_VERSION,
        "camera": camera_truth,
        "poses": poses,
        "points": [{"track": i, "xyz": pts[i].tolist()} for i in range(points)],
        "settings": settings,
        "observation_count": obs_count,
        "outlier_count": outlier_count,
    }
    return project, truth


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--frames", type=int, default=100)
    ap.add_argument("--points", type=int, default=200)
    ap.add_argument("--noise", type=float, default=0.0, help="Gaussian pixel noise std")
    ap.add_argument("--outliers", type=float, default=0.0, help="fraction of gross outliers")
    ap.add_argument("--width", type=int, default=1920)
    ap.add_argument("--height", type=int, default=1080)
    ap.add_argument("--focal", type=float, default=1500.0, help="focal length in pixels")
    ap.add_argument("--out", required=True)
    a = ap.parse_args(argv)

    project, truth = generate(a.seed, a.frames, a.points, a.noise, a.outliers, a.width, a.height, a.focal)
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    for name, doc in (("project.json", project), ("truth.json", truth)):
        (out / name).write_text(json.dumps(doc, indent=1, sort_keys=True) + "\n", encoding="utf-8", newline="\n")


if __name__ == "__main__":
    main()
