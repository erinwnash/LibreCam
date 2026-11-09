#!/usr/bin/env python3
"""Synthetic shot generator v1: named camera scenarios and the corpus manifest (chunk 01I).

Scenarios: dolly (smooth lateral move), orbit (circle around a target, always looking at it),
handheld (dolly plus per-frame jitter), turnover (long move so tracks start and stop constantly).

Output files match synth_v0 (project.json, truth.json). Geometry, noise and outliers use
independent seeded streams, so changing the noise level never changes the geometry.
"""
import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

# Isolated mode (-I) drops the script directory from sys.path; this folder holds our own code.
sys.path.insert(0, str(Path(__file__).resolve().parent))
import synth_v0  # noqa: E402

SCENARIOS = ("dolly", "orbit", "handheld", "turnover")
ORBIT_TARGET = (0.0, 0.0, 7.0)
SCHEMA_VERSION = synth_v0.SCHEMA_VERSION


def look_at_rotation(center, target):
    """camera_from_world rotation for a camera at `center` looking at `target` (y axis down)."""
    z = np.asarray(target, dtype=float) - np.asarray(center, dtype=float)
    z = z / np.linalg.norm(z)
    x = np.cross(np.array([0.0, 1.0, 0.0]), z)
    x = x / np.linalg.norm(x)
    y = np.cross(z, x)
    return np.vstack([x, y, z])


def camera_path(scenario, frames, rng, phase):
    """Return a list of (camera_from_world rotation, camera center) for each frame."""
    cams = []
    for f in range(frames):
        s = f / max(frames - 1, 1)
        if scenario in ("dolly", "handheld"):
            pos = np.array([-1.5 + 3.0 * s, 0.3 * math.sin(2 * math.pi * s + phase[0]), 0.6 * s])
            yaw = 0.12 * math.sin(2 * math.pi * s + phase[1])
            pitch = 0.04 * math.sin(2 * math.pi * 2 * s + phase[2])
            roll = 0.02 * math.sin(2 * math.pi * s)
            if scenario == "handheld":
                pos = pos + rng.normal(0.0, 0.01, 3)
                yaw += rng.normal(0.0, 0.003)
                pitch += rng.normal(0.0, 0.003)
                roll += rng.normal(0.0, 0.003)
            r = synth_v0.rotation_from_yaw_pitch_roll(yaw, pitch, roll)
        elif scenario == "orbit":
            angle = math.radians(-30.0 + 60.0 * s)
            radius = 4.0
            tx, ty, tz = ORBIT_TARGET
            pos = np.array([tx + radius * math.sin(angle), 0.2 * math.sin(2 * math.pi * s), tz - radius * math.cos(angle)])
            r = look_at_rotation(pos, ORBIT_TARGET)
        elif scenario == "turnover":
            pos = np.array([-12.0 + 24.0 * s, 0.2 * math.sin(4 * math.pi * s + phase[0]), 0.5 * math.sin(2 * math.pi * s)])
            yaw = 0.05 * math.sin(2 * math.pi * s + phase[1])
            r = synth_v0.rotation_from_yaw_pitch_roll(yaw, 0.0, 0.0)
        else:
            raise ValueError(f"unknown scenario {scenario!r}")
        cams.append((r, pos))
    return cams


def generate(scenario, seed, frames, points, noise, outlier_fraction, width, height, focal):
    ss = np.random.SeedSequence(seed)
    geo_ss, noise_ss, outlier_ss = ss.spawn(3)
    geo = np.random.default_rng(geo_ss)
    noise_rng = np.random.default_rng(noise_ss)
    out_rng = np.random.default_rng(outlier_ss)

    half_x = 14.0 if scenario == "turnover" else 3.0
    pts = np.column_stack(
        [geo.uniform(-half_x, half_x, points), geo.uniform(-2.0, 2.0, points), geo.uniform(4.0, 10.0, points)]
    )
    phase = geo.uniform(0, 2 * math.pi, 3)
    cams = camera_path(scenario, frames, geo, phase)

    cx, cy = width / 2.0, height / 2.0
    poses = []
    tracks = [{"id": i, "obs": []} for i in range(points)]
    obs_count = 0
    outlier_count = 0
    for f, (r, pos) in enumerate(cams):
        t = -r @ pos
        poses.append({"frame": f, "q": synth_v0.matrix_to_quat(r), "t": t.tolist()})
        xc = pts @ r.T + t
        z = xc[:, 2]
        with np.errstate(divide="ignore", invalid="ignore"):
            u = focal * xc[:, 0] / z + cx
            v = focal * xc[:, 1] / z + cy
        valid = (z > 0.1) & (u >= 0) & (u < width) & (v >= 0) & (v < height)
        idx = np.nonzero(valid)[0]
        k = len(idx)
        if k == 0:
            continue
        uu, vv = u[idx].copy(), v[idx].copy()
        if noise > 0:
            n = noise_rng.normal(0.0, noise, (k, 2))
            uu += n[:, 0]
            vv += n[:, 1]
        if outlier_fraction > 0:
            is_out = out_rng.random(k) < outlier_fraction
            ru = out_rng.uniform(0, width, k)
            rv = out_rng.uniform(0, height, k)
            uu = np.where(is_out, ru, uu)
            vv = np.where(is_out, rv, vv)
            outlier_count += int(is_out.sum())
        obs_count += k
        for j, i in enumerate(idx):
            tracks[i]["obs"].append([f, float(uu[j]), float(vv[j])])
    tracks = [t for t in tracks if len(t["obs"]) >= 2]

    camera_truth = {"image_width": width, "image_height": height, "fx": focal, "fy": focal, "cx": cx, "cy": cy}
    settings = {
        "scenario": scenario, "seed": seed, "frames": frames, "points": points,
        "noise_px": noise, "outlier_fraction": outlier_fraction,
    }
    project = {
        "schema_version": SCHEMA_VERSION,
        "camera": {**camera_truth, "source": "estimated"},
        "poses": [],
        "tracks": tracks,
        "points": [],
        "provenance": {"generator": "synth_v1", "settings": settings},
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


def write_shot(out_dir, project, truth):
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    for name, doc in (("project.json", project), ("truth.json", truth)):
        (out / name).write_text(json.dumps(doc, indent=1, sort_keys=True) + "\n", encoding="utf-8", newline="\n")


def build_corpus_manifest():
    """The v1 gate corpus: every scenario x noise level x outlier fraction."""
    shots = []
    index = 0
    for scenario in SCENARIOS:
        for noise in (0.1, 0.5, 1.0):
            for outliers in (0.0, 0.05, 0.15):
                frames, points = (150, 300) if scenario == "turnover" else (60, 150)
                shots.append({
                    "id": f"{scenario}_n{noise}_o{int(round(outliers * 100))}",
                    "scenario": scenario, "seed": 1000 + index, "frames": frames, "points": points,
                    "noise_px": noise, "outlier_fraction": outliers,
                    "width": 1920, "height": 1080, "focal": 1500.0,
                })
                index += 1
    return {"corpus": "v1", "schema_version": "0.1", "shots": shots}


def generate_corpus(manifest_path, out_root):
    manifest = json.loads(Path(manifest_path).read_text(encoding="utf-8"))
    for s in manifest["shots"]:
        project, truth = generate(s["scenario"], s["seed"], s["frames"], s["points"], s["noise_px"],
                                  s["outlier_fraction"], s["width"], s["height"], s["focal"])
        write_shot(Path(out_root) / s["id"], project, truth)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--scenario", choices=SCENARIOS, default="dolly")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--frames", type=int, default=60)
    ap.add_argument("--points", type=int, default=150)
    ap.add_argument("--noise", type=float, default=0.0)
    ap.add_argument("--outliers", type=float, default=0.0)
    ap.add_argument("--width", type=int, default=1920)
    ap.add_argument("--height", type=int, default=1080)
    ap.add_argument("--focal", type=float, default=1500.0)
    ap.add_argument("--out", help="output directory for one shot")
    ap.add_argument("--corpus", help="manifest to generate in full (needs --out-root)")
    ap.add_argument("--out-root", help="output root for --corpus")
    ap.add_argument("--write-manifest", help="write the v1 corpus manifest to this path")
    a = ap.parse_args(argv)

    if a.write_manifest:
        Path(a.write_manifest).write_text(json.dumps(build_corpus_manifest(), indent=1) + "\n", encoding="utf-8", newline="\n")
        return
    if a.corpus:
        if not a.out_root:
            ap.error("--corpus needs --out-root")
        generate_corpus(a.corpus, a.out_root)
        return
    if not a.out:
        ap.error("--out is required")
    project, truth = generate(a.scenario, a.seed, a.frames, a.points, a.noise, a.outliers,
                              a.width, a.height, a.focal)
    write_shot(a.out, project, truth)


if __name__ == "__main__":
    main()
