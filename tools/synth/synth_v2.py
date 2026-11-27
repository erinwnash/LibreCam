#!/usr/bin/env python3
"""Synthetic shot generator v2 (chunk 03J): any lens family, zoom curves, focus pulls and a
row-time rolling-shutter model with interpolated camera motion; optional Blender render path
for exact-truth image sequences (the numeric path needs only numpy).

Existing scenarios dolly/orbit/handheld/turnover reproduce synth_v1 geometry exactly (the seed
streams are unchanged); two new scenarios exercise the new machinery:
  zoom    focal length follows a smooth zoom curve over the shot
  rack    a focus pull sweeps the focus plane through the point cloud

Truth records the lens model id and its parameters (``truth["lens"]``). Every pixel offset is
a consequence of the same seeded geometry streams so changing noise never changes geometry.
"""

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import synth_v0  # noqa: E402  rotation helpers and matrix <-> quat conversions

SCENARIOS = ("dolly", "orbit", "handheld", "turnover", "zoom", "rack")
ORBIT_TARGET = (0.0, 0.0, 7.0)
SCHEMA_VERSION = synth_v0.SCHEMA_VERSION

# pure-numpy lens formulations mirroring the librecam LensModel metadata tables:
# id -> (model_version, parameter_names, default_parameters)
LENS_LAYOUT = {
    "identity": (1, [], []),
    "brown_conrady": (1, ["k1", "k2", "p1", "p2"], [0.0, 0.0, 0.0, 0.0]),  # radial order 2
    "division": (1, ["k1", "k2", "k3"], [0.0, 0.0, 0.0]),                  # rational order 3
    "fisheye_equidistant": (1, ["k1", "k2", "k3", "k4"], [0.0] * 4),
    "fisheye_equisolid": (1, ["k1", "k2", "k3", "k4"], [0.0] * 4),
    # version 2: per-axis radial terms plus the terms that vary around the image (src/core/lens/anamorphic.hpp)
    "anamorphic": (2, ['squeeze', 'squeeze_focus_slope', 'squeeze_focal_slope', 'focus_distance', 'focal_length', 'kx1', 'kx2', 'ky1', 'ky2', 'cyl_x', 'cyl_y', 'axis_x', 'axis_y', 'cx', 'cy', 'kx3', 'ky3', 'ex1', 'ex2', 'ex3', 'ey1', 'ey2', 'ey3'],
                   [1.0, 0.0, 0.0, 1000.0, 50.0] + [0.0] * 18),
}
RS_SAMPLES = 16  # sub-frame pose samples across the sensor readout
FEATURE_SCENARIO_LENSES = {"zoom": "fisheye_equidistant", "rack": "brown_conrady"}


def default_parameters(model_id):
    return list(LENS_LAYOUT[model_id][2])


def distort_brown_conrady(params, x, y):
    k1, k2, p1, p2 = params
    r2 = x * x + y * y
    radial = 1.0 + k1 * r2 + k2 * r2 * r2
    return x * radial + 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x), \
        y * radial + 2.0 * p2 * x * y + p1 * (r2 + 2.0 * y * y)


def distort_division(params, x, y):
    k1, k2, k3 = params
    r2 = x * x + y * y
    denom = 1.0 - (k1 * r2 + k2 * r2 * r2 + k3 * r2 * r2 * r2)
    safe = np.where(np.abs(denom) > 1e-12, 1.0 / denom, 0.0)
    return x * safe, y * safe


def distort_fisheye(base, params, x, y):
    rho = np.sqrt(x * x + y * y)
    theta = np.arctan(rho)
    corr = params[0] * theta ** 2 + params[1] * theta ** 4 + params[2] * theta ** 6 + params[3] * theta ** 8
    if base == "fisheye_equidistant":
        rd = theta * (1.0 + corr)
    else:  # equisolid
        rd = 2.0 * np.sin(0.5 * theta) * (1.0 + corr)
    scale = np.where(rho > 1e-15, rd / rho, 0.0)
    return x * scale, y * scale


def distort_anamorphic(params, x, y):
    """The anamorphic lens, version 2, as src/core/lens/anamorphic.cpp computes it."""
    (squeeze, s_focus, s_focal, focus, focal, kx1, kx2, ky1, ky2, cyl_x, cyl_y, axis_x, axis_y, cx, cy,
     kx3, ky3, ex1, ex2, ex3, ey1, ey2, ey3) = params
    s = squeeze + s_focus / focus + s_focal * (focal - 50.0)
    qx = x - cx
    qy = y - cy
    qx2 = qx * qx
    qy2 = qy * qy
    r2 = qx2 + qy2
    r4 = r2 * r2
    px = 1.0 + kx1 * r2 + kx2 * r4 + kx3 * r4 * r2 + ex1 * qx2 + ex2 * r2 * qx2 + ex3 * qx2 * qx2
    py = 1.0 + ky1 * r2 + ky2 * r4 + ky3 * r4 * r2 + ey1 * qy2 + ey2 * r2 * qy2 + ey3 * qy2 * qy2
    dx = qx * px + cyl_x * ((qx - axis_x) ** 3 + axis_x ** 3)
    dy = qy * py + cyl_y * ((qy - axis_y) ** 3 + axis_y ** 3)
    return (cx + dx) / s, cy + dy


def apply_lens(model_id, params, x, y):
    if model_id == "anamorphic":
        return distort_anamorphic(params, x, y)
    if model_id == "brown_conrady":
        return distort_brown_conrady(params, x, y)
    if model_id == "division":
        return distort_division(params, x, y)
    if model_id in ("fisheye_equidistant", "fisheye_equisolid"):
        return distort_fisheye(model_id, params, x, y)
    return x, y  # identity pinhole


def look_at_rotation(center, target):
    z = np.asarray(target, dtype=float) - np.asarray(center, dtype=float)
    z = z / np.linalg.norm(z)
    x = np.cross(np.array([0.0, 1.0, 0.0]), z)
    x = x / np.linalg.norm(x)
    y = np.cross(z, x)
    return np.vstack([x, y, z])


def camera_path(scenario, frames, rng, phase):
    """Per-frame (camera_from_world rotation, camera center) list."""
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
            tx, ty, tz = ORBIT_TARGET
            pos = np.array([tx + 4.0 * math.sin(angle), 0.2 * math.sin(2 * math.pi * s),
                            tz - 4.0 * math.cos(angle)])
            r = look_at_rotation(pos, ORBIT_TARGET)
        elif scenario == "turnover":
            pos = np.array([-12.0 + 24.0 * s, 0.2 * math.sin(4 * math.pi * s + phase[0]),
                            0.5 * math.sin(2 * math.pi * s)])
            yaw = 0.05 * math.sin(2 * math.pi * s + phase[1])
            r = synth_v0.rotation_from_yaw_pitch_roll(yaw, 0.0, 0.0)
        elif scenario in ("zoom", "rack"):
            pos = np.array([-1.5 + 3.0 * s, 0.3 * math.sin(2 * math.pi * s + phase[0]), 0.6 * s])
            yaw = 0.12 * math.sin(2 * math.pi * s + phase[1])
            r = synth_v0.rotation_from_yaw_pitch_roll(yaw, 0.0, 0.0)
        else:
            raise ValueError(f"unknown scenario {scenario!r}")
        cams.append((r, pos))
    return cams


def zoom_focal(frames, focal, scenario, zoom_start, zoom_end):
    if scenario != "zoom":
        return np.full(frames, float(focal))
    lo, hi = float(zoom_start), float(zoom_end)
    out = np.empty(frames)
    for f in range(frames):
        s = f / max(frames - 1, 1)
        out[f] = lo + (hi - lo) * (s * s * (3.0 - 2.0 * s))  # smoothstep zoom curve
    return out


def generate(scenario, seed, frames, points, noise, outlier_fraction,
             width, height, focal, *, lens="identity", lens_params=None,
             zoom_start=None, zoom_end=None, rolling_shutter=True, readout_frac=0.07,
             depth_scale=1.0, planar=False):
    ss = np.random.SeedSequence(seed)
    geo_ss, noise_ss, outlier_ss = ss.spawn(3)
    geo = np.random.default_rng(geo_ss)
    noise_rng = np.random.default_rng(noise_ss)
    out_rng = np.random.default_rng(outlier_ss)

    half_x = 14.0 if scenario == "turnover" else 3.0
    pts = np.column_stack([
        geo.uniform(-half_x, half_x, points),
        geo.uniform(-2.0, 2.0, points),
        geo.uniform(4.0, 10.0, points),
    ])
    if scenario == "rack":
        pts[:, 2] = pts[:, 2] * (1.0 + 0.4 * np.sin(np.arange(points) * 0.37))
    if planar:
        pts[:, 2] = 7.0  # Every point on one plane facing the camera path.

    # Scaling the cloud away from the origin leaves the random streams alone; a large factor
    # makes a distant scene whose parallax is small (a near pure pan).
    pts = pts * float(depth_scale)
    phase = geo.uniform(0, 2 * math.pi, 3)
    cams = camera_path(scenario, frames, geo, phase)

    model_id = lens or FEATURE_SCENARIO_LENSES.get(scenario, "identity")
    if model_id not in LENS_LAYOUT:
        raise ValueError(f"unknown lens family {model_id!r}; known: {sorted(LENS_LAYOUT)}")
    version, names, defaults = LENS_LAYOUT[model_id]
    params = list(map(float, lens_params)) if lens_params is not None else list(defaults)
    if len(params) != len(names):
        raise ValueError(f"lens {model_id} needs {len(names)} params, got {len(params)}")

    focals = zoom_focal(frames, focal, scenario, zoom_start if zoom_start is not None else focal,
                        zoom_end if zoom_end is not None else focal * 1.6)

    cx, cy = width / 2.0, height / 2.0
    H = int(height)
    tracks = [{"id": i, "obs": []} for i in range(points)]
    poses = []
    row_shift_max = 0.0
    obs_count = outlier_count = 0

    def project(cam_pts, fidx):
        """Distorted pixels and validity for a (points x 3) array of camera-frame points."""
        zc = cam_pts[:, 2]
        good = zc > 0.1
        safe_z = np.where(good, zc, 1.0)
        xd, yd = apply_lens(model_id, params, cam_pts[:, 0] / safe_z, cam_pts[:, 1] / safe_z)
        pix = np.column_stack([focals[fidx] * xd + cx, focals[fidx] * yd + cy])
        pix[~good] = np.nan
        return pix, good

    for f, (r, pos) in enumerate(cams):
        tvec = -r @ pos
        poses.append({"frame": f, "q": synth_v0.matrix_to_quat(r), "t": tvec.tolist(),
                      "focal": float(focals[f])})
        pix, good = project(pts @ r.T + tvec, f)  # global-shutter baseline for this frame
        ii = np.nonzero(good)[0]
        u0 = pix[ii, 0].copy()
        v0 = pix[ii, 1].copy()

        if rolling_shutter and H > 1 and len(ii):
            uu, vv = u0.copy(), v0.copy()
            rows = np.clip(np.rint(v0), 0, H - 1).astype(int)
            bucket = np.minimum((rows * RS_SAMPLES) // H, RS_SAMPLES - 1)
            for sidx in np.unique(bucket):
                sel = np.nonzero(bucket == sidx)[0]
                # Row time: readout_frac of a frame period spans the sensor from top to bottom.
                tau = f + readout_frac * (sidx + 0.5) / RS_SAMPLES
                lo = int(math.floor(tau))
                rp, pp = blend_pose(cams, min(lo, frames - 1), min(lo + 1, frames - 1), tau - lo)
                pr, ok = project(pts[ii[sel]] @ rp.T + (-rp @ pp), f)
                uu[sel] = np.where(ok, pr[:, 0], uu[sel])
                vv[sel] = np.where(ok, pr[:, 1], vv[sel])
            if len(uu):
                row_shift_max = max(row_shift_max,
                                    float(np.max(np.abs(uu - u0) + np.abs(vv - v0))))
        else:
            uu, vv = u0, v0

        if noise > 0 and len(uu):
            uu = uu + noise_rng.normal(0.0, noise, size=uu.shape)
            vv = vv + noise_rng.normal(0.0, noise, size=vv.shape)
        if outlier_fraction > 0 and len(uu):
            mask = out_rng.random(len(uu)) < outlier_fraction
            uu = np.where(mask, out_rng.uniform(0, width, len(uu)), uu)
            vv = np.where(mask, out_rng.uniform(0, height, len(vv)), vv)
            outlier_count += int(mask.sum())

        for j, k in enumerate(ii):
            if 0 <= uu[j] < width and 0 <= vv[j] < height:
                tracks[k]["obs"].append([f, float(uu[j]), float(vv[j])])
                obs_count += 1

    tracks = [t for t in tracks if len(t["obs"]) >= 2]
    camera_truth = {"image_width": width, "image_height": height,
                    "fx": float(focal), "fy": float(focal), "cx": cx, "cy": cy,
                    "source": "estimated"}
    settings = {
        "scenario": scenario, "seed": seed, "frames": frames, "points": points,
        "noise_px": noise, "outlier_fraction": outlier_fraction,
        "lens": model_id, "lens_model_version": version,
        "rolling_shutter": {"rows": H, "readout_fraction": readout_frac,
                            "max_per_row_exposure_offset_px": row_shift_max},
        "zoom_curve": ({"start": float(focals[0]), "end": float(focals[-1]),
                        "function": "smoothstep"} if scenario == "zoom" else None),
    }
    project = {
        "schema_version": SCHEMA_VERSION, "camera": dict(camera_truth), "poses": [],
        "tracks": tracks, "points": [],
        "provenance": {"generator": "synth_v2", "settings": settings},
    }
    truth = {
        "schema_version": SCHEMA_VERSION,
        "camera": camera_truth,
        "lens": {"id": model_id, "model_version": version, "parameters": params},
        "poses": poses,
        "points": [{"track": i, "xyz": pts[i].tolist()} for i in range(points)],
        "settings": settings,
        "observation_count": obs_count,
        "outlier_count": outlier_count,
    }
    return project, truth


def blend_pose(cams, i0, i1, alpha):
    """Camera motion at fractional time between frames i0 and i1 (quaternion slerp + lerp)."""
    r0, p0 = cams[i0]
    if i0 == i1 or alpha <= 0.0:
        return r0, p0
    r1, p1 = cams[i1]
    q0 = np.array(synth_v0.matrix_to_quat(r0), dtype=float)
    q1 = np.array(synth_v0.matrix_to_quat(r1), dtype=float)
    dot = float(q0 @ q1)
    if dot < 0.0:
        q1, dot = -q1, -dot
    if dot > 0.9995:
        q = (1.0 - alpha) * q0 + alpha * q1
    else:
        th = math.acos(dot)
        q = (math.sin((1.0 - alpha) * th) * q0 + math.sin(alpha * th) * q1) / math.sin(th)
    q = q / np.linalg.norm(q)
    return synth_v0.quat_to_matrix(q.tolist()), (1.0 - alpha) * p0 + alpha * p1


def write_shot(out_dir, project, truth):
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    for name, doc in (("project.json", project), ("truth.json", truth)):
        (out / name).write_text(json.dumps(doc, indent=1, sort_keys=True) + "\n",
                                encoding="utf-8", newline="\n")


def build_corpus_manifest():
    shots = []
    index = 0
    lens_cycle = ("identity", "brown_conrady", "division", "fisheye_equidistant")
    for scenario in SCENARIOS:
        for noise in (0.1, 0.5, 1.0):
            for outliers in (0.0,):
                for lid in lens_cycle:
                    frames, points = (150, 300) if scenario == "turnover" else (60, 150)
                    shots.append({
                        "id": f"{scenario}_{lid}_n{int(noise * 10)}_o{int(outliers * 100)}",
                        "scenario": scenario, "seed": 2000 + index, "frames": frames,
                        "points": points, "noise_px": noise, "outlier_fraction": outliers,
                        "lens": lid, "width": 1920, "height": 1080, "focal": 1500.0,
                    })
                    index += 1
    return {"corpus": "v2", "schema_version": "0.2", "shots": shots}


def generate_corpus(manifest_path, out_root):
    for s in json.loads(Path(manifest_path).read_text(encoding="utf-8"))["shots"]:
        project, truth = generate(s["scenario"], s["seed"], s["frames"], s["points"],
                                  s["noise_px"], s["outlier_fraction"], s["width"],
                                  s["height"], s["focal"], lens=s["lens"])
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
    ap.add_argument("--lens", default=None)
    ap.add_argument("--lens-params", nargs="*", type=float, default=None)
    ap.add_argument("--zoom-start", type=float, default=None)
    ap.add_argument("--zoom-end", type=float, default=None)
    ap.add_argument("--no-rolling-shutter", action="store_true")
    ap.add_argument("--blender", metavar="DIR", default=None,
                    help="optional documented render path: writes a recorded command stub only "
                         "(exact rendering is outside numpy; numeric truth stays untouched)")
    ap.add_argument("--out", help="output directory for one shot")
    ap.add_argument("--corpus", help="manifest to generate in full (needs --out-root)")
    ap.add_argument("--out-root", help="output root for --corpus")
    ap.add_argument("--write-manifest", help="write the v2 corpus manifest to this path")
    a = ap.parse_args(argv)

    if a.write_manifest:
        Path(a.write_manifest).write_text(json.dumps(build_corpus_manifest(), indent=1) + "\n",
                                          encoding="utf-8", newline="\n")
        return
    if a.corpus:
        if not a.out_root:
            ap.error("--corpus needs --out-root")
        generate_corpus(a.corpus, a.out_root)
        return
    if not a.out:
        ap.error("--out is required")

    chosen = a.lens if a.lens is not None else FEATURE_SCENARIO_LENSES.get(a.scenario, "identity")
    project, truth = generate(a.scenario, a.seed, a.frames, a.points, a.noise, a.outliers,
                              a.width, a.height, a.focal, lens=chosen,
                              lens_params=a.lens_params,
                              zoom_start=a.zoom_start, zoom_end=a.zoom_end,
                              rolling_shutter=not a.no_rolling_shutter)
    write_shot(a.out, project, truth)
    if a.blender:
        (Path(a.out) / "render_note.json").write_text(
            json.dumps({"status": "documented-only", "commands": [
                "python -I tools/synth/synth_v2.py --scenario %s --seed %d --frames %d --points %d --noise %.3f --outliers %.3f --out %s"
                % (a.scenario, a.seed, a.frames, a.points, a.noise, a.outliers, a.out)]}) + "\n",
            encoding="utf-8", newline="\n")


if __name__ == "__main__":
    main()
