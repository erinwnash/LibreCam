#!/usr/bin/env python3
"""S05 gate: image sequence -> tracks -> cleaned solve, end to end (chunk 05O).

Synthetic plates: textured planar scenes are rendered to 16 bit PNG sequences with a known camera
path. `librecam run --remove-bad` tracks them from perturbed poses and the gate checks

  * track yield (tracks kept per plate),
  * median and 75th percentile track error against the known surface (px),
  * that the cleaned solve converged, and its RMS residual (px).

Real plates: each directory under `data/plates/` (gitignored, filled by hand or by a fetch script)
with a `plate.json` is run through `librecam track` and checked for yield only, since there is no
truth. When there are none, a SKIPPED summary is printed; real plates are never skipped silently.
See docs/corpus/real_plates.md.

Use a Release build when you have one; `--cli` overrides the search.
Exit: 0 pass, 1 a check failed, 2 setup error (binary missing).
"""
import argparse
import json
import os
import struct
import subprocess
import sys
import tempfile
import zlib
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[2]
PLATE_DIR = REPO / "data" / "plates"

MIN_TRACKS = 20
MAX_MEDIAN_ERROR_PX = 0.01
MAX_P75_ERROR_PX = 0.1
MAX_SOLVE_RMS_PX = 0.1
MIN_REAL_TRACKS = 20

# width, height, focal px, frames, surface slope, surface depth, texture scale, camera step
SYNTHETIC = [
    {"id": "slanted_dolly", "width": 240, "height": 180, "focal": 300.0, "frames": 12,
     "slope": 0.3, "depth": 6.0, "texels": 50.0, "step": [0.05, 0.01, 0.02], "seed": 0},
    {"id": "fronto_slide", "width": 200, "height": 150, "focal": 260.0, "frames": 10,
     "slope": 0.0, "depth": 5.0, "texels": 45.0, "step": [0.06, 0.0, 0.0], "seed": 1},
]


def find_cli(explicit):
    if explicit:
        return Path(explicit)
    for preset in ("windows-release", "linux-release", "windows-debug", "linux-debug"):
        for sub in ("src/cli/Release", "src/cli", "src/cli/Debug"):
            for name in ("librecam.exe", "librecam"):
                p = REPO / "build" / preset / sub / name
                if p.is_file():
                    return p
    return None


class Scene:
    def __init__(self, spec):
        self.s = spec
        self.cx = 0.5 * (spec["width"] - 1)
        self.cy = 0.5 * (spec["height"] - 1)

    def centre(self, frame):
        return np.array(self.s["step"]) * frame

    def on_surface(self, frame, u, v):
        c = self.centre(frame)
        dx, dy = (u - self.cx) / self.s["focal"], (v - self.cy) / self.s["focal"]
        s = (self.s["depth"] + self.s["slope"] * c[0] - c[2]) / (1.0 - self.s["slope"] * dx)
        return c[0] + s * dx, c[1] + s * dy, c[2] + s

    def project(self, frame, x, y, z):
        c = self.centre(frame)
        f = self.s["focal"]
        return self.cx + f * (x - c[0]) / (z - c[2]), self.cy + f * (y - c[1]) / (z - c[2])

    def texture(self, x, y):
        x, y = self.s["texels"] * x, self.s["texels"] * y
        return (0.5 + 0.18 * np.sin(0.41 * x + 0.5) * np.cos(0.37 * y)
                + 0.14 * np.sin(0.29 * x - 0.47 * y + 1.3) + 0.10 * np.cos(0.53 * x + 0.33 * y)
                + 0.06 * np.sin(0.71 * y - 0.2))


def write_png16(path, grey):
    h, w = grey.shape
    samples = np.clip(np.rint(grey * 65535.0), 0, 65535).astype(">u2")
    rows = np.repeat(samples[:, :, None], 3, axis=2).reshape(h, w * 3)
    raw = b"".join(b"\x00" + rows[y].tobytes() for y in range(h))

    def chunk(kind, data):
        body = kind + data
        return struct.pack(">I", len(data)) + body + struct.pack(">I", zlib.crc32(body))

    path.write_bytes(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 16, 2, 0, 0, 0))
                     + chunk(b"IDAT", zlib.compress(raw, 6)) + chunk(b"IEND", b""))


def render(scene, folder):
    s = scene.s
    v, u = np.mgrid[0:s["height"], 0:s["width"]].astype(float)
    for f in range(s["frames"]):
        x, y, _ = scene.on_surface(f, u, v)
        write_png16(folder / f"shot.{f + 1:04d}.png", scene.texture(x, y))


def posed_project(scene, path):
    s = scene.s
    rng = np.random.default_rng(s["seed"])
    poses = [{"frame": f + 1, "q": [1.0, 0.0, 0.0, 0.0],
              "t": (-scene.centre(f) + rng.normal(0.0, 0.01, 3)).tolist()} for f in range(s["frames"])]
    path.write_text(json.dumps({
        "schema_version": "1.1",
        "camera": {"image_width": s["width"], "image_height": s["height"], "fx": s["focal"],
                   "fy": s["focal"], "cx": scene.cx, "cy": scene.cy, "source": "known"},
        "poses": poses, "tracks": [], "points": []}))


def track_errors(scene, project):
    """Worst error per track (px) against the known surface."""
    errors = []
    for track in project["tracks"]:
        # An observation is [frame, u, v] and, since per-frame uncertainties were added, [frame, u, v, sigma].
        obs = [o[:3] for o in track["obs"]]
        f0, u0, v0 = obs[0]
        point = scene.on_surface(f0 - 1, u0, v0)
        errors.append(max(float(np.hypot(u - a, v - b)) for f, u, v in obs[1:]
                          for a, b in [scene.project(f - 1, *point)]))
    return sorted(errors)


def events(proc):
    return [json.loads(l) for l in proc.stderr.splitlines() if l.startswith("{")]


def check_synthetic(cli, spec, work):
    scene = Scene(spec)
    folder = work / spec["id"]
    folder.mkdir()
    render(scene, folder)
    start, out = work / f"{spec['id']}_start.json", work / f"{spec['id']}_solved.json"
    posed_project(scene, start)
    proc = subprocess.run([str(cli), "run", str(folder), "-o", str(out), "--project", str(start),
                           "--min-length", "6", "--fix-intrinsics", "--remove-bad"], capture_output=True, text=True)
    problems, numbers = [], {}
    if proc.returncode != 0:
        return [f"librecam run exited {proc.returncode}: {proc.stderr.strip()[-300:]}"], numbers
    project = json.loads(out.read_text())
    cleaned = next((e for e in events(proc) if e["event"] == "cleaned"), None)
    errors = track_errors(scene, project)
    numbers["tracks"] = len(project["tracks"])
    if len(errors) < MIN_TRACKS:
        problems.append(f"only {len(errors)} tracks kept (< {MIN_TRACKS})")
    else:
        numbers["median_error_px"] = errors[len(errors) // 2]
        numbers["p75_error_px"] = errors[int(0.75 * len(errors))]
        if numbers["median_error_px"] > MAX_MEDIAN_ERROR_PX:
            problems.append(f"median track error {numbers['median_error_px']:.4f} px")
        if numbers["p75_error_px"] > MAX_P75_ERROR_PX:
            problems.append(f"75th percentile track error {numbers['p75_error_px']:.4f} px")
    if cleaned is None:
        problems.append("no cleaned solve reported")
    else:
        numbers["solve_rms_px"] = cleaned["rms_px"]
        if cleaned["status"] != "converged":
            problems.append(f"solve {cleaned['status']}")
        if cleaned["rms_px"] > MAX_SOLVE_RMS_PX:
            problems.append(f"solve RMS {cleaned['rms_px']:.4f} px")
    return problems, numbers


def real_plates(root):
    return sorted(p for p in Path(root).glob("*/plate.json")) if Path(root).is_dir() else []


def check_real(cli, plate_json, work):
    meta = json.loads(plate_json.read_text())
    out = work / f"{plate_json.parent.name}.json"
    proc = subprocess.run([str(cli), "track", str(plate_json.parent / meta["images"]), "-o", str(out),
                           "--min-length", str(meta.get("min_length", 8))], capture_output=True, text=True)
    if proc.returncode != 0:
        return [f"librecam track exited {proc.returncode}"], {}
    tracks = len(json.loads(out.read_text())["tracks"])
    need = meta.get("min_tracks", MIN_REAL_TRACKS)
    return ([] if tracks >= need else [f"only {tracks} tracks (< {need})"]), {"tracks": tracks}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--cli")
    ap.add_argument("--plates", default=str(PLATE_DIR))
    args = ap.parse_args(argv)
    cli = find_cli(args.cli)
    if cli is None or not Path(cli).is_file():
        print("S05 gate: FAILED - librecam CLI not found; build it or pass --cli")
        return 2
    failed = 0
    with tempfile.TemporaryDirectory() as tmp:
        work = Path(tmp)
        for spec in SYNTHETIC:
            problems, numbers = check_synthetic(cli, spec, work)
            print(f"  {'FAIL' if problems else 'ok  '} synthetic {spec['id']}: {numbers}")
            for p in problems:
                print(f"       {p}")
            failed += bool(problems)
        plates = real_plates(args.plates)
        for plate in plates:
            problems, numbers = check_real(cli, plate, work)
            print(f"  {'FAIL' if problems else 'ok  '} real {plate.parent.name}: {numbers}")
            for p in problems:
                print(f"       {p}")
            failed += bool(problems)
    if not plates:
        print(f"  SKIPPED real plates: none in {args.plates} (see docs/corpus/real_plates.md)")
    print(f"S05 gate: {'FAILED' if failed else 'PASSED'}"
          f"{'' if plates else ' (real plates SKIPPED)'}")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
