"""Render a synthetic plate with known camera truth: a ground plane and a back wall seen by a
camera that arcs sideways while panning, with sensor noise. For measuring accuracy end to end.

  render_plate.py OUT_DIR [--frames N] [--noise S] [--seed N]

Writes OUT_DIR/shot.0001.png ... and OUT_DIR/truth.json (focal in pixels, camera centres and
world-from-camera rotations per frame). Standard library plus numpy only.
"""
import argparse
import json
import struct
import zlib
from pathlib import Path

import numpy as np

W, H, FOCAL = 320, 240, 300.0


def texture(x, y, phase):
    return (0.5 + 0.18 * np.sin(0.41 * x + 0.5 + phase) * np.cos(0.37 * y)
            + 0.14 * np.sin(0.29 * x - 0.47 * y + 1.3) + 0.10 * np.cos(0.53 * x + 0.33 * y - phase)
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


def rot_y(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def camera(frame, frames):
    t = frame / max(frames - 1, 1)
    centre = np.array([-0.5 + 1.0 * t, 0.0, 0.3 * t])       # slides sideways, pushes in a little
    r_wc = rot_y(np.deg2rad(-6.0 + 12.0 * t))                # pans while it slides
    return centre, r_wc


def render(frame, frames, rng, noise, k1=0.0):
    centre, r_wc = camera(frame, frames)
    v, u = np.mgrid[0:H, 0:W].astype(float)
    xd, yd = (u - 0.5 * (W - 1)) / FOCAL, (v - 0.5 * (H - 1)) / FOCAL
    xu, yu = xd.copy(), yd.copy()
    for _ in range(20):  # invert x_d = x_u (1 + k1 r_u^2) by fixed point
        scale = 1.0 + k1 * (xu * xu + yu * yu)
        xu, yu = xd / scale, yd / scale
    d_cam = np.stack([xu, yu, np.ones_like(u)], -1)
    d = d_cam @ r_wc.T                                         # world directions
    img = np.zeros((H, W))
    best = np.full((H, W), np.inf)
    # Ground plane y = 1.0 (y down), back wall z = 7.0.
    for kind, offset, phase in (("ground", 1.0, 0.0), ("wall", 7.0, 2.0)):
        axis = 1 if kind == "ground" else 2
        with np.errstate(divide="ignore", invalid="ignore"):
            s = (offset - centre[axis]) / d[..., axis]
        hit = (s > 0) & (s < best)
        p = centre + d * s[..., None]
        a, b = (p[..., 0], p[..., 2]) if kind == "ground" else (p[..., 0], p[..., 1])
        img = np.where(hit, texture(40.0 * a, 40.0 * b, phase), img)
        best = np.where(hit, s, best)
    return np.clip(img + rng.normal(0.0, noise, img.shape), 0.0, 1.0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--frames", type=int, default=16)
    ap.add_argument("--noise", type=float, default=0.004)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--k1", type=float, default=0.0, help="radial distortion, Brown-Conrady k1")
    a = ap.parse_args()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(a.seed)
    truth = {"k1": a.k1, "focal_px": FOCAL, "width": W, "height": H, "frames": []}
    for f in range(a.frames):
        write_png16(out / f"shot.{f + 1:04d}.png", render(f, a.frames, rng, a.noise, a.k1))
        c, r = camera(f, a.frames)
        truth["frames"].append({"frame": f + 1, "centre": c.tolist(), "r_world_from_camera": r.tolist()})
    (out / "truth.json").write_text(json.dumps(truth))


if __name__ == "__main__":
    main()
