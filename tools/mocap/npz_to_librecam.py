#!/usr/bin/env python3
"""Convert joint positions from a NumPy archive (.npz or .npy) to LibreCam mocap JSON.

Markerless capture tools commonly save their joints as an array of shape (frames, joints, 3), in the camera's frame
or in a world frame of their own. This writes them in the form Calculate > Markerless Mocap > Load Mocap Clip reads.
Only joint positions are taken: no body model is needed or used.

    python npz_to_librecam.py results.npz out.json --key joints_cam --fps 30 --units m --space camera

--key        the array to take (default: the first array shaped (frames, joints, 3))
--names      joint names, comma separated, or a preset: body24 or body22 (default: body24 for 24 joints, body22
             for 22, else joint0, joint1, ...)
--person     for an array shaped (frames, people, joints, 3), which person (default 0)
--space      "camera" when the joints are relative to the camera that saw them, "world" for a space of the tool's own
--units      m, cm or mm (the unit the array is in)

NumPy is needed (pip install numpy). Writes nothing over an existing file unless --force is given.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

# The common 24-joint body layout used by learned body models (names and parents; only the joint order matters).
BODY24 = [
    ("pelvis", -1), ("left_hip", 0), ("right_hip", 0), ("spine1", 0), ("left_knee", 1), ("right_knee", 2),
    ("spine2", 3), ("left_ankle", 4), ("right_ankle", 5), ("spine3", 6), ("left_foot", 7), ("right_foot", 8),
    ("neck", 9), ("left_collar", 9), ("right_collar", 9), ("head", 12), ("left_shoulder", 13),
    ("right_shoulder", 14), ("left_elbow", 16), ("right_elbow", 17), ("left_wrist", 18), ("right_wrist", 19),
    ("left_hand", 20), ("right_hand", 21),
]
BODY22 = BODY24[:22]


def pick_array(archive, key):
    import numpy as np

    if isinstance(archive, np.ndarray):
        return archive
    if key:
        if key not in archive:
            raise SystemExit(f"no array named {key!r}; the archive has: {', '.join(archive.files)}")
        return archive[key]
    for name in archive.files:
        a = archive[name]
        if a.ndim in (3, 4) and a.shape[-1] == 3:
            print(f"taking {name!r} {a.shape}", file=sys.stderr)
            return a
    raise SystemExit(f"no array shaped (frames, joints, 3) in: {', '.join(archive.files)}; name one with --key")


def main(argv):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("input", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--key")
    parser.add_argument("--names")
    parser.add_argument("--person", type=int, default=0)
    parser.add_argument("--fps", type=float, default=0.0)
    parser.add_argument("--units", choices=["m", "cm", "mm"], default="m")
    parser.add_argument("--space", choices=["camera", "world"], default="camera")
    parser.add_argument("--force", action="store_true")
    args = parser.parse_args(argv)

    try:
        import numpy as np
    except ImportError:
        raise SystemExit("NumPy is needed: pip install numpy")
    if args.output.exists() and not args.force:
        raise SystemExit(f"{args.output} exists; pass --force to replace it")

    archive = np.load(args.input, allow_pickle=False)
    joints = np.asarray(pick_array(archive, args.key), dtype=float)
    if joints.ndim == 4:
        joints = joints[:, args.person]
    if joints.ndim != 3 or joints.shape[-1] != 3:
        raise SystemExit(f"expected (frames, joints, 3), got {joints.shape}")
    count = joints.shape[1]

    if args.names in (None, "") and count in (24, 22):
        layout = BODY24 if count == 24 else BODY22
    elif args.names == "body24":
        layout = BODY24
    elif args.names == "body22":
        layout = BODY22
    elif args.names:
        layout = [(n.strip(), -1) for n in args.names.split(",")]
    else:
        layout = [(f"joint{i}", -1) for i in range(count)]
    if len(layout) != count:
        raise SystemExit(f"{len(layout)} names for {count} joints")

    frames = []
    for f in range(joints.shape[0]):
        row = []
        for j in range(count):
            p = joints[f, j]
            row.append([float(v) for v in p] if all(math.isfinite(v) for v in p) else None)
        frames.append(row)
    out = {
        "format": "librecam-mocap",
        "version": 1,
        "name": args.input.stem,
        "fps": args.fps,
        "units": args.units,
        "space": args.space,
        "joints": [{"name": n, "parent": p} for n, p in layout],
        "frames": frames,
    }
    args.output.write_text(json.dumps(out), encoding="utf-8")
    print(f"wrote {args.output}: {count} joints, {len(frames)} frames", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
