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

Single-view body trackers: when the input holds pred_keypoints_3d (one .npz with every frame stacked, or a folder of
one .npz per frame, taken in name order), the 3D keypoints are placed by pred_cam_t in the camera's frame, the focal
length the model assumed is kept, and --keypoints also writes its 2D joints (Calculate > Markerless Mocap > Import 2D
Joints as Points). Give the image size the model saw with --image-size, and the joints' names with --names-file.

    python npz_to_librecam.py outputs/ clip.json --names-file joints.txt --fps 30 --image-size 1920x1080 \
        --keypoints joints2d.json

--names-file  one joint per line: its name, then optionally its parent's name. Names with "left", "right", "head",
              "foot", "ankle" and the like let LibreCam find swaps, up and foot contacts.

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


def read_names(path):
    """[(name, parent index)] from a names file: "name [parent]" per line, parents listed before their children."""
    rows = [line.split() for line in path.read_text(encoding="utf-8").splitlines() if line.strip()]
    index = {}
    layout = []
    for row in rows:
        parent = row[1] if len(row) > 1 else None
        if parent is not None and parent not in index:
            raise SystemExit(f"{path}: parent {parent!r} of {row[0]!r} is not listed before it")
        index[row[0]] = len(layout)
        layout.append((row[0], -1 if parent is None else index[parent]))
    return layout


def body_outputs(path, person):
    """(keypoints3d, cam_t, keypoints2d or None, focal or None) over all frames, from a file or a folder of files."""
    import numpy as np

    keys = ("pred_keypoints_3d", "pred_cam_t", "pred_keypoints_2d", "focal_length")
    files = sorted(path.glob("*.npz")) if path.is_dir() else [path]
    if not files:
        raise SystemExit(f"no .npz files in {path}")
    columns = {k: [] for k in keys}
    for file in files:
        with np.load(file, allow_pickle=False) as a:
            if "pred_keypoints_3d" not in a:
                raise SystemExit(f"{file} has no pred_keypoints_3d")
            points = np.asarray(a["pred_keypoints_3d"], dtype=float)
            stacked = not path.is_dir()
            for key in keys:
                if key not in a:
                    continue
                v = np.asarray(a[key], dtype=float)
                if not stacked:
                    # One frame per file, possibly with a leading axis of people.
                    if points.ndim == 3:
                        v = v[person] if v.ndim else v
                    v = v[None]
                elif points.ndim == 4:
                    v = v[:, person] if v.ndim > 1 else v
                columns[key].append(v)
    out = []
    for key in keys:
        if columns[key] and columns[key][0].ndim == 0:
            columns[key] = [np.atleast_1d(v) for v in columns[key]]
        out.append(np.concatenate(columns[key]) if columns[key] else None)
    return out


def reprojection_check(joints, points2d, focal, size):
    """Median pixels between the placed 3D joints seen through the model's lens and its own 2D joints. A large value
    means the arrays are not what this converter takes them for."""
    import numpy as np

    z = joints[..., 2]
    with np.errstate(invalid="ignore", divide="ignore"):
        seen = joints[..., :2] / z[..., None] * focal + np.array([size[0] / 2.0, size[1] / 2.0])
    distance = np.linalg.norm(seen - points2d[..., :2], axis=-1)
    distance = distance[np.isfinite(distance) & (z > 0)]
    return float(np.median(distance)) if distance.size else float("inf")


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
    parser.add_argument("--names-file", type=Path)
    parser.add_argument("--image-size", help="WIDTHxHEIGHT of the images the model saw")
    parser.add_argument("--keypoints", type=Path, help="also write the 2D joints here")
    parser.add_argument("--force", action="store_true")
    args = parser.parse_args(argv)

    try:
        import numpy as np
    except ImportError:
        raise SystemExit("NumPy is needed: pip install numpy")
    for target in (args.output, args.keypoints):
        if target is not None and target.exists() and not args.force:
            raise SystemExit(f"{target} exists; pass --force to replace it")
    size = None
    if args.image_size:
        try:
            size = tuple(int(v) for v in args.image_size.lower().split("x"))
            assert len(size) == 2 and min(size) > 0
        except (ValueError, AssertionError):
            raise SystemExit("--image-size is WIDTHxHEIGHT, for example 1920x1080")

    focal = None
    points2d = None
    is_body = args.input.is_dir()
    if not is_body and args.input.suffix.lower() == ".npz":
        with np.load(args.input, allow_pickle=False) as a:
            is_body = "pred_keypoints_3d" in a.files and not args.key
    if is_body:
        joints, cam_t, points2d, focal_values = body_outputs(args.input, args.person)
        if cam_t is not None:
            joints = joints + cam_t.reshape(joints.shape[0], 1, 3)
        if focal_values is not None:
            focal = float(np.median(focal_values))
        args.space = "camera"
        args.units = "m"
    else:
        archive = np.load(args.input, allow_pickle=False)
        joints = np.asarray(pick_array(archive, args.key), dtype=float)
    if args.keypoints is not None and (points2d is None or size is None):
        raise SystemExit("--keypoints needs pred_keypoints_2d in the input, and --image-size")
    if joints.ndim == 4:
        joints = joints[:, args.person]
    if joints.ndim != 3 or joints.shape[-1] != 3:
        raise SystemExit(f"expected (frames, joints, 3), got {joints.shape}")
    count = joints.shape[1]

    if args.names_file:
        layout = read_names(args.names_file)
    elif args.names in (None, "") and count in (24, 22):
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
    if focal and size:
        out["focal_px"] = focal
        out["image_width"] = size[0]
    elif focal:
        print("note: give --image-size to keep the model's focal length", file=sys.stderr)
    if focal and size and points2d is not None:
        error = reprojection_check(joints, points2d, focal, size)
        print(f"check: the 3D joints land {error:.1f} px from the 2D joints (median)", file=sys.stderr)
        if not error < 10.0:
            print("WARNING: the 3D and 2D joints do not agree, so the clip is probably placed wrongly. Check that",
                  "pred_cam_t is a translation in metres (not a weak-perspective [scale, x, y]), that the axes are x",
                  "right, y down, z forward, and that --image-size is the size of the images the model saw.",
                  sep=chr(10), file=sys.stderr)
    if args.keypoints is not None:
        rows = []
        for f in range(points2d.shape[0]):
            rows.append([[float(p[0]), float(p[1]), float(p[2]) if len(p) > 2 else 1.0]
                         if all(math.isfinite(v) for v in p) else None for p in points2d[f]])
        args.keypoints.write_text(json.dumps({
            "format": "librecam-keypoints", "version": 1, "fps": args.fps, "image_width": size[0],
            "image_height": size[1], "joints": [n for n, _ in layout], "frames": rows}), encoding="utf-8")
        print(f"wrote {args.keypoints}: {count} joints, {len(rows)} frames", file=sys.stderr)
    args.output.write_text(json.dumps(out), encoding="utf-8")
    print(f"wrote {args.output}: {count} joints, {len(frames)} frames", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
