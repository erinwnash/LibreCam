#!/usr/bin/env python3
"""Make a synthetic mocap test shot from a BVH performance: a plate (PNG frames), a LibreCam project with the camera
solved and points tracked, and the output a single-view body tracker might give for it, flawed on purpose.

    python make_demo_shot.py walk.bvh out_folder

The BVH is only read. out_folder must be new or empty. Open out_folder/demo_project.json in LibreCam, then:
Calculate > Markerless Mocap > Load Mocap Clip (clip.json), Quick Align (or Import 2D Joints as Points first, with
joints2d.json), Refine to the Points, Export Aligned Mocap.
Do not run Solve: the camera is already in the project (the Solve panel does not show it), and the actor's points
would disturb a new solve.

What is wrong in the tracker's output: jitter, wrists and ankles drifting in depth, sliding ankles, the ankles
swapping sides for a few frames, the head jumping twice, a missing wrist, and a focal length 30% too long.
truth.json holds where every joint really was, in the project's world.

NumPy is needed (pip install numpy).
"""

from __future__ import annotations

import argparse
import json
import math
import struct
import sys
import zlib
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import npz_to_librecam  # noqa: E402

WIDTH, HEIGHT, FOCAL, FRAMES, FPS = 1280, 720, 1100.0, 72, 24.0

# name, parent, the joint names this goes by in common BVH files (lower case)
BODY = [
    ("pelvis", None, ["hips", "hip"]),
    ("spine", "pelvis", ["spine1", "spine", "chest", "abdomen"]),
    ("neck", "spine", ["neck", "neck1"]),
    ("head", "neck", ["head"]),
    ("left_shoulder", "neck", ["leftarm", "lshldr", "leftshoulder"]),
    ("left_elbow", "left_shoulder", ["leftforearm", "lforearm", "leftelbow"]),
    ("left_wrist", "left_elbow", ["lefthand", "lhand", "leftwrist"]),
    ("right_shoulder", "neck", ["rightarm", "rshldr", "rightshoulder"]),
    ("right_elbow", "right_shoulder", ["rightforearm", "rforearm", "rightelbow"]),
    ("right_wrist", "right_elbow", ["righthand", "rhand", "rightwrist"]),
    ("left_hip", "pelvis", ["leftupleg", "lthigh", "lefthip"]),
    ("left_knee", "left_hip", ["leftleg", "lshin", "leftknee"]),
    ("left_ankle", "left_knee", ["leftfoot", "lfoot", "leftankle"]),
    ("right_hip", "pelvis", ["rightupleg", "rthigh", "righthip"]),
    ("right_knee", "right_hip", ["rightleg", "rshin", "rightknee"]),
    ("right_ankle", "right_knee", ["rightfoot", "rfoot", "rightankle"]),
]
TRACKED = ["pelvis", "head", "left_elbow", "left_wrist", "right_elbow", "right_wrist", "left_knee", "left_ankle",
           "right_knee", "right_ankle"]


def read_bvh(path):
    """(joint names, positions[frames, joints, 3] in the file's units, frames per second)."""
    words = path.read_text(encoding="latin-1").split()
    at = 0

    def take():
        nonlocal at
        at += 1
        return words[at - 1]

    names, parents, offsets, channels = [], [], [], []

    def joint(name, parent):
        index = len(names)
        names.append(name)
        parents.append(parent)
        offsets.append(None)
        channels.append([])
        if take() != "{":
            raise SystemExit("BVH: { expected")
        while True:
            word = take()
            if word == "}":
                return
            if word.upper() == "OFFSET":
                offsets[index] = np.array([float(take()) for _ in range(3)])
            elif word.upper() == "CHANNELS":
                channels[index] = [take().lower() for _ in range(int(take()))]
            elif word.upper() == "JOINT":
                joint(take(), index)
            elif word.upper() == "END":
                take()
                joint(names[index] + "_end", index)
            else:
                raise SystemExit(f"BVH: unexpected {word}")

    while take().upper() != "ROOT":
        pass
    joint(take(), -1)
    while take().upper() != "MOTION":
        pass
    take()
    count = int(take())
    take(), take()
    frame_time = float(take())
    per_frame = sum(len(c) for c in channels)
    values = np.array(words[at:at + count * per_frame], dtype=float).reshape(count, per_frame)

    positions = np.zeros((count, len(names), 3))
    for f in range(count):
        rotations = [None] * len(names)
        k = 0
        for j in range(len(names)):
            r = np.eye(3)
            t = offsets[j].copy()
            for channel in channels[j]:
                v = values[f, k]
                k += 1
                axis = "xyz".index(channel[0])
                if channel.endswith("position"):
                    t[axis] += v
                else:
                    c, s = math.cos(math.radians(v)), math.sin(math.radians(v))
                    m = np.eye(3)
                    i, n = (axis + 1) % 3, (axis + 2) % 3
                    m[i, i], m[i, n], m[n, i], m[n, n] = c, -s, s, c
                    r = r @ m
            p = parents[j]
            if p < 0:
                rotations[j], positions[f, j] = r, t
            else:
                rotations[j] = rotations[p] @ r
                positions[f, j] = positions[f, p] + rotations[p] @ t
    return names, positions, 1.0 / frame_time if frame_time > 0 else FPS


def actor_in_world(path):
    """The performance as BODY joints in the project's world (metres, y down, z away), walking across the view."""
    names, positions, fps = read_bvh(path)
    lower = [n.lower().split(":")[-1] for n in names]
    pick = []
    for name, _, aliases in BODY:
        found = next((lower.index(a) for a in aliases if a in lower), None)
        if found is None:
            raise SystemExit(f"{path.name}: no joint for {name}; try a BVH with the usual humanoid names")
        pick.append(found)
    step = fps / FPS
    # Skip a first frame that is only a reference pose.
    start = 1 if positions.shape[0] > FRAMES * step + 1 else 0
    source = [min(positions.shape[0] - 1, int(round(start + i * step))) for i in range(FRAMES)]
    body = positions[source][:, pick]
    order = {name: i for i, (name, _, _) in enumerate(BODY)}
    chain = ["head", "neck", "spine", "pelvis", "left_hip", "left_knee", "left_ankle"]
    height = sum(np.linalg.norm(body[0, order[a]] - body[0, order[b]]) for a, b in zip(chain, chain[1:]))
    body = body * (1.65 / height)
    body = body * np.array([1.0, -1.0, -1.0])  # the file's y up to the world's y down
    travel = body[-1, 0] - body[0, 0]
    angle = math.atan2(travel[2], travel[0]) if np.linalg.norm(travel[[0, 2]]) > 0.2 else 0.0
    c, s = math.cos(angle), math.sin(angle)
    body = body @ np.array([[c, 0.0, -s], [0.0, 1.0, 0.0], [s, 0.0, c]])
    ankles = body[:, [order["left_ankle"], order["right_ankle"]], 1]
    middle = body[:, 0].mean(axis=0)
    body[..., 0] -= middle[0]
    body[..., 2] += 4.5 - middle[2]
    body[..., 1] += 0.92 - np.percentile(ankles, 95)
    return body


def camera(frame):
    """world -> camera: a slow dolly and rise looking at the actor."""
    u = frame / (FRAMES - 1)
    centre = np.array([-0.9 + 1.8 * u, -0.35 - 0.15 * u, 0.1 * math.sin(math.pi * u)])
    forward = np.array([0.0, 0.1, 4.5]) - centre
    forward /= np.linalg.norm(forward)
    right = np.cross([0.0, 1.0, 0.0], forward)
    right /= np.linalg.norm(right)
    rotation = np.stack([right, np.cross(forward, right), forward])
    return rotation, -rotation @ centre


def quaternion(r):
    w = math.sqrt(max(0.0, 1.0 + r[0, 0] + r[1, 1] + r[2, 2])) / 2.0
    return [w, (r[2, 1] - r[1, 2]) / (4 * w), (r[0, 2] - r[2, 0]) / (4 * w), (r[1, 0] - r[0, 1]) / (4 * w)]


def project(points, rotation, translation):
    c = points @ rotation.T + translation
    return c[..., :2] / c[..., 2:3] * FOCAL + np.array([WIDTH / 2, HEIGHT / 2]), c


def write_png(path, grey):
    def chunk(kind, data):
        return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data))

    rows = b"".join(b"\x00" + row.tobytes() for row in grey)
    header = struct.pack(">IIBBBBB", grey.shape[1], grey.shape[0], 8, 0, 0, 0, 0)
    path.write_bytes(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", header) + chunk(b"IDAT", zlib.compress(rows, 6))
                     + chunk(b"IEND", b""))


def stamp(image, centre, patch):
    half = patch.shape[0] // 2
    x, y = int(round(centre[0])) - half, int(round(centre[1])) - half
    if 0 <= x and 0 <= y and x + patch.shape[1] <= WIDTH and y + patch.shape[0] <= HEIGHT:
        image[y:y + patch.shape[0], x:x + patch.shape[1]] = patch


def line(image, a, b, width, value):
    n = int(max(abs(b - a).max(), 1))
    for t in np.linspace(0.0, 1.0, n + 1):
        x, y = np.round(a + t * (b - a)).astype(int)
        image[max(0, y - width):max(0, y + width), max(0, x - width):max(0, x + width)] = value


def main(argv):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("bvh", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--seed", type=int, default=1)
    args = parser.parse_args(argv)
    if args.out.exists() and any(args.out.iterdir()):
        raise SystemExit(f"{args.out} is not empty")
    rng = np.random.default_rng(args.seed)
    body = actor_in_world(args.bvh)
    names = [n for n, _, _ in BODY]
    parents = [-1 if p is None else names.index(p) for _, p, _ in BODY]

    floor = np.stack([rng.uniform(-3.5, 3.5, 90), np.full(90, 1.0), rng.uniform(2.5, 8.0, 90)], axis=1)
    wall = np.stack([rng.uniform(-4.5, 4.5, 70), rng.uniform(-2.2, 0.9, 70), rng.uniform(7.4, 8.2, 70)], axis=1)
    still = np.concatenate([floor, wall])
    patches = [(rng.integers(0, 2, (5, 5)) * 200 + 30).repeat(3, 0).repeat(3, 1).astype(np.uint8) for _ in still]

    (args.out / "frames").mkdir(parents=True, exist_ok=True)
    poses, seen = [], {}
    for f in range(FRAMES):
        rotation, translation = camera(f)
        poses.append({"frame": f + 1, "q": quaternion(rotation), "t": translation.tolist()})
        image = np.full((HEIGHT, WIDTH), 60, np.uint8)
        uv, c = project(still, rotation, translation)
        for i, p in enumerate(uv):
            if c[i, 2] > 0 and 20 < p[0] < WIDTH - 20 and 20 < p[1] < HEIGHT - 20:
                stamp(image, p, patches[i])
                seen.setdefault(i + 1, []).append([f + 1, *(p + rng.normal(0, 0.2, 2)).tolist()])
        joints, _ = project(body[f], rotation, translation)
        for j, p in enumerate(parents):
            if p >= 0:
                line(image, joints[p], joints[j], 5, 190)
        for j, name in enumerate(names):
            line(image, joints[j], joints[j], 9 if name == "head" else 6, 240)
            if name in TRACKED:
                key = 1001 + TRACKED.index(name)
                seen.setdefault(key, []).append([f + 1, *(joints[j] + rng.normal(0, 0.5, 2)).tolist()])
        write_png(args.out / "frames" / f"demo.{f + 1:04d}.png", image)

    project_file = {
        "schema_version": "1.4",
        "camera": {"image_width": WIDTH, "image_height": HEIGHT, "fx": FOCAL, "fy": FOCAL, "cx": WIDTH / 2,
                   "cy": HEIGHT / 2, "source": "known"},
        "poses": poses,
        "tracks": [{"id": i, "obs": obs} for i, obs in sorted(seen.items()) if len(obs) >= 2],
        "points": [{"track": i + 1, "xyz": still[i].tolist()} for i in range(len(still)) if len(seen.get(i + 1, [])) >= 2],
        "provenance": {"sequence": {"spec": (args.out / "frames").resolve().as_posix()}},
    }
    (args.out / "demo_project.json").write_text(json.dumps(project_file), encoding="utf-8")
    (args.out / "truth.json").write_text(json.dumps({"joints": names, "frames": body.tolist()}), encoding="utf-8")

    # The body tracker's answer: root-relative joints, a camera translation, 2D joints and its own focal length.
    model_focal = 1.3 * FOCAL
    points3d, cam_t, points2d = [], [], []
    for f in range(FRAMES):
        rotation, translation = camera(f)
        uv, c = project(body[f], rotation, translation)
        c = c + rng.normal(0, 0.015, c.shape)
        view = c / np.linalg.norm(c, axis=1, keepdims=True)
        for j, name in enumerate(names):
            if name.endswith(("wrist", "ankle")):
                c[j] += 0.08 * math.sin(0.09 * f + j) * view[j]
            if name.endswith("ankle"):
                c[j, 0] += 0.04 * math.sin(0.35 * f + j)
        a, b = names.index("left_ankle"), names.index("right_ankle")
        if 30 <= f < 36:
            c[[a, b]] = c[[b, a]]
        if f in (20, 50):
            c[names.index("head")] += (0.5, -0.35, 0.4)
        if 40 <= f < 48:
            c[names.index("left_wrist")] = np.nan
        root = c[0].copy()
        root_model = root.copy()
        root_model[2] *= model_focal / FOCAL  # a longer lens puts the same picture further away
        points3d.append(c - root)
        cam_t.append(root_model)
        points2d.append(uv + rng.normal(0, 1.5, uv.shape))
    np.savez(args.out / "body_outputs.npz", pred_keypoints_3d=np.array(points3d), pred_cam_t=np.array(cam_t),
             pred_keypoints_2d=np.array(points2d), focal_length=np.full(FRAMES, model_focal))
    (args.out / "joints.txt").write_text(
        "".join(f"{n}{'' if p is None else ' ' + p}\n" for n, p, _ in BODY), encoding="utf-8")
    npz_to_librecam.main([str(args.out / "body_outputs.npz"), str(args.out / "clip.json"), "--names-file",
                          str(args.out / "joints.txt"), "--fps", str(FPS), "--image-size", f"{WIDTH}x{HEIGHT}",
                          "--keypoints", str(args.out / "joints2d.json")])
    print(f"made {args.out / 'demo_project.json'} from {args.bvh.name}", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
