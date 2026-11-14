"""JSON, CSV and CHAN: standard library only."""
from __future__ import annotations

import json
import math
from pathlib import Path

from .common import (FLIP, Check, camera_in_y_up, from_euler, matmul, max_abs_diff, quat_to_matrix,
                     skipped, verdict)

TOL_PLAIN = 1e-9  # twelve significant digits are written


def _frames(truth):
    return {f["frame"]: f for f in truth["frames"]}


def check_json(folder: Path, truth) -> Check:
    path = folder / "json" / "scene.json"
    if not path.is_file():
        return skipped("json", "scene.json was not written")
    data = json.loads(path.read_text(encoding="utf-8"))
    want = _frames(truth)
    worst = 0.0
    if len(data["frames"]) != len(want):
        return Check("json", "FAIL", TOL_PLAIN, float("inf"), "frame count differs")
    for f in data["frames"]:
        t = want[f["frame"]]
        worst = max(worst, max_abs_diff(f["position"], t["position"]),
                    max_abs_diff(quat_to_matrix(f["rotation"]), quat_to_matrix(t["quaternion_wxyz"])))
    pts = {p["id"]: p["position"] for p in data["points"]}
    for p in truth["points"]:
        worst = max(worst, max_abs_diff(pts[p["id"]], p["position"]))
    return verdict("json", TOL_PLAIN, worst, "camera path and points, native convention")


def check_csv(folder: Path, truth) -> Check:
    path = folder / "csv" / "camera.csv"
    if not path.is_file():
        return skipped("csv", "camera.csv was not written")
    want = _frames(truth)
    worst = 0.0
    rows = [line for line in path.read_text(encoding="utf-8").splitlines()
            if line and not line.startswith("#")]
    if rows[0] != "frame,tx,ty,tz,qw,qx,qy,qz":
        return Check("csv", "FAIL", TOL_PLAIN, float("inf"), "unexpected header")
    if len(rows) - 1 != len(want):
        return Check("csv", "FAIL", TOL_PLAIN, float("inf"), "frame count differs")
    for row in rows[1:]:
        v = row.split(",")
        t = want[int(v[0])]
        worst = max(worst, max_abs_diff([float(x) for x in v[1:4]], t["position"]),
                    max_abs_diff(quat_to_matrix([float(x) for x in v[4:8]]), quat_to_matrix(t["quaternion_wxyz"])))
    return verdict("csv", TOL_PLAIN, worst, "camera path, native convention")


def check_chan(folder: Path, truth) -> Check:
    path = folder / "chan" / "camera.chan"
    if not path.is_file():
        return skipped("chan", "camera.chan was not written")
    want = _frames(truth)
    k = truth["intrinsics"]
    vfov = 2.0 * math.degrees(math.atan(truth["image"]["height"] / (2.0 * k["fy"])))
    worst = 0.0
    lines = [line for line in path.read_text(encoding="utf-8").splitlines() if line.strip()]
    if len(lines) != len(want):
        return Check("chan", "FAIL", TOL_PLAIN, float("inf"), "frame count differs")
    for line in lines:
        v = line.split()
        t = want[int(v[0])]
        # cg convention: the camera looks down -z with +y up; the world is untouched. Order ZXY.
        r_file = from_euler("ZXY", [float(x) for x in v[4:7]])
        r_want = matmul(quat_to_matrix(t["quaternion_wxyz"]), FLIP)
        worst = max(worst, max_abs_diff([float(x) for x in v[1:4]], t["position"]),
                    max_abs_diff(r_file, r_want), abs(float(v[7]) - vfov) * 1e-3)
    return verdict("chan", TOL_PLAIN, worst, "position, ZXY rotation and vfov, cg convention")
