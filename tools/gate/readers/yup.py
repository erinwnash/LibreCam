"""USD and Nuke: the Y-up writers. USD through the real library (`pxr`); Nuke by parsing the script."""
from __future__ import annotations

import re
from pathlib import Path

from .common import (Check, camera_in_y_up, from_euler, matmul, max_abs_diff, quat_to_matrix, skipped,
                     transpose, verdict, world_to_y_up)

TOL_MATRIX = 1e-9
TOL_POINT = 1e-5  # USD and Alembic store points in single precision


def _expected(truth):
    out = {}
    for f in truth["frames"]:
        r = quat_to_matrix(f["quaternion_wxyz"])
        out[f["frame"]] = (world_to_y_up(f["position"]), camera_in_y_up(r))
    return out


def check_usd(folder: Path, truth) -> Check:
    path = folder / "usd" / "camera.usda"
    try:
        from pxr import Gf, Usd, UsdGeom  # noqa: F401
    except ImportError:
        return skipped("usd", "the pxr module (pip install usd-core) is not installed")
    if not path.is_file():
        return skipped("usd", "camera.usda was not written")
    stage = Usd.Stage.Open(str(path))
    if not stage:
        return Check("usd", "FAIL", TOL_MATRIX, float("inf"), "the stage did not open")
    cams = [p for p in stage.Traverse() if p.IsA(UsdGeom.Camera)]
    pts = [p for p in stage.Traverse() if p.IsA(UsdGeom.Points)]
    if len(cams) != 1 or len(pts) != 1:
        return Check("usd", "FAIL", TOL_MATRIX, float("inf"), "expected one Camera and one Points prim")
    xf = UsdGeom.Xformable(cams[0])
    want = _expected(truth)
    worst = 0.0
    times = xf.GetTimeSamples()
    if len(times) != len(want):
        return Check("usd", "FAIL", TOL_MATRIX, float("inf"), "frame count differs")
    for t in times:
        pos, rot = want[int(t)]
        m = xf.ComputeLocalToWorldTransform(t)
        got_pos = list(m.ExtractTranslation())
        got_rot = [[m.TransformDir(Gf.Vec3d(*e))[i] for e in ((1, 0, 0), (0, 1, 0), (0, 0, 1))] for i in range(3)]
        worst = max(worst, max_abs_diff(got_pos, pos), max_abs_diff(got_rot, rot))
    ids = list(pts[0].GetAttribute("librecam:trackIds").Get())
    points = list(UsdGeom.Points(pts[0]).GetPointsAttr().Get())
    by_id = {p["id"]: p["position"] for p in truth["points"]}
    point_worst = max(max_abs_diff(list(p), world_to_y_up(by_id[i])) for i, p in zip(ids, points))
    if worst > TOL_MATRIX:
        return verdict("usd", TOL_MATRIX, worst, "camera path through the USD library")
    return verdict("usd", TOL_POINT, max(worst, point_worst),
                   "camera path (1e-9) and points (single precision) through the USD library")


def _curves(text: str, knob: str):
    m = re.search(r"\n " + knob + r" \{\{curve([^}]*)\}\s*\{curve([^}]*)\}\s*\{curve([^}]*)\}\}", text)
    if not m:
        raise ValueError(f"no {knob} curves")
    axes = []
    for body in m.groups():
        values, frame = {}, 0
        for tok in body.split():
            if tok.startswith("x"):
                frame = int(tok[1:])
            else:
                values[frame] = float(tok)
                frame += 1
        axes.append(values)
    return axes


def check_nuke(folder: Path, truth) -> Check:
    path = folder / "nuke" / "scene.nk"
    if not path.is_file():
        return skipped("nuke", "scene.nk was not written")
    text = path.read_text(encoding="utf-8")
    try:
        t_curves = _curves(text, "translate")
        r_curves = _curves(text, "rotate")
    except ValueError as e:
        return Check("nuke", "FAIL", TOL_MATRIX, float("inf"), str(e))
    want = _expected(truth)
    worst = 0.0
    if set(t_curves[0]) != set(want):
        return Check("nuke", "FAIL", TOL_MATRIX, float("inf"), "frames differ from the solve")
    for frame, (pos, rot) in want.items():
        got_pos = [t_curves[a][frame] for a in range(3)]
        got_rot = from_euler("ZXY", [r_curves[a][frame] for a in range(3)])
        worst = max(worst, max_abs_diff(got_pos, pos), max_abs_diff(got_rot, rot))
    return verdict("nuke", TOL_MATRIX, worst,
                   "our numbers read back by an independent parser; Nuke syntax itself is UNVERIFIED")
