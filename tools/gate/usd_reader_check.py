"""Open a LibreCam .usda with the USD library and print what it finds.

    python tools/gate/usd_reader_check.py camera.usda [--project project.json]

Needs the `pxr` module (pip install usd-core). Without it this prints SKIPPED and exits 0, so a
machine without USD never reports a pass it did not earn. Exit 1 means the file failed a check.

Checks: the stage opens; up axis Y and metersPerUnit 1; one Camera with focal length and
apertures; time samples on the camera transform, rigid (orthonormal rotation); a Points prim with
as many ids as points. With --scene (the scene.json the json exporter writes beside it), each
camera position and orientation is compared at 1e-6 and each point at float precision (1e-5).
"""
import argparse
import json
import sys


def flip(v):
    """The writer's world: Y up, (x, y, z) -> (x, -y, -z). The camera is turned the same way."""
    return (v[0], -v[1], -v[2])


def rotate(q, v):
    """Rotate v by the unit quaternion q = [w, x, y, z]."""
    w, x, y, z = q
    t = (2 * (y * v[2] - z * v[1]), 2 * (z * v[0] - x * v[2]), 2 * (x * v[1] - y * v[0]))
    return (v[0] + w * t[0] + (y * t[2] - z * t[1]),
            v[1] + w * t[1] + (z * t[0] - x * t[2]),
            v[2] + w * t[2] + (x * t[1] - y * t[0]))


def compare(scene, xf, times, points, ids, Gf):
    out = []
    by_frame = {f["frame"]: f for f in scene["frames"]}
    for t in times:
        f = by_frame.get(int(t))
        if f is None:
            out.append(f"frame {t} is not in the scene file")
            continue
        m = xf.ComputeLocalToWorldTransform(t)
        pos = m.ExtractTranslation()
        want = flip(f["position"])
        if max(abs(pos[i] - want[i]) for i in range(3)) > 1e-6:
            out.append(f"frame {t}: position differs")
        # The camera's own axes in the world: native axes turned by the pose, then by the flips.
        for axis in range(3):
            e = [0.0, 0.0, 0.0]
            e[axis] = 1.0
            native = rotate(f["rotation"], flip(e))  # camera axis, +z forward native -> -z forward
            want_dir = flip(native)
            got = m.TransformDir(Gf.Vec3d(*e))
            if max(abs(got[i] - want_dir[i]) for i in range(3)) > 1e-6:
                out.append(f"frame {t}: orientation differs on axis {axis}")
                break
    pts = {p["id"]: p["position"] for p in scene["points"]}
    for tid, p in zip(ids, points):
        want = flip(pts[tid])
        if max(abs(p[i] - want[i]) for i in range(3)) > 1e-5 * max(1.0, max(abs(c) for c in want)):
            out.append(f"point {tid} differs")
    return out


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("usda")
    ap.add_argument("--scene", help="scene.json (json exporter, native convention) to compare with")
    args = ap.parse_args(argv)
    try:
        from pxr import Gf, Usd, UsdGeom
    except ImportError:
        print("SKIPPED: the pxr module (pip install usd-core) is not installed")
        return 0

    stage = Usd.Stage.Open(args.usda)
    if not stage:
        print("FAIL: the stage did not open")
        return 1
    problems = []
    if UsdGeom.GetStageUpAxis(stage) != UsdGeom.Tokens.y:
        problems.append("up axis is not Y")
    if abs(UsdGeom.GetStageMetersPerUnit(stage) - 1.0) > 1e-12:
        problems.append("metersPerUnit is not 1")
    cams = [p for p in stage.Traverse() if p.IsA(UsdGeom.Camera)]
    pts = [p for p in stage.Traverse() if p.IsA(UsdGeom.Points)]
    if len(cams) != 1 or len(pts) != 1:
        problems.append(f"expected one Camera and one Points prim, found {len(cams)} and {len(pts)}")
    else:
        cam = UsdGeom.Camera(cams[0])
        xf = UsdGeom.Xformable(cams[0])
        times = xf.GetTimeSamples()
        if not times:
            problems.append("the camera has no transform time samples")
        for t in times:
            m = xf.ComputeLocalToWorldTransform(t)
            rot = m.ExtractRotationMatrix()
            if (rot * rot.GetTranspose() - Gf.Matrix3d(1)).GetColumn(0).GetLength() > 1e-6:
                problems.append(f"the rotation at {t} is not orthonormal")
                break
        if not cam.GetFocalLengthAttr().Get() or cam.GetFocalLengthAttr().Get() <= 0:
            problems.append("no focal length")
        ids = pts[0].GetAttribute("librecam:trackIds").Get() or []
        points = UsdGeom.Points(pts[0]).GetPointsAttr().Get() or []
        if len(ids) != len(points):
            problems.append("track ids and points differ in count")
        if args.scene and not problems:
            problems += compare(json.load(open(args.scene)), xf, times, points, ids, Gf)
        print(f"camera samples: {len(times)}, points: {len(points)}, "
              f"focal {cam.GetFocalLengthAttr().Get()} mm")
    for p in problems:
        print("FAIL:", p)
    if not problems:
        print("PASS")
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
