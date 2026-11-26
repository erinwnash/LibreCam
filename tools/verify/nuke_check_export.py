"""Check a LibreCam Nuke export inside Nuke, with Nuke's own camera code.

Open the exported script (classic or Nuke 15+), then run this file from the Script Editor (File > Source, or paste it
and run). It reads the export's check file (<name>_nuke_check.json or <name>_nuke15_check.json in the .data folder beside the
script),
projects every listed point through the LibreCam_camera node on every listed frame with Nuke's projection, and
compares with where LibreCam's solve puts the point. It reports the worst difference in pixels and writes the result
beside the check file (<check>_result.json).

Under 0.5 px everywhere: the export matches the solve in this version of Nuke. Send the result file with a bug report
otherwise.

The projection comes from nukescripts.snap3d (Foundry's own code, which reads the camera's world matrix, focal length,
film back and window). If that module cannot project this camera (some cameras of the new 3D system), the camera's
world_matrix knob as Nuke evaluates it is used with the documented projection, and the result says so.
"""

import json
import math
import os

import nuke

try:
    import nukescripts.snap3d as snap3d  # noqa: N813
except ImportError:  # pragma: no cover - depends on the Nuke build
    snap3d = None

PASS_PX = 0.5


def find_check_file(camera):
    script = nuke.root().name()
    folder = os.path.dirname(script) if script and script != "Root" else ""
    wanted = "_nuke15_check.json" if camera.Class() == "Camera4" else "_nuke_check.json"
    # Exports put their .json files in a .data folder; older exports put them beside the script.
    for where in (os.path.join(folder, ".data"), folder) if folder else ():
        if not os.path.isdir(where):
            continue
        names = sorted(n for n in os.listdir(where) if n.endswith("_check.json") or n.startswith("check_nuke"))
        for name in names:
            if name.endswith(wanted) or name == "check_" + wanted[1:-11] + ".json":
                return os.path.join(where, name)
    return nuke.getFilename("LibreCam check file", "*check*.json")


def world_matrix(camera):
    m = camera["world_matrix"].value()
    return [[m[r * 4 + c] for c in range(4)] for r in range(4)]


def project_documented(camera, point, width, height):
    """The camera's own world matrix (Nuke evaluates its rotation order) and the documented pinhole projection."""
    m = world_matrix(camera)
    # Camera space: the inverse of the rigid world matrix (rotation transposed).
    d = [point[i] - m[i][3] for i in range(3)]
    c = [sum(m[r][i] * d[r] for r in range(3)) for i in range(3)]
    depth = -c[2]
    focal = camera["focal"].value()
    half = camera["haperture"].value() / 2.0
    win = camera["win_translate"].value()
    u = focal * c[0] / depth / half - win[0]
    v = focal * c[1] / depth / half * (float(width) / height) - win[1]
    return width / 2.0 * (1.0 + u), height / 2.0 * (1.0 - v)


def project(camera, point, width, height):
    if snap3d is not None:
        try:
            p = snap3d.projectPoint(camera, point)
            return p.x, height - p.y, "nukescripts.snap3d"  # Nuke counts y up from the bottom edge
        except Exception:  # noqa: BLE001 - fall back to the documented projection
            pass
    x, y = project_documented(camera, point, width, height)
    return x, y, "world_matrix + documented projection"


def main():
    camera = nuke.toNode("LibreCam_camera")
    if camera is None:
        nuke.message("No LibreCam_camera node in this script.")
        return
    path = find_check_file(camera)
    if not path:
        return
    with open(path, encoding="utf-8") as f:
        check = json.load(f)
    width, height = check["width"], check["height"]
    fmt = nuke.root().format()
    if fmt.width() != width or fmt.height() != height:
        nuke.message("The project format is %dx%d but the check file is for %dx%d." % (fmt.width(), fmt.height(), width, height))
    worst = (0.0, None, None)
    total = 0
    method = None
    rows_out = []
    for frame in check["frames"]:
        f = frame["frame"]
        nuke.frame(f)
        for track_id, x, y, z, want_x, want_y in frame["points"]:
            got_x, got_y, method = project(camera, (x, y, z), width, height)
            err = math.hypot(got_x - want_x, got_y - want_y)
            rows_out.append([f, track_id, got_x, got_y, want_x, want_y, err])
            total += 1
            if err > worst[0]:
                worst = (err, f, track_id)
    verdict = "PASS" if worst[0] < PASS_PX else "FAIL"
    result = {
        "format": "librecam.export_check_result",
        "package": "Nuke " + nuke.NUKE_VERSION_STRING,
        "camera_class": camera.Class(),
        "method": method,
        "points_checked": total,
        "worst_px": worst[0],
        "worst_frame": worst[1],
        "worst_track": worst[2],
        "verdict": verdict,
        "rows": rows_out,
    }
    out = os.path.splitext(path)[0] + "_result.json"
    with open(out, "w", encoding="utf-8") as f:
        json.dump(result, f, indent=1)
    message = "%s: worst %.3f px (frame %s, track %s) over %d points, by %s.\nWritten to %s" % (
        verdict, worst[0], worst[1], worst[2], total, method, out)
    print(message)
    nuke.message(message)


main()
