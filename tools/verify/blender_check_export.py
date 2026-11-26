"""Check a LibreCam Blender export inside Blender, with Blender's own camera code.

After running the exported import script (import_camera_blender.py, or <name>_blender.py), run this file in the same
Blender session, with the check file the export wrote in the .data folder beside it (.data/<name>_blender_check.json):

    blender --background --python <name>_blender.py --python blender_check_export.py -- .data/<name>_blender_check.json

or from the Scripting tab: set CHECK_FILE below to the check file's path and run it.

It projects every listed point through the scene camera on every listed frame with
bpy_extras.object_utils.world_to_camera_view (Blender's projection: lens, sensor fit, shift, resolution) and compares
with where LibreCam's solve puts the point. It prints the worst difference in pixels and writes the result beside the
check file (<check>_result.json). Under 0.5 px everywhere: the export matches the solve in this Blender.
"""

import json
import math
import os
import sys

import bpy
from bpy_extras.object_utils import world_to_camera_view
from mathutils import Vector

CHECK_FILE = ""  # set this when running from the Scripting tab
PASS_PX = 0.5


def check_path():
    if "--" in sys.argv:
        rest = sys.argv[sys.argv.index("--") + 1:]
        if rest:
            return rest[0]
    if CHECK_FILE:
        return CHECK_FILE
    raise SystemExit("Give the check file: after '--' on the command line, or in CHECK_FILE.")


def main():
    path = check_path()
    with open(path, encoding="utf-8") as f:
        check = json.load(f)
    scene = bpy.context.scene
    camera = scene.camera
    if camera is None:
        raise SystemExit("The scene has no camera: run the LibreCam import script first.")
    width, height = check["width"], check["height"]
    worst = (0.0, None, None)
    total = 0
    rows_out = []
    for frame in check["frames"]:
        f = frame["frame"]
        scene.frame_set(f)
        for track_id, x, y, z, want_x, want_y in frame["points"]:
            ndc = world_to_camera_view(scene, camera, Vector((x, y, z)))
            got_x = ndc.x * width
            got_y = (1.0 - ndc.y) * height  # Blender counts y up from the bottom edge
            err = math.hypot(got_x - want_x, got_y - want_y)
            rows_out.append([f, track_id, got_x, got_y, want_x, want_y, err])
            total += 1
            if err > worst[0]:
                worst = (err, f, track_id)
    verdict = "PASS" if worst[0] < PASS_PX else "FAIL"
    result = {
        "format": "librecam.export_check_result",
        "package": "Blender " + bpy.app.version_string,
        "method": "bpy_extras.object_utils.world_to_camera_view",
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
    print("%s: worst %.3f px (frame %s, track %s) over %d points. Written to %s" % (
        verdict, worst[0], worst[1], worst[2], total, out))


main()
