"""usd_reader_check: skips without the USD library, and says FAIL for a scene that disagrees."""
import json
import subprocess
import sys
from pathlib import Path

import pytest

CHECK = Path(__file__).resolve().parent / "usd_reader_check.py"
pxr = pytest.importorskip("pxr", reason="usd-core is not installed (SKIPPED)")

USDA = """#usda 1.0
(
    upAxis = "Y"
    metersPerUnit = 1
    startTimeCode = 1
    endTimeCode = 1
)
def Xform "LibreCam"
{
    def Camera "camera"
    {
        float focalLength = 24
        float horizontalAperture = 36
        float verticalAperture = 20
        matrix4d xformOp:transform.timeSamples = {
            1: ((1, 0, 0, 0), (0, 1, 0, 0), (0, 0, 1, 0), (1, -2, -3, 1)),
        }
        uniform token[] xformOpOrder = ["xformOp:transform"]
    }
    def Points "points"
    {
        point3f[] points = [(1, -2, -3)]
        custom int[] librecam:trackIds = [4]
    }
}
"""


def run(tmp_path, scene):
    (tmp_path / "a.usda").write_text(USDA)
    (tmp_path / "scene.json").write_text(json.dumps(scene))
    return subprocess.run([sys.executable, str(CHECK), str(tmp_path / "a.usda"), "--scene",
                           str(tmp_path / "scene.json")], capture_output=True, text=True)


def scene(position=(1.0, 2.0, 3.0), point=(1.0, 2.0, 3.0)):
    # native: camera looks down +z, y down; the file's world is Y up and the camera looks down -z,
    # so an identity native orientation is an identity matrix in the file after both flips.
    return {"frames": [{"frame": 1, "position": list(position), "rotation": [1.0, 0.0, 0.0, 0.0]}],
            "points": [{"id": 4, "position": list(point)}]}


def test_a_matching_scene_passes(tmp_path):
    proc = run(tmp_path, scene())
    assert proc.returncode == 0 and "PASS" in proc.stdout, proc.stdout + proc.stderr


def test_a_moved_camera_fails(tmp_path):
    proc = run(tmp_path, scene(position=(1.0, 2.0, 3.5)))
    assert proc.returncode == 1 and "position differs" in proc.stdout


def test_a_moved_point_fails(tmp_path):
    proc = run(tmp_path, scene(point=(1.0, 2.5, 3.0)))
    assert proc.returncode == 1 and "point 4 differs" in proc.stdout
