"""Drive the whole job from Python: open a plate, track, solve, edit, export (Session bindings).

The Session is the object the window drives, so this is the parity check for "everything the GUI
does is scriptable": no window is involved.
"""
import glob
import subprocess
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[2]


def find_module_dir():
    for pattern in ("build/*/src/python/Release/librecam*.pyd", "build/*/src/python/librecam*.so",
                    "build/*/src/python/librecam*.pyd"):
        hits = glob.glob(str(REPO / pattern))
        if hits:
            return str(Path(hits[0]).parent)
    return None


MODULE_DIR = find_module_dir()
pytestmark = pytest.mark.skipif(MODULE_DIR is None, reason="Python module not built (SKIPPED, not passed)")

if MODULE_DIR:
    sys.path.insert(0, MODULE_DIR)
    import librecam  # noqa: E402

pytestmark = [pytestmark, pytest.mark.skipif(
    MODULE_DIR is not None and not hasattr(librecam, "Session"),
    reason="module built without the GUI session library (SKIPPED, not passed)")]


@pytest.fixture(scope="module")
def plate(tmp_path_factory):
    out = tmp_path_factory.mktemp("plate")
    subprocess.run([sys.executable, str(REPO / "tools" / "synth" / "render_plate.py"), str(out),
                    "--frames", "16", "--k1", "-0.05"], check=True)
    return out


def test_open_track_solve_export(plate, tmp_path):
    s = librecam.Session()
    first = sorted(Path(plate).glob("*.png"))[0]
    s.open(str(first))
    assert s.last_frame > s.first_frame
    summary = s.track(target_points=40)
    assert summary["tracks"] > 10
    report = s.solve()
    assert report["registered_frames"] == report["frames"]
    assert report["rms_px"] < 1.5
    scene = s.scene()
    assert scene["camera_centres"].shape[1] == 3
    assert len(scene["frames"]) == scene["camera_centres"].shape[0]
    written = s.export("json", str(tmp_path))
    assert written and all(Path(p).exists() for p in written)
    s.save(str(tmp_path / "shot.librecam.json"))
    again = librecam.Session()
    again.load(str(tmp_path / "shot.librecam.json"))
    assert len(again.tracks()) == len(s.tracks())


def test_track_edits_undo_redo(plate):
    s = librecam.Session()
    s.open(str(sorted(Path(plate).glob("*.png"))[0]))
    a = s.add_tracker(s.first_frame, 40.0, 30.0)
    b = s.add_tracker(s.first_frame, 80.0, 60.0)
    before = len(s.tracks())
    s.swap_tracks(a, b)
    assert s.undo()
    assert s.redo()
    s.remove_tracker(a)
    assert len(s.tracks()) == before - 1
    assert s.undo()
    assert len(s.tracks()) == before


def test_errors_are_exceptions():
    s = librecam.Session()
    with pytest.raises(RuntimeError):
        s.solve()
    with pytest.raises(RuntimeError):
        s.open("no/such/plate.png")


def test_key_boxes(plate):
    s = librecam.Session()
    s.open(str(sorted(Path(plate).glob("*.png"))[0]))
    a = s.add_tracker(s.first_frame, 40.0, 30.0)
    s.set_key_boxes(a, s.first_frame, 6, 6, 20, 20)
    s.copy_boxes_to_all_keys(a, s.first_frame)
    assert s.undo()
    with pytest.raises(RuntimeError):
        s.set_key_boxes(a, s.first_frame + 3, 6, 6, 20, 20)  # not a key
    with pytest.raises(RuntimeError):
        s.set_key_boxes(a, s.first_frame, 6, 6, 4, 4)  # search must be larger than the pattern


def test_proxies_and_up(plate, tmp_path):
    s = librecam.Session()
    s.open(str(sorted(Path(plate).glob("*.png"))[0]))
    s.track(target_points=40)
    s.solve()
    # A fresh solve is turned so the cameras' up is +Z.
    assert s.up()[2] > 0.99
    name = s.add_proxy("cone", size=(1.0, 3.0, 1.0))
    box = s.add_proxy("box", size=(1.0, 2.0, 1.0))
    assert {p["name"] for p in s.proxies()} == {name, box}
    cone = next(p for p in s.proxies() if p["name"] == name)
    assert abs(cone["position"][2] - 1.5) < 1e-9  # standing on the origin, centred half its height up
    s.scale_proxy(name, 2.0)
    s.flip_up()
    assert s.up()[2] < -0.99
    cone = next(p for p in s.proxies() if p["name"] == name)
    assert abs(cone["position"][2] + 3.0) < 1e-9  # turned over about its base
    s.flip_up()
    s.rotate_world((0.0, 0.0, 90.0))
    assert s.up()[2] > 0.99
    s.remove_proxy(box)
    assert len(s.proxies()) == 1
    with pytest.raises(Exception):
        s.add_proxy("teapot")
