"""Tests for the S05 gate script (chunk 05O)."""
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).parent
sys.path.insert(0, str(HERE))
import run_s05_gate as gate  # noqa: E402


def test_scene_projection_inverts_the_surface_mapping():
    scene = gate.Scene(gate.SYNTHETIC[0])
    for frame in (0, 5):
        point = scene.on_surface(frame, 120.0, 90.0)
        u, v = scene.project(frame, *point)
        assert abs(u - 120.0) < 1e-9 and abs(v - 90.0) < 1e-9
    # The camera moves, so a surface point lands elsewhere in a later frame.
    point = scene.on_surface(0, 100.0, 80.0)
    u, v = scene.project(3, *point)
    assert abs(u - 100.0) > 1.0


def test_track_errors_are_zero_for_perfect_tracks():
    scene = gate.Scene(gate.SYNTHETIC[0])
    point = scene.on_surface(0, 100.0, 80.0)
    obs = [[f + 1, *scene.project(f, *point)] for f in range(4)]
    assert gate.track_errors(scene, {"tracks": [{"id": 1, "obs": obs}]})[0] < 1e-9


def test_png_writer_makes_a_valid_16_bit_file(tmp_path):
    path = tmp_path / "a.png"
    gate.write_png16(path, np.full((4, 5), 0.5))
    data = path.read_bytes()
    assert data[:8] == b"\x89PNG\r\n\x1a\n" and b"IHDR" in data and data.endswith(b"IEND\xaeB`\x82")


def test_absent_real_plates_are_reported_as_skipped(tmp_path, capsys):
    assert gate.real_plates(tmp_path) == []
    assert gate.real_plates(tmp_path / "nowhere") == []


def test_real_plates_are_found_by_their_metadata(tmp_path):
    (tmp_path / "a").mkdir()
    (tmp_path / "a" / "plate.json").write_text(json.dumps({"images": "frames"}))
    assert [p.parent.name for p in gate.real_plates(tmp_path)] == ["a"]


def test_missing_cli_is_a_setup_error(tmp_path, capsys):
    assert gate.main(["--cli", str(tmp_path / "nope")]) == 2
