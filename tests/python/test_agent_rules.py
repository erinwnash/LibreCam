"""The headless agent's rules: reading camera sheets without guessing, spotting drifting tracks, judging a solve."""

import sys
from pathlib import Path

import pytest

np = pytest.importorskip("numpy")

LIVE = Path(__file__).resolve().parents[2] / "tools" / "live"
sys.path.insert(0, str(LIVE))
import librecam_agent as agent  # noqa: E402


def test_markdown_plain_and_table_sheets_read_the_same():
    markdown = "## Camera\n- **Sensor width mm**: 36 mm\n- focal_length_mm: 35mm\n- export: USD, nuke\n- shot: sh010"
    table = "| field | value |\n|---|---|\n| sensor width | 36 |\n| focal length | 35 |\n| exports | usd; nuke |\n| shot name | sh010 |"
    for text in (markdown, table):
        parsed = agent.parse_camera_sheet(text)
        values = parsed["values"]
        assert values == {"sensor_width_mm": 36.0, "focal_length_mm": 35.0, "export": ["usd", "nuke"], "shot": "sh010"}
        assert not parsed["problems"] and not agent.camera_questions(values)
        assert agent.focal_pixels(values, 1920) == pytest.approx(35 * 1920 / 36)


def test_what_is_missing_or_unreadable_is_asked_not_guessed():
    parsed = agent.parse_camera_sheet("focal length: about thirty\nsensor: super35\nlens: unknown\niris: 2.8")
    assert "focal_length_mm" not in parsed["values"] and "sensor_width_mm" not in parsed["values"]
    assert len(parsed["problems"]) == 2 and parsed["unknown_keys"] == ["iris"]
    questions = agent.camera_questions(parsed["values"])
    assert any("focal length" in q for q in questions) and any("sensor" in q for q in questions)
    assert agent.focal_pixels(parsed["values"], 1920) is None
    assert agent.parse_camera_sheet("focal: zoom 24-70mm")["values"]["zoom_mm"] == [24.0, 70.0]


def test_the_templates_are_empty_sheets():
    for name in ("camera_sheet.md", "camera_sheet.txt"):
        parsed = agent.parse_camera_sheet((LIVE / "templates" / name).read_text(encoding="utf-8"))
        assert parsed["values"] == {"lens_squeeze": 1.0} and not parsed["problems"] and not parsed["unknown_keys"]


def test_a_track_that_slides_off_is_found():
    tracks = {i: {f: (100.0 * (i % 5) + 3.0 * f, 80.0 * (i // 5) + 1.0 * f) for f in range(10)} for i in range(20)}
    for f in range(6, 10):
        u, v = tracks[7][f]
        tracks[7][f] = (u + 12.0 * (f - 5), v)
    found = agent.drifting_tracks(tracks)
    assert [d["id"] for d in found] == [7] and found[0]["first_off_frame"] == 6


def test_a_solve_passes_only_under_a_pixel_with_every_frame_and_a_trusted_focal_length():
    health = {"rms_px": 0.4, "frames": 50, "registered_frames": 50, "points": 60}
    assert agent.judge_solve(health, [], None, True)["verdict"] == "pass"
    assert agent.judge_solve({**health, "rms_px": 1.0}, [], None, True)["verdict"] == "fail"
    assert agent.judge_solve({**health, "registered_frames": 49}, [], None, True)["verdict"] == "fail"
    unmeasured = agent.judge_solve(health, [], {"measured": False}, False)
    assert unmeasured["verdict"] == "fail" and unmeasured["questions"]
    assert agent.judge_solve({}, [], None, True)["verdict"] == "fail"


def test_observations_with_an_uncertainty_are_read():
    project = {"tracks": [{"id": 3, "obs": [[1, 10.0, 20.0], [2, 11.0, 20.0, 0.4]]}, {"id": 4, "weight": 0, "obs": []}]}
    assert agent.project_tracks(project) == {3: {1: (10.0, 20.0), 2: (11.0, 20.0)}}
