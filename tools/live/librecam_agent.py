"""What an assistant needs to track a shot well with no window: reading a camera sheet, judging each step, finding
tracks that drift, and showing the plate with its tracks. Used by librecam_mcp.py --headless.

The judging is here, in plain rules, so that "pass" means the same thing whoever is asking.
"""

from __future__ import annotations

import json
import math
import re
import struct
import zlib
from pathlib import Path
from typing import Any

PASS_RMS_PX = 1.0          # the owner's bar for a good solve
BAD_TRACK_RMS_PX = 2.0     # a track this far off after a solve is suspect
MIN_TRACKS_PER_FRAME = 12
FEW_TRACKS_PER_FRAME = 8

# ---- camera sheets -------------------------------------------------------------------------------------------------

_ALIASES = {
    "shot": "shot", "shot_name": "shot", "name": "shot",
    "fps": "fps", "frame_rate": "fps",
    "first_frame": "first_frame", "start_frame": "first_frame", "in": "first_frame",
    "last_frame": "last_frame", "end_frame": "last_frame", "out": "last_frame",
    "camera": "camera", "camera_body": "camera",
    "sensor_width_mm": "sensor_width_mm", "sensor_width": "sensor_width_mm", "filmback_width": "sensor_width_mm",
    "sensor_height_mm": "sensor_height_mm", "sensor_height": "sensor_height_mm", "filmback_height": "sensor_height_mm",
    "sensor": "sensor", "sensor_size": "sensor", "filmback": "sensor",
    "lens": "lens",
    "focal_length_mm": "focal_length_mm", "focal_length": "focal_length_mm", "focal": "focal_length_mm",
    "lens_squeeze": "lens_squeeze", "squeeze": "lens_squeeze", "anamorphic": "lens_squeeze",
    "export": "export", "exports": "export", "deliver": "export",
    "export_folder": "export_folder", "output": "export_folder",
    "notes": "notes",
}
_NUMBERS = {"fps", "first_frame", "last_frame", "sensor_width_mm", "sensor_height_mm", "lens_squeeze"}
_UNKNOWN = {"", "unknown", "n/a", "na", "none", "?", "tbc", "tbd", "-"}


def _number(text: str) -> float | None:
    match = re.fullmatch(r"\s*([0-9]+(?:\.[0-9]+)?)\s*(?:mm|fps|x)?\s*", text, re.IGNORECASE)
    return float(match.group(1)) if match else None


def parse_camera_sheet(text: str) -> dict:
    """{"values": {...}, "unknown_keys": [...], "problems": [...]} from Markdown or plain "key: value" text.

    Accepts "key: value", "key = value", list items, bold keys and two-column Markdown tables. A value that cannot be
    read is a problem to ask about, never a guess.
    """
    values: dict[str, Any] = {}
    unknown: list[str] = []
    problems: list[str] = []
    text = re.sub(r"<!--.*?-->", "", text, flags=re.DOTALL)
    for raw in text.splitlines():
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        if line.startswith("|"):
            cells = [c.strip() for c in line.strip("|").split("|")]
            if len(cells) < 2 or set(cells[0]) <= set("-: "):
                continue
            key, value = cells[0], cells[1]
        else:
            match = re.match(r"^(?:[-*+]\s+)?([^:=]{1,40})[:=](.*)$", line)
            if not match:
                continue
            key, value = match.group(1), match.group(2)
        key = re.sub(r"[*_`]+$|^[*_`]+", "", key.strip()).strip().lower()
        key = re.sub(r"[^a-z0-9]+", "_", key).strip("_")
        value = value.strip().strip("*`").strip()
        if key in ("field", "key", "setting"):
            continue  # a table's header row
        name = _ALIASES.get(key)
        if name is None:
            if value:
                unknown.append(key)
            continue
        if value.lower() in _UNKNOWN:
            continue
        if name == "sensor":
            size = re.match(r"\s*([0-9.]+)\s*(?:mm)?\s*[x×]\s*([0-9.]+)", value)
            if size:
                values["sensor_width_mm"], values["sensor_height_mm"] = float(size.group(1)), float(size.group(2))
            else:
                problems.append(f"sensor size {value!r} is not width x height in mm")
        elif name == "focal_length_mm":
            zoom = re.match(r"\s*(?:zoom\s*)?([0-9.]+)\s*(?:mm)?\s*(?:-|to)\s*([0-9.]+)", value, re.IGNORECASE)
            if zoom:
                values["zoom_mm"] = [float(zoom.group(1)), float(zoom.group(2))]
            elif _number(value) is not None:
                values[name] = _number(value)
            else:
                problems.append(f"focal length {value!r} is not a number in mm, a zoom range or unknown")
        elif name == "export":
            values[name] = [v.strip().lower() for v in re.split(r"[,;]", value) if v.strip()]
        elif name in _NUMBERS:
            number = _number(value)
            if number is None or (number <= 0 and name not in ("first_frame", "last_frame")):
                problems.append(f"{name} {value!r} is not a positive number")
            else:
                values[name] = int(number) if name in ("first_frame", "last_frame") else number
        else:
            values[name] = value
    return {"values": values, "unknown_keys": unknown, "problems": problems}


def focal_pixels(values: dict, image_width: int) -> float | None:
    """The focal length in plate pixels, when the sheet gives both the lens and the sensor width."""
    focal = values.get("focal_length_mm")
    sensor = values.get("sensor_width_mm")
    if not focal or not sensor or image_width <= 0:
        return None
    return focal * image_width / (sensor * values.get("lens_squeeze", 1.0))


def camera_questions(values: dict) -> list[str]:
    """What a tracker would ask the person before solving."""
    questions = []
    if "zoom_mm" in values:
        questions.append("The lens is a zoom. Does the focal length change during the shot, and if not, what was it?")
    elif "focal_length_mm" not in values:
        questions.append("What focal length was the lens at (mm)?")
    if "sensor_width_mm" not in values:
        questions.append("What is the sensor (or active image area) width in mm, or the camera body and recording "
                         "format?")
    if "export" not in values:
        questions.append("Which formats should be exported, and to what folder?")
    return questions


# ---- tracks ---------------------------------------------------------------------------------------------------------

def project_tracks(project: dict) -> dict[int, dict[int, tuple[float, float]]]:
    """track id -> frame -> pixel, for the tracks in use."""
    out = {}
    for track in project.get("tracks", []):
        if track.get("weight", 1.0) > 0:
            # An observation is [frame, u, v], with the tracker's uncertainty as a fourth number when it has one.
            out[track["id"]] = {int(o[0]): (o[1], o[2]) for o in track["obs"]}
    return out


def drifting_tracks(tracks: dict[int, dict[int, tuple[float, float]]], limit_px: float = 3.0) -> list[dict]:
    """Tracks that do not move like the picture around them: sliding off their feature, or on something that moves.

    Between neighbouring frames each track's step is compared with the median step of its eight nearest tracks. Needs
    no solve. A track near a depth edge can show here without being wrong, so look before discarding.
    """
    import numpy as np

    steps: dict[int, list[tuple[float, int]]] = {}
    frames = sorted({f for t in tracks.values() for f in t})
    for a, b in zip(frames, frames[1:]):
        ids = [i for i, t in tracks.items() if a in t and b in t]
        if len(ids) < 6:
            continue
        start = np.array([tracks[i][a] for i in ids])
        move = np.array([tracks[i][b] for i in ids]) - start
        distance = np.linalg.norm(start[:, None] - start[None], axis=-1)
        for n, track in enumerate(ids):
            near = np.argsort(distance[n])[1:9]
            steps.setdefault(track, []).append((float(np.linalg.norm(move[n] - np.median(move[near], axis=0))), b))
    if not steps:
        return []
    typical = float(np.median([s for values in steps.values() for s, _ in values]))
    limit = max(limit_px, 5.0 * typical)
    out = []
    for track, values in steps.items():
        over = [(s, f) for s, f in values if s > limit]
        if over:
            worst, frame = max(over)
            out.append({"id": track, "frames_off": len(over), "worst_px": round(worst, 1), "worst_frame": frame,
                        "first_off_frame": min(f for _, f in over)})
    return sorted(out, key=lambda d: (-d["frames_off"], -d["worst_px"]))


def coverage(tracks: dict[int, dict[int, tuple[float, float]]], first: int, last: int, width: int,
             height: int) -> dict:
    """Tracks per frame and how much of the picture they cover (cells of a 4 x 3 grid)."""
    counts, cells = {}, {}
    for frame in range(first, last + 1):
        here = [t[frame] for t in tracks.values() if frame in t]
        counts[frame] = len(here)
        cells[frame] = len({(min(3, int(4 * u / max(1, width))), min(2, int(3 * v / max(1, height))))
                            for u, v in here})
    ordered = sorted(cells.values())
    return {"tracks_per_frame_min": min(counts.values(), default=0),
            "thin_frames": [f for f, n in counts.items() if n < MIN_TRACKS_PER_FRAME][:20],
            "starved_frames": [f for f, n in counts.items() if n < FEW_TRACKS_PER_FRAME][:20],
            "grid_cells_covered_typical": ordered[len(ordered) // 2] if ordered else 0, "grid_cells": 12}


def judge_tracking(project: dict, first: int, last: int) -> dict:
    camera = project.get("camera", {})
    tracks = project_tracks(project)
    cover = coverage(tracks, first, last, camera.get("image_width", 0), camera.get("image_height", 0))
    drift = drifting_tracks(tracks)
    reasons, actions = [], []
    verdict = "pass"
    if cover["starved_frames"]:
        verdict = "fail"
        reasons.append(f"frames with fewer than {FEW_TRACKS_PER_FRAME} tracks: {cover['starved_frames']}")
        actions.append("add manual tracks on those frames (view_frame to pick corners, add_track), or track again "
                       "with more target_points")
    elif cover["thin_frames"]:
        verdict = "check"
        reasons.append(f"frames with fewer than {MIN_TRACKS_PER_FRAME} tracks: {cover['thin_frames']}")
        actions.append("add manual tracks where the picture is bare")
    if cover["grid_cells_covered_typical"] < 6:
        verdict = "fail" if verdict == "fail" else "check"
        reasons.append(f"tracks cover only {cover['grid_cells_covered_typical']} of 12 parts of the picture")
        actions.append("add manual tracks in the empty areas, near and far")
    if drift:
        verdict = "fail" if verdict == "fail" else "check"
        reasons.append(f"{len(drift)} tracks move unlike their surroundings")
        actions.append("view_frame at their first_off_frame; trim_track or disable_tracks those that slide or sit on "
                       "moving things")
    return {"verdict": verdict, "reasons": reasons, "next_actions": actions, "tracks": len(tracks), "coverage": cover,
            "drifting": drift[:30]}


def judge_solve(health: dict, track_rows: list[dict], focal: dict | None, focal_given: bool) -> dict:
    """The verdict on a solve. "pass" only when every frame is solved, the error is under a pixel and the focal length
    was either given or is measured by the shot."""
    if not health:
        return {"verdict": "fail", "reasons": ["there is no solve"], "next_actions": ["run solve"], "questions": []}
    reasons, actions, questions = [], [], []
    verdict = "pass"
    rms = health.get("rms_px", math.inf)
    if not rms < PASS_RMS_PX:
        verdict = "fail"
        reasons.append(f"error {rms:.2f} px is not under {PASS_RMS_PX} px")
        actions.append("disable_tracks the worst tracks and solve again")
    if health.get("registered_frames", 0) < health.get("frames", 0):
        verdict = "fail"
        reasons.append(f"only {health.get('registered_frames')} of {health.get('frames')} frames are solved")
        actions.append("add manual tracks that span the unsolved frames, then solve again")
    if health.get("points", 0) < 20:
        verdict = "fail"
        reasons.append(f"only {health.get('points')} solved points")
        actions.append("track more points")
    worst = sorted((t for t in track_rows if t.get("solved") and t.get("weight", 1.0) > 0
                    and (t.get("bad") or (t.get("rms_px") or 0) > BAD_TRACK_RMS_PX)),
                   key=lambda t: -(t.get("rms_px") or 0))
    if worst:
        actions.append(f"look at and discard the poor tracks: {[t['id'] for t in worst[:20]]}")
    if not focal_given and focal is not None and not focal.get("measured", True):
        verdict = "fail"
        reasons.append("this shot does not measure its focal length, and none was given")
        questions.append("The shot cannot determine the focal length. What was the lens (mm) and the sensor width "
                         "(mm)?")
    elif not focal_given:
        reasons.append("the focal length was estimated from the shot, not given")
    return {"verdict": verdict, "reasons": reasons, "next_actions": actions, "questions": questions,
            "rms_px": None if math.isinf(rms) else round(rms, 3),
            "frames_solved": f"{health.get('registered_frames')}/{health.get('frames')}",
            "poor_tracks": [t["id"] for t in worst[:40]], "notes": health.get("notes", [])}


# ---- pictures -------------------------------------------------------------------------------------------------------

_DIGITS = {"0": "111101101101111", "1": "010110010010111", "2": "111001111100111", "3": "111001111001111",
           "4": "101101111001001", "5": "111100111001111", "6": "111100111101111", "7": "111001001001001",
           "8": "111101111101111", "9": "111101111001111", "-": "000000111000000"}


def _png(rgb) -> bytes:
    def chunk(kind, data):
        return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data))

    rows = b"".join(b"\x00" + row.tobytes() for row in rgb)
    header = struct.pack(">IIBBBBB", rgb.shape[1], rgb.shape[0], 8, 2, 0, 0, 0)
    return b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", header) + chunk(b"IDAT", zlib.compress(rows, 6)) + chunk(b"IEND", b"")


def _text(image, x: int, y: int, text: str, colour, size: int = 2) -> None:
    for n, ch in enumerate(text):
        bits = _DIGITS.get(ch)
        if bits is None:
            continue
        for i, bit in enumerate(bits):
            if bit == "1":
                cx, cy = x + n * 4 * size + (i % 3) * size, y + (i // 3) * size
                if 0 <= cx < image.shape[1] - size and 0 <= cy < image.shape[0] - size:
                    image[cy:cy + size, cx:cx + size] = colour


def view_frame(rgb, marks: dict[int, tuple[float, float]], flagged: set[int], region=None,
               width: int = 1280) -> tuple[bytes, dict]:
    """The frame (or `region` = x, y, w, h of it, enlarged) with its tracks marked and numbered: green, or red when
    flagged. Returns the PNG and the mapping from the picture's pixels to the plate's."""
    import numpy as np

    h, w = rgb.shape[:2]
    x0, y0, rw, rh = (0, 0, w, h) if region is None else (int(region[0]), int(region[1]), int(region[2]),
                                                          int(region[3]))
    x0, y0 = max(0, min(w - 2, x0)), max(0, min(h - 2, y0))
    rw, rh = max(2, min(w - x0, rw)), max(2, min(h - y0, rh))
    crop = rgb[y0:y0 + rh, x0:x0 + rw]
    scale = min(width / rw, 8.0)
    out_w, out_h = max(1, int(rw * scale)), max(1, int(rh * scale))
    ys = np.minimum((np.arange(out_h) / scale).astype(int), rh - 1)
    xs = np.minimum((np.arange(out_w) / scale).astype(int), rw - 1)
    image = crop[ys][:, xs].copy()
    for track, (u, v) in marks.items():
        px, py = int(round((u - x0 + 0.5) * scale)), int(round((v - y0 + 0.5) * scale))
        if not (0 <= px < out_w and 0 <= py < out_h):
            continue
        colour = np.array((255, 60, 60) if track in flagged else (60, 255, 90), np.uint8)
        image[max(0, py - 1):py + 1, max(0, px - 7):px + 8] = colour
        image[max(0, py - 7):py + 8, max(0, px - 1):px + 1] = colour
        _text(image, px + 5, py + 5, str(track), colour)
    return _png(image), {"plate_x": x0, "plate_y": y0, "plate_pixels_per_picture_pixel": 1.0 / scale,
                         "picture_size": [out_w, out_h]}
