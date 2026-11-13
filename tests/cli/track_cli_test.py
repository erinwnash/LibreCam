"""Tests for the `librecam track` and `librecam run` command lines (chunk 05N)."""
import json
import os
import struct
import subprocess
import zlib
from pathlib import Path

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[2]

WIDTH, HEIGHT, FOCAL, FRAMES = 240, 180, 300.0, 12
CX, CY = 0.5 * (WIDTH - 1), 0.5 * (HEIGHT - 1)
SLOPE, DEPTH, TEXELS = 0.3, 6.0, 50.0  # the surface is z = DEPTH + SLOPE * x


def find_cli():
    override = os.environ.get("LIBRECAM_CLI")
    if override:
        return Path(override)
    names = ["librecam.exe", "librecam"]
    for preset in ("windows-release", "linux-release", "windows-debug", "linux-debug"):
        for sub in ("src/cli/Release", "src/cli", "src/cli/Debug"):
            for name in names:
                p = REPO / "build" / preset / sub / name
                if p.is_file():
                    return p
    return None


CLI = find_cli()
pytestmark = pytest.mark.skipif(CLI is None, reason="librecam CLI is not built (SKIPPED, not passed)")


def run(*args):
    return subprocess.run([str(CLI), *map(str, args)], capture_output=True, text=True)


def events(proc):
    return [json.loads(l) for l in proc.stderr.splitlines() if l.startswith("{")]


def centre(frame):
    """Camera centre: a sideways move with a little push in. The camera does not rotate."""
    return np.array([0.05 * frame, 0.01 * frame, 0.02 * frame])


def on_surface(frame, u, v):
    """World point seen at pixel (u, v) of a frame."""
    c = centre(frame)
    dx, dy = (u - CX) / FOCAL, (v - CY) / FOCAL
    s = (DEPTH + SLOPE * c[0] - c[2]) / (1.0 - SLOPE * dx)
    return c[0] + s * dx, c[1] + s * dy, c[2] + s


def project_point(frame, x, y, z):
    c = centre(frame)
    return CX + FOCAL * (x - c[0]) / (z - c[2]), CY + FOCAL * (y - c[1]) / (z - c[2])


def texture(x, y):
    return (0.5 + 0.18 * np.sin(0.41 * x + 0.5) * np.cos(0.37 * y)
            + 0.14 * np.sin(0.29 * x - 0.47 * y + 1.3) + 0.10 * np.cos(0.53 * x + 0.33 * y)
            + 0.06 * np.sin(0.71 * y - 0.2))


def write_png16(path, grey):
    """A 16 bit RGB PNG from a float image in 0..1, with nothing but the standard library."""
    h, w = grey.shape
    samples = np.clip(np.rint(grey * 65535.0), 0, 65535).astype(">u2")
    rows = np.repeat(samples[:, :, None], 3, axis=2).reshape(h, w * 3)
    raw = b"".join(b"\x00" + rows[y].tobytes() for y in range(h))

    def chunk(kind, data):
        body = kind + data
        return struct.pack(">I", len(data)) + body + struct.pack(">I", zlib.crc32(body))

    path.write_bytes(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 16, 2, 0, 0, 0))
                     + chunk(b"IDAT", zlib.compress(raw, 6)) + chunk(b"IEND", b""))


@pytest.fixture(scope="module")
def plate(tmp_path_factory):
    folder = tmp_path_factory.mktemp("plate")
    v, u = np.mgrid[0:HEIGHT, 0:WIDTH].astype(float)
    for f in range(FRAMES):
        x, y, _ = on_surface(f, u, v)
        write_png16(folder / f"shot.{f + 1:04d}.png", texture(TEXELS * x, TEXELS * y))
    return folder


def posed_project(path, shift=0.0):
    rng = np.random.default_rng(0)
    poses = [{"frame": f + 1, "q": [1.0, 0.0, 0.0, 0.0],
              "t": (-centre(f) + rng.normal(0.0, shift, 3)).tolist()} for f in range(FRAMES)]
    path.write_text(json.dumps({
        "schema_version": "1.1",
        "camera": {"image_width": WIDTH, "image_height": HEIGHT, "fx": FOCAL, "fy": FOCAL,
                   "cx": CX, "cy": CY, "source": "known"},
        "poses": poses, "tracks": [], "points": []}))
    return path


def test_track_writes_a_project_with_accurate_tracks_and_progress_lines(plate, tmp_path):
    out = tmp_path / "tracked.json"
    proc = run("track", plate, "-o", out, "--min-length", 6)
    assert proc.returncode == 0, proc.stderr
    names = [e["event"] for e in events(proc)]
    assert names[0] == "start" and names[-1] == "saved"
    assert names.count("read") == FRAMES
    assert names.count("tracking") >= FRAMES
    assert "tracked" in names
    project = json.loads(out.read_text())
    assert project["camera"]["source"] == "estimated"
    assert (project["camera"]["image_width"], project["camera"]["image_height"]) == (WIDTH, HEIGHT)
    assert len(project["trackers"]) == len(project["tracks"]) >= 20
    assert project["provenance"]["track"]["settings"]["min_track_length"] == 6
    errors = []
    for track in project["tracks"]:
        assert len(track["obs"]) >= 6
        f0, u0, v0 = track["obs"][0]
        point = on_surface(f0 - 1, u0, v0)
        errors.append(max(float(np.hypot(u - project_point(f - 1, *point)[0], v - project_point(f - 1, *point)[1]))
                          for f, u, v in track["obs"][1:]))
    # The texture nearly repeats, so a few features lock onto a neighbouring cycle; the rest are
    # exact, and `run` removes the bad ones (below).
    errors.sort()
    assert errors[len(errors) // 2] < 0.01, errors
    assert errors[int(0.75 * len(errors))] < 0.1, errors


def test_track_is_deterministic(plate, tmp_path):
    a, b = tmp_path / "a.json", tmp_path / "b.json"
    assert run("track", plate, "-o", a, "--seed", 3).returncode == 0
    assert run("track", plate, "-o", b, "--seed", 3).returncode == 0
    assert a.read_text() == b.read_text()


def test_run_solves_from_a_camera_path_and_removes_nothing_unless_asked(plate, tmp_path):
    start = posed_project(tmp_path / "start.json", shift=0.01)
    out = tmp_path / "solved.json"
    proc = run("run", plate, "-o", out, "--project", start, "--min-length", 6, "--fix-intrinsics")
    assert proc.returncode in (0, 1), proc.stderr
    names = [e["event"] for e in events(proc)]
    for name in ("tracked", "triangulated", "solving", "solved", "saved"):
        assert name in names
    assert "cleaned" not in names  # Which tracks to drop is the user's call, not the pipeline's.
    project = json.loads(out.read_text())
    assert len(project["poses"]) == FRAMES
    assert len(project["points"]) == len(project["tracks"]) >= 40
    assert "clean" not in project["provenance"]


def test_run_removes_the_bad_tracks_only_when_asked(plate, tmp_path):
    start = posed_project(tmp_path / "start.json", shift=0.01)
    out = tmp_path / "solved.json"
    proc = run("run", plate, "-o", out, "--project", start, "--min-length", 6, "--fix-intrinsics",
               "--remove-bad")
    assert proc.returncode == 0, proc.stderr
    final = next(e for e in events(proc) if e["event"] == "cleaned")
    assert final["status"] == "converged"
    assert final["rms_px"] < 0.1
    assert final["removed_tracks"]
    project = json.loads(out.read_text())
    assert len(project["points"]) == len(project["tracks"]) >= 20
    assert project["provenance"]["solve"]["status"] == "converged"
    assert project["provenance"]["clean"]["removed_tracks"] == final["removed_tracks"]


def test_run_without_a_camera_path_initialises_from_the_tracks(plate, tmp_path):
    out = tmp_path / "solved.json"
    proc = run("run", plate, "-o", out)
    assert proc.returncode == 0, proc.stderr[-800:]
    solved = [e for e in events(proc) if e["event"] == "solved"][-1]
    assert solved["registered_frames"] == FRAMES
    assert solved["rms_px"] < 1.5
    project = json.loads(out.read_text())
    assert len(project["poses"]) == FRAMES
    assert project["provenance"]["solve"]["initialised"] is True
    # Against the known camera: the path is recovered up to a similarity, so compare the shape of
    # the motion (direction of travel), not absolute scale or origin.
    cams = np.array([-np.array(p["t"]) for p in sorted(project["poses"], key=lambda p: p["frame"])])
    travel = cams[-1] - cams[0]
    truth = centre(FRAMES - 1) - centre(0)
    cos = abs(travel @ truth) / (np.linalg.norm(travel) * np.linalg.norm(truth))
    assert cos > 0.95


def test_usage_and_input_errors(plate, tmp_path):
    assert run("track", plate).returncode == 2
    assert run("track", plate, "-o", tmp_path / "x.json", "--bogus").returncode == 2
    assert run("track", tmp_path / "nowhere", "-o", tmp_path / "x.json").returncode == 3
    assert run("track", plate, "-o", tmp_path / "x.json", "--first", 40, "--last", 50).returncode == 3
