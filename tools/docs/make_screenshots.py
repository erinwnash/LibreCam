#!/usr/bin/env python3
"""Regenerate every screenshot in docs/user/img from scratch (chunk 14D).

Renders a synthetic shot with a known lens, runs the real window offscreen on it, and saves the
window. Nothing is edited by hand, so the pictures match the program as built.

  make_screenshots.py [--gui PATH] [--grid-check PATH] [--out docs/user/img] [--work DIR]

Needs numpy, a built `librecam_gui` (default: the Release build) and Qt's offscreen platform.
Exit 0 when every picture was made, 1 otherwise.
"""
import argparse
import os
import subprocess
import sys
import tempfile
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "tools" / "synth"))
sys.path.insert(0, str(REPO / "tools" / "data"))


def find(name, override):
    if override:
        return Path(override)
    for preset in ("linux-release", "windows-release", "linux-debug"):
        for sub in ("src/app", "src/app/Release", "src/calib", "src/calib/Release"):
            for exe in (name, name + ".exe"):
                p = REPO / "build" / preset / sub / exe
                if p.is_file():
                    return p
    return None


def run(cmd, env=None, timeout=900):
    return subprocess.run([str(c) for c in cmd], capture_output=True, text=True, timeout=timeout,
                          env={**os.environ, **(env or {})})


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--gui")
    ap.add_argument("--grid-check")
    ap.add_argument("--out", default=str(REPO / "docs" / "user" / "img"))
    ap.add_argument("--work")
    args = ap.parse_args(argv)
    gui = find("librecam_gui", args.gui)
    grid = find("librecam-grid-check", args.grid_check)
    if gui is None:
        print("librecam_gui is not built", file=sys.stderr)
        return 1
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    work = Path(args.work or tempfile.mkdtemp(prefix="librecam_shots_"))
    import render_plate  # noqa: E402

    shot = work / "shot"
    subprocess.run([sys.executable, str(REPO / "tools" / "synth" / "render_plate.py"), str(shot),
                    "--frames", "16", "--k1", "-0.15"], check=True, capture_output=True)
    first = shot / "shot.0001.png"
    env = {"QT_QPA_PLATFORM": "offscreen"}
    made = []

    def shoot(name, *extra):
        target = out / name
        r = run([gui, first, "--auto", "--screenshot", target, *extra], env=env)
        ok = r.returncode == 0 and target.is_file()
        print(("made  " if ok else "FAILED ") + name + ("" if ok else "\n" + r.stdout + r.stderr))
        made.append(ok)

    shoot("solved.png")
    shoot("undistorted.png", "--undistorted")
    shoot("edit-tracker.png", "--select", "0", "--nudge", "1,0")
    shoot("edit-subpixel.png", "--select", "0", "--drag", "30,-20,fine")

    if grid is not None:
        import test_grid_check as t  # noqa: E402
        gdir = work / "grid"
        gdir.mkdir()
        for i, (yaw, pitch) in enumerate([(0, 0), (0.35, 0.1), (-0.3, 0.15), (0.2, -0.3), (-0.25, -0.2), (0.1, 0.3)]):
            render_plate.write_png16(gdir / f"v{i}.png", t.tilted_view(9, 6, yaw, pitch, -0.15))
        profile = work / "lens.json"
        r = run([grid, gdir, "--cols", "9", "--rows", "6", "--scale", "1", "--profile-out", profile])
        if r.returncode == 0 and profile.is_file():
            shoot("lens-profile.png", "--lens-profile", profile)
        else:
            print("FAILED grid calibration\n" + r.stdout[-300:] + r.stderr[-300:])
            made.append(False)
    else:
        print("SKIPPED lens-profile.png (librecam-grid-check is not built)")
    return 0 if all(made) else 1


if __name__ == "__main__":
    sys.exit(main())
