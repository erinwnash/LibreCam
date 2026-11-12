#!/usr/bin/env python3
"""Hard-shot corpus v1 (chunk 07P): synthetic shots that each target one named way a solver fails.

A corpus of easy shots says nothing about the cases that break trackers; these are the ones that do.
Every case in `corpus_hard.json` names the failure it targets, how its shot is generated, the
pipeline options a user would set for it, and the thresholds the S07 gate holds the solver to. See
`README_hard.md` for how a real failure becomes one more case.

Built on synth_v2 (any lens, zoom, rolling shutter); this module adds the two shapes v2 lacks, a
pure nodal pan and a planar scene.

    python -I tools/synth/synth_hard.py --list
    python -I tools/synth/synth_hard.py --case pure_pan --out DIR
    python -I tools/synth/synth_hard.py --all --out-root DIR
"""
import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import synth_v0  # noqa: E402
import synth_v2  # noqa: E402

CORPUS = HERE / "corpus_hard.json"

_ORIGINAL_CAMERA_PATH = synth_v2.camera_path


def _camera_path(scenario, frames, rng, phase):
    """synth_v2's paths plus `pan`: the camera turns about its own centre and never moves."""
    if scenario != "pan":
        return _ORIGINAL_CAMERA_PATH(scenario, frames, rng, phase)
    cams = []
    for f in range(frames):
        s = f / max(frames - 1, 1)
        yaw = math.radians(40.0) * (s - 0.5)
        pitch = 0.02 * math.sin(2 * math.pi * s + phase[2])
        cams.append((synth_v0.rotation_from_yaw_pitch_roll(yaw, pitch, 0.0), np.zeros(3)))
    return cams


synth_v2.camera_path = _camera_path


def load_corpus(path=CORPUS):
    return json.loads(Path(path).read_text(encoding="utf-8"))


def build_shot(case):
    """Generate (project, truth) for one corpus case."""
    g = case["generate"]
    kwargs = {k: g[k] for k in ("lens", "depth_scale", "planar", "rolling_shutter", "readout_frac",
                                "zoom_start", "zoom_end") if k in g}
    kwargs.setdefault("lens", "identity")
    project, truth = synth_v2.generate(
        g["scenario"], g["seed"], g["frames"], g["points"], g["noise_px"],
        g.get("outlier_fraction", 0.0), g.get("width", 1920), g.get("height", 1080),
        g.get("focal", 1500.0), **kwargs)
    project["provenance"]["generator"] = "synth_hard"
    project["provenance"]["case"] = case["id"]
    truth["settings"]["case"] = case["id"]
    return project, truth


def write_shot(out_dir, project, truth):
    synth_v2.write_shot(out_dir, project, truth)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--corpus", default=str(CORPUS))
    ap.add_argument("--list", action="store_true")
    ap.add_argument("--case")
    ap.add_argument("--all", action="store_true")
    ap.add_argument("--out")
    ap.add_argument("--out-root")
    a = ap.parse_args(argv)
    corpus = load_corpus(a.corpus)
    if a.list:
        for c in corpus["cases"]:
            print(f"{c['id']:<22} {c['targets_failure']}")
        return 0
    cases = corpus["cases"] if a.all else [c for c in corpus["cases"] if c["id"] == a.case]
    if not cases:
        ap.error("--case ID or --all is required (see --list)")
    for c in cases:
        project, truth = build_shot(c)
        target = Path(a.out_root) / c["id"] if a.all else Path(a.out)
        write_shot(target, project, truth)
    return 0


if __name__ == "__main__":
    sys.exit(main())
