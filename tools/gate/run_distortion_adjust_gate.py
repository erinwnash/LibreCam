#!/usr/bin/env python3
"""Distortion-adjust gate: the two distortion adjustments of the Distortion page, against each other and the truth.

For every shot of the corpus (below) a synthetic shot with a known lens is generated and
`librecam-validate --adjust-distortion fast` and `... thorough` are run on it. Each run solves the
shot with no lens first (poses and points from a perturbed truth, focal length free unless
--focal-known), then adjusts the lens of the truth's family from the tracks, as the application does.
The score is the field error: how far, in pixels, the estimated camera and lens place a lattice of
rays over the central 90% of the image from where the true ones place them.

Per lens family and mode the script prints the median and worst field error, the median track
deviation and the median time. It fails when, for a family,
  * the thorough adjustment's median field error is more than 5% above the standard one's, or
  * a thorough run errors where the standard one did not.
That is the measurement behind "Thorough adjust from tracks (Slow)": it has to be at least as good.

Use the Release build; Debug is far too slow.
Exit: 0 pass, 1 a check failed, 2 setup error (binary missing).
"""
import argparse
import concurrent.futures
import json
import random
import statistics
import subprocess
import sys
import tempfile
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "tools" / "synth"))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import synth_v2  # noqa: E402
from run_s03_gate import find_validate_binary  # noqa: E402

ANAMORPHIC_DEFAULT = list(synth_v2.LENS_LAYOUT["anamorphic"][2])
ANAMORPHIC_NAMES = synth_v2.LENS_LAYOUT["anamorphic"][1]


def anamorphic(**terms):
    params = list(ANAMORPHIC_DEFAULT)
    for name, value in terms.items():
        params[ANAMORPHIC_NAMES.index(name)] = value
    return params


# Nominal lenses (moderate, realistic); each shot scales every term by 1 + U(-JITTER, JITTER).
NOMINAL = {
    "brown_conrady": [-0.12, 0.04, 0.0005, -0.0003],
    # The two axes bend differently, and differently along the diagonals than along the axes.
    "anamorphic": anamorphic(kx1=-0.10, ky1=-0.06, kx2=0.02, ky2=0.01, ex1=0.03, ey1=-0.02, ex2=0.01),
}
JITTERED = {
    "brown_conrady": [0, 1, 2, 3],
    "anamorphic": [ANAMORPHIC_NAMES.index(n) for n in ("kx1", "ky1", "kx2", "ky2", "ex1", "ey1", "ex2")],
}
SCENARIOS = ("dolly", "orbit", "handheld")
NOISE_PX = 0.3
SEEDS_PER_CELL = 3
JITTER = 0.4
MAX_WORSE = 1.05  # thorough median field error may be at most 5% above the standard one's


def build_corpus():
    shots = []
    index = 0
    for family, nominal in NOMINAL.items():
        for scenario in SCENARIOS:
            for rep in range(SEEDS_PER_CELL):
                seed = 5000 + index
                rng = random.Random(seed)
                params = list(nominal)
                for i in JITTERED[family]:
                    params[i] = nominal[i] * (1.0 + rng.uniform(-JITTER, JITTER))
                shots.append({
                    "id": f"{family}_{scenario}_r{rep}", "family": family, "scenario": scenario,
                    "seed": seed, "frames": 60, "points": 200, "noise_px": NOISE_PX,
                    "width": 1920, "height": 1080, "focal": 1500.0, "lens_params": params,
                })
                index += 1
    return shots


def run_shot(binary, shot, workdir, focal_known):
    project, truth = synth_v2.generate(
        shot["scenario"], shot["seed"], shot["frames"], shot["points"], shot["noise_px"], 0.0,
        shot["width"], shot["height"], shot["focal"], lens=shot["family"],
        lens_params=shot["lens_params"], rolling_shutter=False)
    d = Path(workdir) / shot["id"]
    synth_v2.write_shot(d, project, truth)
    out = {}
    for mode in ("fast", "thorough"):
        args = [str(binary), str(d / "project.json"), str(d / "truth.json"), "--adjust-distortion", mode,
                "--noise", "0.03", "--seed", "1", "--max-iterations", "100"]
        if focal_known:
            args.append("--fix-intrinsics")
        proc = subprocess.run(args, capture_output=True, text=True)
        if proc.returncode != 0:
            out[mode] = {"error": proc.stderr.strip() or f"exit {proc.returncode}"}
            continue
        try:
            out[mode] = json.loads(proc.stdout)
        except ValueError as exc:
            out[mode] = {"error": f"unreadable output: {exc}"}
    return shot, out


def median(values):
    return statistics.median(values) if values else float("nan")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--validate-bin")
    ap.add_argument("--only", help="run only shots whose id contains this text")
    ap.add_argument("--jobs", type=int, default=2)
    ap.add_argument("--focal-known", action="store_true", help="hold the true focal length")
    ap.add_argument("--json", metavar="PATH", help="write every run's result to this file")
    args = ap.parse_args(argv)

    binary = find_validate_binary(args.validate_bin)
    if binary is None or not Path(binary).is_file():
        print("Distortion-adjust gate: FAILED - librecam-validate (Release) not found; build it or pass --validate-bin")
        return 2
    shots = [s for s in build_corpus() if not args.only or args.only in s["id"]]
    if not shots:
        print("Distortion-adjust gate: FAILED - no shots selected")
        return 2

    runs = []
    with tempfile.TemporaryDirectory() as tmp, concurrent.futures.ThreadPoolExecutor(args.jobs) as pool:
        for shot, out in pool.map(lambda s: run_shot(binary, s, tmp, args.focal_known), shots):
            runs.append((shot, out))
            line = []
            for mode in ("fast", "thorough"):
                r = out.get(mode, {})
                if "error" in r:
                    line.append(f"{mode}: ERROR {r['error'][:80]}")
                else:
                    line.append(f"{mode}: field {r['field_error_rms_px']:.3f} px, "
                                f"tracks {r['rms_px']:.3f} px, {r['seconds']:.1f} s")
            print(f"  {shot['id']:<28} " + " | ".join(line), flush=True)

    failed = 0
    print()
    print(f"{'family':<15}{'mode':<10}{'field med':>10}{'field max':>10}{'tracks med':>11}{'time med':>10}{'errors':>8}")
    for family in NOMINAL:
        fam = [(s, o) for s, o in runs if s["family"] == family]
        if not fam:
            continue
        summary = {}
        for mode in ("fast", "thorough"):
            ok = [o[mode] for _, o in fam if "error" not in o.get(mode, {"error": 1})]
            errors = len(fam) - len(ok)
            field = [r["field_error_rms_px"] for r in ok]
            summary[mode] = {"field": median(field), "errors": errors}
            print(f"{family:<15}{mode:<10}{median(field):>10.3f}{max(field, default=float('nan')):>10.3f}"
                  f"{median([r['rms_px'] for r in ok]):>11.3f}{median([r['seconds'] for r in ok]):>9.1f}s"
                  f"{errors:>8}")
        new_errors = sum(1 for _, o in fam if "error" in o.get("thorough", {}) and "error" not in o.get("fast", {}))
        if new_errors:
            print(f"  FAIL {family}: {new_errors} thorough run(s) errored where the standard one did not")
            failed += 1
        if summary["thorough"]["field"] > summary["fast"]["field"] * MAX_WORSE:
            print(f"  FAIL {family}: thorough median field error {summary['thorough']['field']:.3f} px is above "
                  f"the standard {summary['fast']['field']:.3f} px by more than {int((MAX_WORSE - 1) * 100)}%")
            failed += 1

    if args.json:
        Path(args.json).write_text(json.dumps([{"shot": s, "runs": o} for s, o in runs], indent=1), encoding="utf-8")
    print()
    print("Distortion-adjust gate: " + ("PASSED" if failed == 0 else f"FAILED ({failed} check(s))"))
    return 0 if failed == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
