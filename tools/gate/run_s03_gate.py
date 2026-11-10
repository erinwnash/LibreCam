#!/usr/bin/env python3
"""S03 gate: lens-parameter recovery and calibration of its uncertainty (chunk 03K).

For every shot in the gate corpus (below) the script generates a synthetic shot with a known,
non-trivial lens, runs `librecam-validate --lens-recovery` (lens starts ideal, intrinsics held,
poses and points start from perturbed truth) and collects, per lens family and parameter, the
recovered value and its 1-sigma from `compute_covariance`. It then reports

  * bias and RMS error of every parameter,
  * the fraction of truths inside 1-sigma and 2-sigma (z = (estimate - truth) / sigma),

and fails when the pooled coverage of a family falls outside 55-80 % (1-sigma) or 90-99 % (2-sigma),
when a solve does not converge or is rank deficient, or when a run errors.

The corpus is global-shutter and fixed-focal on purpose: the lens model does not describe rolling
shutter or zoom, so those would show up as bias that the reported uncertainty cannot account for.
Use the Release build; Debug is far too slow.

Exit: 0 pass, 1 a check failed, 2 setup error (binary missing, bad files).
"""
import argparse
import concurrent.futures
import json
import random
import subprocess
import sys
import tempfile
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "tools" / "synth"))
import synth_v2  # noqa: E402

COVERAGE_1SIGMA = (0.55, 0.80)
COVERAGE_2SIGMA = (0.90, 0.99)
MIN_SAMPLES = 20  # pooled samples per family below which coverage is not meaningful

# Nominal lens parameters per family (moderate, realistic distortion); each shot jitters them.
NOMINAL = {
    "brown_conrady": [-0.10, 0.02, 0.002, -0.001],
    "division": [-0.05, 0.01, 0.002],
    "fisheye_equidistant": [0.02, -0.005, 0.001, -0.0005],
    "fisheye_equisolid": [0.02, -0.005, 0.001, -0.0005],
}
# Fixed focal length and moderate field of view. `turnover` is excluded: its points reach ~85 degrees
# off axis, where the synthetic division lens folds them back into the image, outside the validity
# domain of the library model (the solver cannot evaluate the first residual).
SCENARIOS = ("dolly", "orbit", "handheld")
NOISES = (0.1, 0.3, 0.5)
SEEDS_PER_CELL = 4  # enough pooled samples that coverage estimates are not dominated by chance
JITTER = 0.4  # each nominal parameter is scaled by 1 + U(-JITTER, JITTER)

SOLVER_ARGS = ["--lens-recovery", "--noise", "0.03", "--seed", "1", "--max-iterations", "60"]


def build_corpus():
    shots = []
    index = 0
    for family, nominal in NOMINAL.items():
        for scenario in SCENARIOS:
            for noise in NOISES:
                for rep in range(SEEDS_PER_CELL):
                    seed = 3000 + index
                    rng = random.Random(seed)
                    params = [v * (1.0 + rng.uniform(-JITTER, JITTER)) for v in nominal]
                    frames, points = 60, 150
                    shots.append({
                        "id": f"{family}_{scenario}_n{int(noise * 10)}_r{rep}",
                        "family": family, "scenario": scenario, "seed": seed,
                        "frames": frames, "points": points, "noise_px": noise,
                        "width": 1920, "height": 1080, "focal": 1500.0, "lens_params": params,
                    })
                    index += 1
    return shots


def z_scores(parameters):
    """(estimate - truth) / sigma for every free parameter with a positive sigma."""
    return [(p["estimate"] - p["truth"]) / p["sigma"]
            for p in parameters if p.get("free", True) and p["sigma"] > 0.0]


def summarise(records):
    """records: list of (family, parameter_name, truth, estimate, sigma). Returns
    {family: {"pooled": stats, "parameters": {name: stats}}} with bias, rms, coverage."""
    out = {}
    for family, name, truth, estimate, sigma in records:
        fam = out.setdefault(family, {"pooled": [], "parameters": {}})
        entry = (estimate - truth, (estimate - truth) / sigma, sigma)
        fam["pooled"].append(entry)
        fam["parameters"].setdefault(name, []).append(entry)

    def stats(entries):
        n = len(entries)
        errs = [e[0] for e in entries]
        zs = [abs(e[1]) for e in entries]
        return {
            "n": n,
            "bias": sum(errs) / n,
            "rms_error": (sum(e * e for e in errs) / n) ** 0.5,
            "mean_sigma": sum(e[2] for e in entries) / n,
            "within_1sigma": sum(1 for z in zs if z <= 1.0) / n,
            "within_2sigma": sum(1 for z in zs if z <= 2.0) / n,
        }

    return {family: {"pooled": stats(fam["pooled"]),
                     "parameters": {k: stats(v) for k, v in sorted(fam["parameters"].items())}}
            for family, fam in out.items()}


def coverage_failures(pooled):
    failures = []
    if pooled["n"] < MIN_SAMPLES:
        failures.append(f"only {pooled['n']} samples (< {MIN_SAMPLES}); coverage is not meaningful")
        return failures
    lo, hi = COVERAGE_1SIGMA
    if not lo <= pooled["within_1sigma"] <= hi:
        failures.append(f"1-sigma coverage {pooled['within_1sigma']:.1%} outside "
                        f"{lo:.0%}-{hi:.0%}")
    lo, hi = COVERAGE_2SIGMA
    if not lo <= pooled["within_2sigma"] <= hi:
        failures.append(f"2-sigma coverage {pooled['within_2sigma']:.1%} outside "
                        f"{lo:.0%}-{hi:.0%}")
    return failures


def find_validate_binary(explicit):
    if explicit:
        return Path(explicit)
    names = ["librecam-validate.exe", "librecam-validate"]
    # Release builds only: Debug is too slow for the corpus.
    for preset in ("windows-release", "linux-release", "local-release"):
        for sub in (Path("src/validate/Release"), Path("src/validate")):
            for name in names:
                candidate = REPO / "build" / preset / sub / name
                if candidate.is_file():
                    return candidate
    return None


def run_shot(binary, shot, workdir):
    project, truth = synth_v2.generate(
        shot["scenario"], shot["seed"], shot["frames"], shot["points"], shot["noise_px"], 0.0,
        shot["width"], shot["height"], shot["focal"], lens=shot["family"],
        lens_params=shot["lens_params"], rolling_shutter=False)
    d = Path(workdir) / shot["id"]
    synth_v2.write_shot(d, project, truth)
    proc = subprocess.run([str(binary), str(d / "project.json"), str(d / "truth.json"), *SOLVER_ARGS],
                          capture_output=True, text=True)
    if proc.returncode != 0:
        return shot["id"], None, proc.stderr.strip() or f"exit {proc.returncode}"
    try:
        return shot["id"], json.loads(proc.stdout), None
    except ValueError as exc:
        return shot["id"], None, f"unreadable output: {exc}"


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--validate-bin")
    ap.add_argument("--only", help="run only shots whose id contains this text")
    ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--json", metavar="PATH", help="write the full statistics to this file")
    args = ap.parse_args(argv)

    binary = find_validate_binary(args.validate_bin)
    if binary is None or not Path(binary).is_file():
        print("S03 gate: FAILED - librecam-validate (Release) not found; build it or pass --validate-bin")
        return 2
    shots = [s for s in build_corpus() if not args.only or args.only in s["id"]]
    if not shots:
        print("S03 gate: FAILED - no shots selected")
        return 2

    results, errors = {}, {}
    with tempfile.TemporaryDirectory() as tmp, concurrent.futures.ThreadPoolExecutor(args.jobs) as pool:
        for shot_id, doc, err in pool.map(lambda s: run_shot(binary, s, tmp), shots):
            if err:
                errors[shot_id] = err
            else:
                results[shot_id] = doc

    failed = 0
    for sid in sorted(errors):
        print(f"  FAIL {sid}: run error: {errors[sid]}")
        failed += 1
    records = []
    by_id = {s["id"]: s for s in shots}
    for sid in sorted(results):
        doc = results[sid]
        problems = []
        if not doc.get("converged", False):
            problems.append("solver did not converge")
        if doc.get("rank_deficient", False):
            problems.append("covariance rank deficient")
        if problems:
            print(f"  FAIL {sid}: " + "; ".join(problems))
            failed += 1
            continue
        for p in doc["lens"]["parameters"]:
            if p.get("free", True) and p["sigma"] > 0.0:
                records.append((by_id[sid]["family"], p["name"], p["truth"], p["estimate"], p["sigma"]))

    summary = summarise(records)
    for family in sorted(summary):
        pooled = summary[family]["pooled"]
        print(f"{family}: n={pooled['n']} 1-sigma {pooled['within_1sigma']:.1%} "
              f"2-sigma {pooled['within_2sigma']:.1%}")
        for name, s in summary[family]["parameters"].items():
            print(f"    {name:>3}: bias {s['bias']:+.2e}  rms {s['rms_error']:.2e}  "
                  f"mean sigma {s['mean_sigma']:.2e}  1s {s['within_1sigma']:.0%}  2s {s['within_2sigma']:.0%}")
        for f in coverage_failures(pooled):
            print(f"  FAIL {family}: {f}")
            failed += 1
    expected = {s["family"] for s in shots}
    for family in sorted(expected - set(summary)):
        print(f"  FAIL {family}: no usable results")
        failed += 1
    if args.json:
        Path(args.json).write_text(json.dumps(summary, indent=1) + "\n", encoding="utf-8", newline="\n")
    print(f"S03 gate: {'PASSED' if failed == 0 else 'FAILED'} ({len(results)}/{len(shots)} shots ran)")
    return 0 if failed == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
