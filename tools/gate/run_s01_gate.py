#!/usr/bin/env python3
"""S01 gate: the real bundle adjustment against the synthetic corpus (chunk 01J).

For every shot in tools/synth/corpus_v1.json: generate it, run `librecam-validate --solver
bundle-adjust` (start = perturbed truth, robust Cauchy loss, lens known / intrinsics held), and check

  * absolute caps (sub-pixel reprojection for outlier-free shots; small pose and point error),
  * per-shot regression thresholds recorded in tools/gate/s01_thresholds.json.

`--calibrate` rewrites the thresholds file from the current solver (use deliberately, after an
intended accuracy change, and say why in the commit message).

Exit: 0 pass, 1 a threshold failed, 2 setup error (binary missing, bad files).
"""
import argparse
import concurrent.futures
import json
import subprocess
import sys
import tempfile
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "tools" / "synth"))
import synth_v1  # noqa: E402

CORPUS = REPO / "tools" / "synth" / "corpus_v1.json"
THRESHOLDS = REPO / "tools" / "gate" / "s01_thresholds.json"

SOLVER_ARGS = ["--solver", "bundle-adjust", "--noise", "0.03", "--seed", "1",
               "--loss", "cauchy", "--loss-scale", "2", "--max-iterations", "60", "--fix-intrinsics"]

# Absolute requirements, independent of recorded baselines.
ABS_MAX_ROTATION_DEG = 0.5
ABS_MAX_TRANSLATION = 0.2
ABS_MAX_POINT_MEDIAN = 0.05
ABS_MAX_POINT_RMSE = 1.0  # loose: a few weakly constrained points dominate the RMS
SUBPIXEL_FACTOR = 1.6  # reprojection RMS (norm of a 2D residual) <= factor * noise * sqrt(2)

CALIBRATION_MARGIN = 1.5
CALIBRATION_FLOOR = {"point_rmse": 1e-3, "point_median_error": 1e-3, "abs_translation_rmse": 1e-3, "abs_rotation_mean_deg": 0.01}


def absolute_failures(shot, metrics):
    failures = []
    noise = shot["noise_px"]
    if shot["outlier_fraction"] == 0.0:
        limit = SUBPIXEL_FACTOR * noise * 2 ** 0.5
        if metrics["reprojection_rms_px"] > limit:
            failures.append(f"reprojection {metrics['reprojection_rms_px']:.4f} px > {limit:.4f} px (sub-pixel)")
    if metrics["abs_rotation_mean_deg"] > ABS_MAX_ROTATION_DEG:
        failures.append(f"rotation error {metrics['abs_rotation_mean_deg']:.4f} deg > {ABS_MAX_ROTATION_DEG}")
    if metrics["abs_translation_rmse"] > ABS_MAX_TRANSLATION:
        failures.append(f"translation error {metrics['abs_translation_rmse']:.4f} > {ABS_MAX_TRANSLATION}")
    if metrics["point_median_error"] > ABS_MAX_POINT_MEDIAN:
        failures.append(f"median point error {metrics['point_median_error']:.4f} > {ABS_MAX_POINT_MEDIAN}")
    if metrics["point_rmse"] > ABS_MAX_POINT_RMSE:
        failures.append(f"point error {metrics['point_rmse']:.4f} > {ABS_MAX_POINT_RMSE}")
    return failures


def regression_failures(metrics, recorded):
    failures = []
    for name, limit in recorded.items():
        if metrics[name] > limit:
            failures.append(f"{name} = {metrics[name]:.6g} exceeds recorded threshold {limit:.6g}")
    return failures


def thresholds_from_metrics(metrics):
    out = {}
    for name, floor in CALIBRATION_FLOOR.items():
        out[name] = max(CALIBRATION_MARGIN * metrics[name], floor)
    return out


def find_validate_binary(explicit):
    if explicit:
        return Path(explicit)
    names = ["librecam-validate.exe", "librecam-validate"]
    for preset in ("windows-release", "linux-release", "windows-debug", "linux-debug"):
        for sub in (Path("src/validate/Release"), Path("src/validate"), Path("src/validate/Debug")):
            for name in names:
                candidate = REPO / "build" / preset / sub / name
                if candidate.is_file():
                    return candidate
    return None


def run_shot(binary, shot, workdir):
    project, truth = synth_v1.generate(
        shot["scenario"], shot["seed"], shot["frames"], shot["points"], shot["noise_px"],
        shot["outlier_fraction"], shot["width"], shot["height"], shot["focal"])
    d = Path(workdir) / shot["id"]
    synth_v1.write_shot(d, project, truth)
    proc = subprocess.run([str(binary), str(d / "project.json"), str(d / "truth.json"), *SOLVER_ARGS],
                          capture_output=True, text=True)
    if proc.returncode not in (0, 1):
        return shot["id"], None, proc.stderr.strip() or f"exit {proc.returncode}"
    return shot["id"], json.loads(proc.stdout)["metrics"], None


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--validate-bin")
    ap.add_argument("--corpus", default=str(CORPUS))
    ap.add_argument("--thresholds", default=str(THRESHOLDS))
    ap.add_argument("--calibrate", action="store_true")
    ap.add_argument("--only", help="run only shots whose id contains this text")
    ap.add_argument("--jobs", type=int, default=4)
    args = ap.parse_args(argv)

    binary = find_validate_binary(args.validate_bin)
    if binary is None or not Path(binary).is_file():
        print("S01 gate: FAILED - librecam-validate not found; build it or pass --validate-bin")
        return 2
    shots = json.loads(Path(args.corpus).read_text(encoding="utf-8"))["shots"]
    if args.only:
        shots = [s for s in shots if args.only in s["id"]]
    if not shots:
        print("S01 gate: FAILED - no shots selected")
        return 2
    recorded = {}
    if not args.calibrate:
        try:
            recorded = json.loads(Path(args.thresholds).read_text(encoding="utf-8"))["shots"]
        except (OSError, ValueError, KeyError) as exc:
            print(f"S01 gate: FAILED - cannot read thresholds ({exc}); run with --calibrate first")
            return 2

    results = {}
    errors = {}
    with tempfile.TemporaryDirectory() as tmp, concurrent.futures.ThreadPoolExecutor(args.jobs) as pool:
        for shot_id, metrics, err in pool.map(lambda s: run_shot(binary, s, tmp), shots):
            if err:
                errors[shot_id] = err
            else:
                results[shot_id] = metrics

    if args.calibrate:
        if errors:
            print("S01 gate: calibration aborted, errors:", errors)
            return 2
        doc = {"note": "Recorded by run_s01_gate.py --calibrate; margin x1.5 over the solver at the time.",
               "solver_args": SOLVER_ARGS,
               "shots": {sid: thresholds_from_metrics(m) for sid, m in sorted(results.items())}}
        Path(args.thresholds).write_text(json.dumps(doc, indent=1) + "\n", encoding="utf-8", newline="\n")
        print(f"S01 gate: wrote thresholds for {len(results)} shots to {args.thresholds}")
        return 0

    failed = 0
    by_id = {s["id"]: s for s in shots}
    for sid in sorted(by_id):
        if sid in errors:
            print(f"  FAIL {sid}: solver error: {errors[sid]}")
            failed += 1
            continue
        problems = absolute_failures(by_id[sid], results[sid])
        if sid in recorded:
            problems += regression_failures(results[sid], recorded[sid])
        else:
            problems.append("no recorded threshold (run --calibrate)")
        if problems:
            failed += 1
            print(f"  FAIL {sid}: " + "; ".join(problems))
    worst = max(results.values(), key=lambda m: m["point_rmse"]) if results else None
    print(f"S01 gate: {len(shots) - failed}/{len(shots)} shots passed"
          + (f" (worst point_rmse {worst['point_rmse']:.5f})" if worst else ""))
    return 0 if failed == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
