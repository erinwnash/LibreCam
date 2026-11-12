#!/usr/bin/env python3
"""S07 gate: the robust pipeline against the hard-shot corpus (chunk 07R).

For every case in tools/synth/corpus_hard.json: generate the shot, run
`librecam-validate --solver robust-pipeline` (tracks in, solved project out, no truth to start from)
with the pipeline options the case records, and hold the metrics the case names to its thresholds.
The gate passes when the share of solvable cases that meet their thresholds reaches the corpus
`success_rate_target`. Success rate and worst-case metrics are written to docs/perf/s07_gate.md.

`--calibrate` records thresholds from the solver as it stands (with a margin) into the corpus file;
use it deliberately, after an intended accuracy change, and say why in the commit message. A case
with `expected_to_solve: false` is reported but not counted against the rate.

The solver tests tagged [slow] (incremental and global SfM, the pipeline, object groups, reference
stills, rolling shutter, path priors) are left out of the per-chunk `ctest`, so the gate runs them
(`ctest --preset linux-debug-slow`; `--skip-slow-tests` turns that off).

Exit: 0 pass, 1 below the target or a slow test failed, 2 setup error (binary missing, bad corpus).
"""
import argparse
import concurrent.futures
import json
import os
import subprocess
import sys
import tempfile
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "tools" / "synth"))
import synth_hard  # noqa: E402

CORPUS = REPO / "tools" / "synth" / "corpus_hard.json"
RESULTS = REPO / "docs" / "perf" / "s07_gate.md"
MARGIN = 1.5
FLOORS = {"abs_rotation_mean_deg": 0.05, "rel_rotation_mean_deg": 0.02, "point_median_error": 0.01,
          "abs_translation_rmse": 0.01, "reprojection_rms_px": 0.5}


def find_cli(explicit):
    if explicit:  # An explicit path is never replaced by a guessed one.
        return explicit if Path(explicit).is_file() else None
    candidates = [os.environ.get("LIBRECAM_VALIDATE")]
    for preset in ("linux-release", "linux-debug"):
        candidates.append(REPO / "build" / preset / "src" / "validate" / "librecam-validate")
    for candidate in candidates:
        if candidate and Path(candidate).is_file():
            return str(candidate)
    return None


def command(cli, shot_dir, case):
    args = [cli, str(shot_dir / "project.json"), str(shot_dir / "truth.json"), "--solver",
            "robust-pipeline"]
    options = case.get("pipeline", {})
    if options.get("variable_focal"):
        args.append("--variable-focal")
    if options.get("rolling_shutter_readout"):
        args += ["--rolling-shutter-readout", str(options["rolling_shutter_readout"])]
    return args


def run_case(cli, case, work):
    shot_dir = Path(work) / case["id"]
    project, truth = synth_hard.build_shot(case)
    synth_hard.write_shot(shot_dir, project, truth)
    run = subprocess.run(command(cli, shot_dir, case), capture_output=True, text=True)
    result = {"id": case["id"], "metrics": None, "error": None}
    try:
        result["metrics"] = json.loads(run.stdout)["metrics"]
    except (ValueError, KeyError):
        result["error"] = (run.stderr.strip() or run.stdout.strip() or f"exit {run.returncode}")[:300]
    return result


def judge(case, result):
    """Return (status, failures): status is pass, fail, error or unsolved-expected."""
    if result["metrics"] is None:
        return ("unsolved-expected" if case.get("expected_to_solve", True) is False else "error",
                [result["error"] or "no metrics"])
    failures = []
    for metric, limit in case.get("thresholds", {}).items():
        value = result["metrics"].get(metric)
        if value is None or value > limit:
            failures.append(f"{metric}: {value} > {limit}")
    if not case.get("thresholds"):
        failures.append("no thresholds recorded (run --calibrate)")
    return ("fail" if failures else "pass"), failures


def success_rate(rows):
    counted = [r for r in rows if r["status"] != "unsolved-expected"]
    if not counted:
        return 0.0
    return sum(1 for r in counted if r["status"] == "pass") / len(counted)


def calibrated(case, result):
    out = {}
    for metric in case["metrics"]:
        value = result["metrics"][metric]
        out[metric] = round(max(value * MARGIN, FLOORS.get(metric, 0.0)), 6)
    return out


def write_results(path, rows, rate, target):
    lines = ["# S07 gate results", "",
             "Written by `tools/gate/run_s07_gate.py`. Hard-shot corpus `tools/synth/corpus_hard.json`, "
             "robust pipeline, tracks only.", "",
             f"Success rate **{rate:.0%}** (target {target:.0%}).", "",
             "| Case | Status | Worst metric (value / limit) |", "|---|---|---|"]
    for row in rows:
        worst = "-"
        ratios = []
        if row["metrics"]:
            for metric, limit in row["thresholds"].items():
                if limit > 0 and metric in row["metrics"]:
                    ratios.append((row["metrics"][metric] / limit, metric, row["metrics"][metric], limit))
        if ratios:
            _, metric, value, limit = max(ratios)
            worst = f"{metric} {value:.4g} / {limit:.4g}"
        lines.append(f"| {row['id']} | {row['status']} | {worst} |")
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--cli")
    ap.add_argument("--corpus", default=str(CORPUS))
    ap.add_argument("--results", default=str(RESULTS))
    ap.add_argument("--calibrate", action="store_true")
    ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--only", nargs="*", help="run only these case ids")
    ap.add_argument("--skip-slow-tests", action="store_true")
    ap.add_argument("--ctest-preset", default="linux-debug-slow")
    a = ap.parse_args(argv)

    cli = find_cli(a.cli)
    if not cli:
        print("error: librecam-validate not found (build it, or pass --cli)", file=sys.stderr)
        return 2
    try:
        corpus = synth_hard.load_corpus(a.corpus)
    except (OSError, ValueError) as e:
        print(f"error: {e}", file=sys.stderr)
        return 2
    cases = [c for c in corpus["cases"] if not a.only or c["id"] in a.only]

    with tempfile.TemporaryDirectory() as work:
        with concurrent.futures.ThreadPoolExecutor(max_workers=max(a.jobs, 1)) as pool:
            results = list(pool.map(lambda c: run_case(cli, c, work), cases))

    rows = []
    for case, result in zip(cases, results):
        if a.calibrate and result["metrics"] is not None:
            case["thresholds"] = calibrated(case, result)
        status, failures = judge(case, result)
        rows.append({"id": case["id"], "status": status, "failures": failures,
                     "metrics": result["metrics"], "thresholds": case.get("thresholds", {})})
        print(f"{case['id']:<16} {status:<17} " + ("; ".join(failures) if failures else "ok"))

    if a.calibrate:
        Path(a.corpus).write_text(json.dumps(corpus, indent=1) + "\n", encoding="utf-8", newline="\n")
        print(f"recorded thresholds in {a.corpus}")
    rate = success_rate(rows)
    target = corpus.get("success_rate_target", 0.85)
    if not a.only:
        write_results(Path(a.results), rows, rate, target)
    print(f"success rate {rate:.0%} (target {target:.0%})")
    slow_ok = True
    if not a.skip_slow_tests and not a.calibrate and not a.only:
        slow = subprocess.run(["ctest", "--preset", a.ctest_preset, "--output-on-failure"],
                              capture_output=True, text=True, cwd=REPO)
        slow_ok = slow.returncode == 0
        print("slow solver tests: " + ("pass" if slow_ok else "FAILED\n" + slow.stdout[-2000:]))
    return 0 if rate >= target and slow_ok else 1


if __name__ == "__main__":
    sys.exit(main())
