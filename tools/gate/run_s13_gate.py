#!/usr/bin/env python3
"""S13 gate: advanced solving (chunk 13K).

Runs, from a built tree, the suites that prove the sprint and requires each to exist, hold at least
its expected number of tests and pass: rigs (core and UI), photometric refinement, non-rigid points,
focus breathing, the fuzz harness tests, the failure-to-regression replay, solver performance, and the
reference-comparison harness (Python). With --accuracy it also runs the S01 and S07 accuracy gates,
which need a Release build and the synthetic corpora.

Every gated metric has a recorded threshold and last-pass value in `s13_thresholds.json`: the
threshold is the minimum test count of the suite, the last pass is what the gate saw when it last
passed. `--record` updates the last-pass values after a green run; a run never edits them otherwise.
Exit: 0 pass, 1 gate failure, 2 setup error.
"""

from __future__ import annotations

import argparse
import datetime
import json
from pathlib import Path
import shutil
import subprocess
import sys
from typing import List, Optional

HERE = Path(__file__).parent
sys.path.insert(0, str(HERE))
import run_s11_gate as base  # noqa: E402  the suite runner is shared

REPO = base.REPO
THRESHOLDS = HERE / "s13_thresholds.json"

SUITES: List[base.Suite] = [
    base.Suite("rig solving", r"^rig:", 8),
    base.Suite("rig UI", r"rig_panel", 13),
    base.Suite("photometric refinement", r"^photometric", 6),
    base.Suite("non-rigid points", r"^nonrigid", 9),
    base.Suite("focus breathing", r"lens_breathing", 11),
    base.Suite("fuzz harness", r"^fuzz", 3),
    base.Suite("failure to regression replay", r"replay reproduces", 1),
    base.Suite("solver performance", r"^solver_perf", 1),
]

PYTHON_TESTS = ["tools/bench/test_compare_reference.py"]
ACCURACY_GATES = ["tools/gate/run_s01_gate.py", "tools/gate/run_s07_gate.py"]


def load_thresholds(path: Optional[Path] = None) -> dict:
    path = path or THRESHOLDS
    return json.loads(path.read_text(encoding="utf-8")) if path.is_file() else {"metrics": {}}


def record(results: List[base.SuiteResult], commit: str, path: Optional[Path] = None) -> None:
    """Write the last-pass value and the threshold of every suite (a green run only)."""
    path = path or THRESHOLDS
    doc = {"metrics": {}}
    for result, suite in zip(results, SUITES):
        doc["metrics"][suite.name] = {
            "threshold_min_tests": suite.min_tests,
            "last_pass_tests": result.found,
            "last_pass_date": datetime.date.today().isoformat(),
            "last_pass_commit": commit,
        }
    path.write_text(json.dumps(doc, indent=2) + "\n", encoding="utf-8")


def unrecorded(thresholds: dict) -> List[str]:
    """Suites with no recorded threshold and last pass: the gate cannot be called complete."""
    have = thresholds.get("metrics", {})
    return [s.name for s in SUITES if s.name not in have or "last_pass_tests" not in have[s.name]]


def run_accuracy(python: str, repo: Path) -> List[str]:
    problems = []
    for gate in ACCURACY_GATES:
        run = subprocess.run([python, gate], cwd=repo, capture_output=True, text=True, timeout=3600)
        if run.returncode != 0:
            tail = (run.stdout + run.stderr).strip().splitlines()[-1:] or [""]
            problems.append(f"{gate}: exit {run.returncode} {tail[0]}")
    return problems


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ctest", default="ctest")
    parser.add_argument("--repo", default=str(REPO))
    parser.add_argument("--skip-python", action="store_true")
    parser.add_argument("--accuracy", action="store_true", help="also run the S01 and S07 accuracy gates")
    parser.add_argument("--record", action="store_true", help="after a green run, record last-pass values")
    args = parser.parse_args(argv)

    repo = Path(args.repo)
    if shutil.which(args.ctest) is None and not Path(args.ctest).is_file():
        print(f"ctest not found: {args.ctest} (setup error)", file=sys.stderr)
        return 2
    if not (repo / "build" / base.PRESET).is_dir():
        print(f"no build tree at build/{base.PRESET}; run: cmake --build --preset {base.PRESET} (setup error)",
              file=sys.stderr)
        return 2
    try:
        results = [base.run_suite(args.ctest, s, repo) for s in SUITES]
    except subprocess.TimeoutExpired:
        print("S13 gate failed: a suite did not finish in time", file=sys.stderr)
        return 1
    problems = base.judge(results, SUITES)
    if not args.skip_python:
        base.PYTHON_TESTS = PYTHON_TESTS
        ok, tail = base.run_python_tests(sys.executable, repo)
        if not ok:
            problems.append(f"python tests: {tail}")
    if args.accuracy:
        problems += run_accuracy(sys.executable, repo)
    missing = unrecorded(load_thresholds())
    if missing and not args.record:
        problems.append("no recorded threshold and last pass for: " + ", ".join(missing)
                        + " (run with --record after a green run)")
    if problems:
        print("S13 gate failed:", file=sys.stderr)
        for p in problems:
            print(f"  {p}", file=sys.stderr)
        return 1
    if args.record:
        commit = subprocess.run(["git", "rev-parse", "--short", "HEAD"], cwd=repo, capture_output=True,
                                text=True).stdout.strip()
        record(results, commit)
    print(f"S13 Gate PASS: {sum(r.found for r in results)} tests in {len(SUITES)} suites"
          + ("" if args.accuracy else " (accuracy gates not run; pass --accuracy)"))
    return 0


if __name__ == "__main__":
    sys.exit(main())
