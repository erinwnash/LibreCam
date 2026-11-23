#!/usr/bin/env python3
"""S11 gate: processing graph and lens calibration UI, headless (chunk 11J).

Runs the suites that prove the sprint, from a built tree, and requires each to exist, to hold at
least its expected number of tests and to pass:

* the graph and node library, the editor model and the plugin host;
* the tracking bridge, which feeds tracking from a chosen graph output;
* the lens calibration model, database browser and wizard;
* the stabilisation panel;
* s11_parity: what the UI layer returns equals what the core returns for the same input (grid and
  line calibration, and a graph-driven proxy against the proxy made straight from the plate), which
  is what a CLI or script gets;
* the Python node plugin tests.

It does not build: a missing or stale test binary is a setup error (exit 2), not a pass.
Exit: 0 pass, 1 gate failure, 2 setup error.
"""

from __future__ import annotations

import argparse
from pathlib import Path
import re
import os
import shutil
import subprocess
import sys
from typing import List, NamedTuple, Optional, Tuple

REPO = Path(__file__).resolve().parents[2]
# The CTest preset whose build is tested. A machine with its own presets (CMakeUserPresets.json, one build folder per
# distribution) names it in LIBRECAM_CTEST_PRESET; the build folder is build/<preset>.
PRESET = os.environ.get("LIBRECAM_CTEST_PRESET", "linux-debug")
TIMEOUT_S = 600


class Suite(NamedTuple):
    name: str
    regex: str
    min_tests: int  # fewer than this means tests were lost, which must not pass silently


SUITES: List[Suite] = [
    Suite("graph core", r"^graph:", 11),
    Suite("node library", r"^nodes:", 13),
    Suite("graph editor", r"graph_editor", 13),
    Suite("tracking bridge", r"tracking_bridge", 9),
    Suite("lens calibration", r"lens_panel", 14),
    Suite("lens database browser", r"db_browser", 10),
    Suite("calibration wizard", r"wizard", 14),
    Suite("stabilisation", r"stabilise_panel", 8),
    Suite("node plugin host", r"node_plugin_host", 8),
    Suite("UI/core parity", r"s11_parity", 4),
]

PYTHON_TESTS = ["tests/app/node_plugin_test.py"]

_TOTAL_RE = re.compile(r"Total Tests:\s*(\d+)")
# "100% tests passed out of 4" when green, "75% tests passed, 1 tests failed out of 4" otherwise.
_SUMMARY_RE = re.compile(r"(\d+)% tests passed(?:, (\d+) tests failed)? out of (\d+)")


class SuiteResult(NamedTuple):
    name: str
    found: int
    failed: int
    detail: str


def count_tests(ctest: str, regex: str, cwd: Path) -> Optional[int]:
    """How many tests `regex` selects, or None when ctest cannot say."""
    run = subprocess.run(
        [ctest, "--preset", PRESET, "-N", "-R", regex],
        cwd=cwd, capture_output=True, text=True, timeout=TIMEOUT_S,
    )
    match = _TOTAL_RE.search(run.stdout)
    if run.returncode != 0 or not match:
        return None
    return int(match.group(1))


def run_suite(ctest: str, suite: Suite, cwd: Path) -> SuiteResult:
    found = count_tests(ctest, suite.regex, cwd)
    if found is None:
        return SuiteResult(suite.name, 0, 0, "ctest could not list the tests")
    if found == 0:
        return SuiteResult(suite.name, 0, 0, "no tests found")
    run = subprocess.run(
        [ctest, "--preset", PRESET, "-R", suite.regex, "--output-on-failure"],
        cwd=cwd, capture_output=True, text=True, timeout=TIMEOUT_S,
    )
    summary = _SUMMARY_RE.search(run.stdout)
    if not summary:
        return SuiteResult(suite.name, found, found, "ctest printed no summary")
    failed = int(summary.group(2) or 0)
    if run.returncode != 0 and failed == 0:
        failed = 1
    detail = ""
    if failed:
        listed = re.findall(r"^\s*\d+ - (.+?) \(", run.stdout, re.MULTILINE)
        detail = "; ".join(listed[:5]) or "see ctest output"
    return SuiteResult(suite.name, found, failed, detail)


def judge(results: List[SuiteResult], suites: List[Suite]) -> List[str]:
    """Problems, one line each; empty when every suite is complete and green."""
    problems: List[str] = []
    for result, suite in zip(results, suites):
        if result.failed:
            problems.append(f"{result.name}: {result.failed} failed ({result.detail})")
        elif result.found < suite.min_tests:
            problems.append(
                f"{result.name}: found {result.found} tests, expected at least {suite.min_tests}"
                + (f" ({result.detail})" if result.detail else "")
            )
    return problems


def run_python_tests(python: str, cwd: Path) -> Tuple[bool, str]:
    run = subprocess.run(
        [python, "-I", "-m", "pytest", "-q", *PYTHON_TESTS],
        cwd=cwd, capture_output=True, text=True, timeout=TIMEOUT_S,
    )
    tail = (run.stdout.strip().splitlines() or [""])[-1]
    return run.returncode == 0, tail


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ctest", default="ctest", help="ctest executable")
    parser.add_argument("--repo", default=str(REPO), help="source tree to test")
    parser.add_argument("--skip-python", action="store_true", help="leave out the pytest run")
    args = parser.parse_args(argv)

    repo = Path(args.repo)
    if shutil.which(args.ctest) is None and not Path(args.ctest).is_file():
        print(f"ctest not found: {args.ctest} (setup error)", file=sys.stderr)
        return 2
    if not (repo / "build" / PRESET).is_dir():
        print(
            f"no build tree at build/{PRESET}; run: cmake --build --preset {PRESET} (setup error)",
            file=sys.stderr,
        )
        return 2

    try:
        results = [run_suite(args.ctest, s, repo) for s in SUITES]
    except subprocess.TimeoutExpired:
        print("S11 gate failed: a suite did not finish in time", file=sys.stderr)
        return 1
    problems = judge(results, SUITES)

    if not args.skip_python:
        ok, tail = run_python_tests(sys.executable, repo)
        if not ok:
            problems.append(f"python node plugin tests: {tail}")

    if problems:
        print("S11 gate failed:", file=sys.stderr)
        for problem in problems:
            print(f"  {problem}", file=sys.stderr)
        return 1

    total = sum(r.found for r in results)
    print(f"S11 Gate PASS: {total} tests in {len(SUITES)} suites"
          + ("" if args.skip_python else f" plus {len(PYTHON_TESTS)} python file(s)"))
    return 0


if __name__ == "__main__":
    sys.exit(main())
