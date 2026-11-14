#!/usr/bin/env python3
"""S15 gate: exporters and the OFX plugin (chunk 15F). It is also the gate of the old S12 sprint.

1. Runs the exporter and OFX suites from a built tree (each must exist, hold its minimum number of
   tests and pass). The OFX render-against-STMap comparison (1e-3) is one of them.
2. Has the test binary write every exporter's files for one fixed scene (hidden test `[.s15_dump]`,
   env LIBRECAM_S15_OUT) and re-reads them with the independent readers in tools/gate/readers/, which
   use none of our code. Each row states its tolerance and the measured error.

A reader that cannot run (the USD library, an Alembic tool or an application is not installed) prints
SKIPPED with the reason. A gate that passes by skipping everything proves nothing, so the SKIPPED rows
and their count are printed last, and `--max-skipped N` turns too many skips into a failure (the
release gate, 14H, chooses N).

Exit: 0 pass, 1 gate failure, 2 setup error.
"""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
from typing import List, Optional

HERE = Path(__file__).parent
sys.path.insert(0, str(HERE))
import run_s11_gate as base  # noqa: E402  the suite runner is shared
from readers import apps, plain, yup  # noqa: E402
from readers.common import Check  # noqa: E402

REPO = base.REPO

SUITES: List[base.Suite] = [
    base.Suite("exporters", r"^(exporter|json_csv|dcc|usd|alembic|nuke|lens_export):", 40),
    base.Suite("OFX render and plugin", r"^ofx", 11),
]
PYTHON_TESTS = ["tools/gate/test_usd_reader_check.py", "tools/ofx/test_check_bundle.py"]


def find_test_binary(repo: Path) -> Optional[Path]:
    override = os.environ.get("LIBRECAM_TESTS")
    if override:
        return Path(override)
    for preset in (base.PRESET, "linux-release", "windows-release", "windows-debug"):
        for name in ("librecam_tests", "librecam_tests.exe"):
            for sub in ("tests", "tests/Release", "tests/Debug"):
                p = repo / "build" / preset / sub / name
                if p.is_file():
                    return p
    return None


def dump_scene(binary: Path, out: Path) -> Optional[str]:
    """Writes the files and truth.json into `out`; returns an error text or None."""
    env = dict(os.environ, LIBRECAM_S15_OUT=str(out))
    run = subprocess.run([str(binary), "[.s15_dump]"], env=env, capture_output=True, text=True, timeout=600)
    if run.returncode != 0 or not (out / "truth.json").is_file():
        return "the dump test failed: " + (run.stdout + run.stderr).strip()[-300:]
    return None


def run_readers(folder: Path) -> List[Check]:
    truth = json.loads((folder / "truth.json").read_text(encoding="utf-8"))
    checks = [plain.check_json(folder, truth), plain.check_csv(folder, truth), plain.check_chan(folder, truth),
              yup.check_usd(folder, truth), yup.check_nuke(folder, truth), apps.check_alembic(folder, truth)]
    checks += apps.check_scripts(folder, truth)
    return checks


def judge_checks(checks: List[Check], max_skipped: Optional[int]) -> List[str]:
    problems = [f"{c.name}: measured {c.measured:.3g} > tolerance {c.tolerance:.3g} ({c.detail})"
                for c in checks if c.status == "FAIL"]
    skipped = [c for c in checks if c.status == "SKIPPED"]
    if max_skipped is not None and len(skipped) > max_skipped:
        problems.append(f"{len(skipped)} readers were SKIPPED (at most {max_skipped} allowed)")
    return problems


def print_table(checks: List[Check]) -> None:
    ran = [c for c in checks if c.status != "SKIPPED"]
    for c in ran:
        print(f"{c.status:7} {c.name:8} tolerance {c.tolerance:.1e}  measured {c.measured:.2e}  {c.detail}")
    skipped = [c for c in checks if c.status == "SKIPPED"]
    for c in skipped:
        print(f"SKIPPED {c.name:8} {c.detail}")
    print(f"SKIPPED: {len(skipped)} of {len(checks)} readers")


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ctest", default="ctest")
    parser.add_argument("--repo", default=str(REPO))
    parser.add_argument("--skip-python", action="store_true")
    parser.add_argument("--max-skipped", type=int, default=None)
    args = parser.parse_args(argv)

    repo = Path(args.repo)
    if shutil.which(args.ctest) is None and not Path(args.ctest).is_file():
        print(f"ctest not found: {args.ctest} (setup error)", file=sys.stderr)
        return 2
    binary = find_test_binary(repo)
    if binary is None:
        print("no librecam_tests binary found; build it first (setup error)", file=sys.stderr)
        return 2
    try:
        results = [base.run_suite(args.ctest, s, repo) for s in SUITES]
    except subprocess.TimeoutExpired:
        print("S15 gate failed: a suite did not finish in time", file=sys.stderr)
        return 1
    problems = base.judge(results, SUITES)
    if not args.skip_python:
        base.PYTHON_TESTS = PYTHON_TESTS
        ok, tail = base.run_python_tests(sys.executable, repo)
        if not ok:
            problems.append(f"python tests: {tail}")
    with tempfile.TemporaryDirectory() as tmp:
        err = dump_scene(binary, Path(tmp))
        if err:
            problems.append(err)
            checks: List[Check] = []
        else:
            checks = run_readers(Path(tmp))
    problems += judge_checks(checks, args.max_skipped)
    if problems:
        print("S15 gate failed:", file=sys.stderr)
        for p in problems:
            print(f"  {p}", file=sys.stderr)
    else:
        print(f"S15 Gate PASS: {sum(r.found for r in results)} tests in {len(SUITES)} suites; "
              f"{sum(c.status == 'PASS' for c in checks)} readers agree with the truth")
    print_table(checks)
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
