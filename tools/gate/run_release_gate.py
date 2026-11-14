#!/usr/bin/env python3
"""v1 release gate (chunk 14H): runs everything that must be green and writes the release report.

Runs, in order: every sprint gate script that exists, the hygiene checks, the licence audit, the
packaging manifest tests, and the register of deferred tests in docs/finalTests.md. Exit 0 only if all
pass. A gate that could not run (missing build, missing tool) is a failure of this gate unless it says
SKIPPED itself, and every SKIPPED item is listed prominently in the report. An item in the register with
no recorded pass for this commit fails the gate.

  run_release_gate.py [--repo DIR] [--report FILE] [--allow-stale] [--only NAME ...]

Exit: 0 pass, 1 failure, 2 setup error. The report is JSON next to a printed summary
(default build/release-report.json, not tracked).
"""
from __future__ import annotations

import argparse
import json
import re
import subprocess
import sys
from pathlib import Path
from typing import Dict, List, NamedTuple, Optional

REPO = Path(__file__).resolve().parents[2]

SPRINT_GATES = [f"tools/gate/run_s{n:02d}_gate.py" for n in (0, 1, 3, 4, 5, 6, 7, 8, 9, 10, 11, 13)] + [
    "tools/gate/run_s15_gate.py"]
CHECKS = [
    ("documentation links", ["tools/hygiene/check_doc_links.py"]),
    ("network calls", ["tools/hygiene/check_network_calls.py"]),
    ("licence audit", ["tools/legal/audit_licences.py"]),
    ("packaging manifests", ["-m", "pytest", "-q", "tests/packaging"]),
]
TIMEOUT_S = 7200


class Item(NamedTuple):
    name: str
    status: str  # PASS, FAIL, SKIPPED, MISSING
    detail: str


def run_script(repo: Path, args: List[str], timeout: int = TIMEOUT_S) -> subprocess.CompletedProcess:
    return subprocess.run([sys.executable, "-I", *args] if args and args[0] == "-m" else [sys.executable, *args],
                          cwd=repo, capture_output=True, text=True, timeout=timeout)


def judge_process(name: str, proc: subprocess.CompletedProcess) -> Item:
    text = (proc.stdout + proc.stderr).strip()
    tail = (text.splitlines() or [""])[-1][:200]
    if proc.returncode == 0:
        # A script that passes by skipping everything says so; keep that visible.
        if re.search(r"\bSKIPPED\b", text):
            return Item(name, "SKIPPED", tail)
        return Item(name, "PASS", tail)
    return Item(name, "FAIL", f"exit {proc.returncode}: {tail}")


def parse_register(text: str) -> List[Dict[str, str]]:
    """Rows of the register table in docs/finalTests.md: item, last run."""
    rows = []
    in_table = False
    for line in text.splitlines():
        if line.startswith("| Item |"):
            in_table = True
            continue
        if in_table and line.startswith("|---"):
            continue
        if in_table and line.startswith("|"):
            cells = [c.strip() for c in line.strip().strip("|").split("|")]
            if len(cells) >= 2:
                rows.append({"item": cells[0], "last_run": cells[-1]})
        elif in_table and not line.strip():
            break
    return rows


def judge_register(rows: List[Dict[str, str]], head: str, allow_stale: bool) -> List[Item]:
    items = []
    for row in rows:
        cell = row["last_run"]
        passed = re.search(r"\bPASS\b", cell) is not None and not re.search(r"\bFAIL", cell)
        hashes = re.findall(r"\b[0-9a-f]{7,40}\b", cell)
        current = any(head.startswith(h) or h.startswith(head) for h in hashes)
        name = "recorded run: " + row["item"][:70]
        if not passed:
            items.append(Item(name, "MISSING", f"no recorded pass ({cell[:80] or 'empty'})"))
        elif not current and not allow_stale:
            items.append(Item(name, "FAIL", f"the recorded pass is not for this commit {head}: {cell[:80]}"))
        else:
            items.append(Item(name, "PASS", cell[:80]))
    return items


def verdict(items: List[Item]) -> bool:
    return all(i.status in ("PASS", "SKIPPED") for i in items)


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--repo", default=str(REPO))
    ap.add_argument("--report", default=None)
    ap.add_argument("--allow-stale", action="store_true", help="accept recorded passes from earlier commits")
    ap.add_argument("--only", nargs="*", help="run only items whose name contains one of these")
    args = ap.parse_args(argv)
    repo = Path(args.repo)
    head = subprocess.run(["git", "rev-parse", "--short=12", "HEAD"], cwd=repo, capture_output=True, text=True).stdout.strip()
    if not head:
        print("not a git checkout (setup error)", file=sys.stderr)
        return 2

    def wanted(name: str) -> bool:
        return not args.only or any(o in name for o in args.only)

    items: List[Item] = []
    for gate in SPRINT_GATES:
        name = "gate " + Path(gate).stem.replace("run_", "")
        if not wanted(name):
            continue
        if not (repo / gate).is_file():
            items.append(Item(name, "MISSING", f"{gate} does not exist"))
            continue
        items.append(judge_process(name, run_script(repo, [gate])))
    for name, cmd in CHECKS:
        if wanted(name):
            items.append(judge_process(name, run_script(repo, cmd)))
    register = repo / "docs" / "finalTests.md"
    if wanted("recorded run"):
        if register.is_file():
            items += judge_register(parse_register(register.read_text(encoding="utf-8")), head, args.allow_stale)
        else:
            items.append(Item("deferred test register", "MISSING", "docs/finalTests.md does not exist"))

    ok = verdict(items)
    report = {"commit": head, "pass": ok, "items": [i._asdict() for i in items]}
    path = Path(args.report) if args.report else repo / "build" / "release-report.json"
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(report, indent=2), encoding="utf-8")

    width = max((len(i.name) for i in items), default=10)
    for i in items:
        print(f"{i.status:8s} {i.name.ljust(width)}  {i.detail}")
    skipped = [i for i in items if i.status == "SKIPPED"]
    if skipped:
        print(f"\n*** {len(skipped)} item(s) SKIPPED, not verified: " + ", ".join(i.name for i in skipped))
    print(f"\nRelease gate {'PASS' if ok else 'FAIL'} for {head}; report in {path}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
