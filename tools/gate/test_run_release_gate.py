"""Tests for the release gate (chunk 14H)."""
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
import run_release_gate as gate  # noqa: E402

TABLE = """# Final tests

| Item | Where | Why deferred | Run with | Last run |
|---|---|---|---|---|
| `a slow test` | x | y | z | 2026-11-14, linux-release, abc1234: PASS |
| `never run` | x | y | z | never |
| `old pass` | x | y | z | 2026-11-10, linux-release, 4d9f461: PASS |
| `failed` | x | y | z | 2026-11-14, abc1234: FAIL |

Record a result by editing.
"""


def test_the_register_is_parsed_from_its_table():
    rows = gate.parse_register(TABLE)
    assert [r["item"] for r in rows] == ["`a slow test`", "`never run`", "`old pass`", "`failed`"]


def test_an_item_without_a_pass_for_this_commit_fails():
    items = gate.judge_register(gate.parse_register(TABLE), "abc1234def56", allow_stale=False)
    status = {i.name.split(": ")[1]: i.status for i in items}
    assert status["`a slow test`"] == "PASS"
    assert status["`never run`"] == "MISSING"
    assert status["`old pass`"] == "FAIL"  # a pass, but for another commit
    assert status["`failed`"] == "MISSING"
    assert not gate.verdict(items)


def test_stale_passes_can_be_allowed_but_missing_ones_never():
    items = gate.judge_register(gate.parse_register(TABLE), "abc1234def56", allow_stale=True)
    status = {i.name.split(": ")[1]: i.status for i in items}
    assert status["`old pass`"] == "PASS" and status["`never run`"] == "MISSING"


def proc(code, out=""):
    return subprocess.CompletedProcess([], code, stdout=out, stderr="")


def test_skipped_is_visible_and_not_a_failure_but_a_nonzero_exit_is():
    assert gate.judge_process("g", proc(0, "all good")).status == "PASS"
    assert gate.judge_process("g", proc(0, "tools missing: SKIPPED")).status == "SKIPPED"
    assert gate.judge_process("g", proc(1, "broke")).status == "FAIL"
    assert gate.judge_process("g", proc(2, "setup error")).status == "FAIL"
    assert gate.verdict([gate.Item("a", "PASS", ""), gate.Item("b", "SKIPPED", "")])
    assert not gate.verdict([gate.Item("a", "PASS", ""), gate.Item("b", "MISSING", "")])


def test_a_missing_gate_script_fails_the_run(tmp_path):
    subprocess.run(["git", "init", "-q"], cwd=tmp_path, check=True)
    subprocess.run(["git", "-c", "user.name=t", "-c", "user.email=t@t", "commit", "-q", "--allow-empty", "-m", "x"],
                   cwd=tmp_path, check=True)
    report = tmp_path / "r.json"
    code = gate.main(["--repo", str(tmp_path), "--report", str(report), "--only", "gate s00"])
    assert code == 1 and report.is_file()
