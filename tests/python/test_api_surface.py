"""The Python API surface and its parity with the GUI (chunk 12J).

The module needs nanobind and a Release build, so these tests read the sources instead of importing
it: the parity ledger must list every GUI command, the stubs must match the module's definitions,
and the numbers in the docs must be the real ones. If the built module is installed, its functions
are checked against the stubs too.
"""
import json
import re
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "tools" / "api"))
import command_parity as cp  # noqa: E402


@pytest.fixture(scope="module")
def commands():
    return cp.gui_commands(cp.REGISTRY.read_text("utf-8"))


@pytest.fixture(scope="module")
def ledger():
    return json.loads(cp.LEDGER.read_text("utf-8"))


@pytest.fixture(scope="module")
def module_defs():
    return cp.module_functions(cp.MODULE.read_text("utf-8"))


@pytest.fixture(scope="module")
def stub_defs():
    return cp.stub_functions(cp.STUBS.read_text("utf-8"))


def test_the_registry_has_commands(commands):
    assert len(commands) > 40
    assert len(set(commands)) == len(commands)
    assert all("." in c for c in commands)


def test_every_gui_command_is_in_the_ledger(commands, ledger):
    missing = [c for c in commands if c not in ledger["commands"]]
    assert not missing, (
        f"GUI commands with no entry in docs/api/command_parity.json: {missing}. Decide whether "
        "Python has an equivalent and record it (run tools/api/command_parity.py --update)."
    )


def test_the_ledger_has_no_stale_commands(commands, ledger):
    stale = [c for c in ledger["commands"] if c not in commands]
    assert not stale, f"ledger entries for commands that no longer exist: {stale}"


def test_ledger_entries_are_well_formed(ledger):
    assert ledger["schema_version"] == "0.1"
    for cid, entry in ledger["commands"].items():
        assert isinstance(entry, dict) and "python" in entry, cid
        assert entry["python"] is None or isinstance(entry["python"], str), cid


def test_claimed_python_functions_exist(ledger, module_defs, stub_defs):
    for cid, entry in ledger["commands"].items():
        if entry["python"] is not None and entry["python"].startswith("Session."):
            assert entry["python"][len("Session."):] in cp.session_methods(cp.STUBS.read_text("utf-8")), cid
        elif entry["python"] is not None:
            assert entry["python"] in module_defs, f"{cid} -> {entry['python']} is not in module.cpp"
            assert entry["python"] in stub_defs, f"{cid} -> {entry['python']} is not in the stubs"


def test_the_stubs_match_the_module(module_defs, stub_defs):
    assert set(stub_defs) == set(module_defs)
    for name, args in module_defs.items():
        assert stub_defs[name][: len(args)] == args, name


def test_the_full_check_is_clean(commands, ledger, module_defs, stub_defs):
    session = cp.session_methods(cp.STUBS.read_text("utf-8"))
    assert cp.check(commands, ledger, module_defs, stub_defs, session) == []


def test_the_documented_coverage_is_the_real_coverage(commands, ledger):
    have, total = cp.coverage(ledger, commands)
    text = cp.DOC.read_text("utf-8")
    match = cp.COVERAGE_MARK.search(text)
    assert match, "docs/api/python.md lost its coverage marker"
    assert (int(match.group(1)), int(match.group(2))) == (have, total), (
        "docs/api/python.md is out of date; run tools/api/command_parity.py --update"
    )


def test_the_doc_lists_every_module_function(module_defs):
    text = cp.DOC.read_text("utf-8")
    for name in module_defs:
        assert f"`{name}(" in text, f"docs/api/python.md does not describe {name}"


def test_the_check_catches_drift(commands, ledger, module_defs, stub_defs):
    # A new GUI command that nobody recorded.
    assert cp.check(commands + ["new.command"], ledger, module_defs, stub_defs)
    # A ledger claim the module cannot back.
    lying = json.loads(json.dumps(ledger))
    lying["commands"]["file.new"]["python"] = "does_not_exist"
    assert cp.check(commands, lying, module_defs, stub_defs)
    # A stub with the wrong arguments.
    wrong = dict(stub_defs, solve=["something_else"])
    assert cp.check(commands, ledger, module_defs, wrong)
    # A stale entry.
    stale = json.loads(json.dumps(ledger))
    stale["commands"]["gone.command"] = {"python": None}
    assert cp.check(commands, stale, module_defs, stub_defs)


def test_update_adds_gaps_and_keeps_claims(commands, ledger):
    old = {"commands": {"file.new": {"python": "solve"}, "stale.one": {"python": None}}}
    new = cp.updated_ledger(old, commands)
    assert new["commands"]["file.new"] == {"python": "solve"}
    assert "stale.one" not in new["commands"]
    assert new["commands"]["file.open"] == {"python": None}
    assert list(new["commands"]) == commands


def test_the_parser_reads_definitions():
    source = '''
      m.def("one", []() {}, nb::arg("a"), nb::arg("b") = 1);
      m.def("two", []() {});
    '''
    assert cp.module_functions(source) == {"one": ["a", "b"], "two": []}
    stubs = "def one(a: int, b: int = 1) -> None: ...\ndef two() -> None: ...\n"
    assert cp.stub_functions(stubs) == {"one": ["a", "b"], "two": []}


def test_the_built_module_matches_the_stubs_when_present(stub_defs):
    librecam = pytest.importorskip("librecam")
    if not hasattr(librecam, "solve"):  # a different 'librecam' (a test double) is not ours
        pytest.skip("librecam is not the built module")
    for name in stub_defs:
        assert hasattr(librecam, name), name
