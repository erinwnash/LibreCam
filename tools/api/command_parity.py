#!/usr/bin/env python3
"""GUI command and Python API parity (chunk 12J).

Every GUI action is a registered command (src/app/commands/command_registry.cpp), and the rule is
that the GUI has no capability the Python API lacks. This tool keeps a ledger of that rule:
docs/api/command_parity.json lists each GUI command with the Python function that does the same
job, or null for a gap. It cannot make the gaps disappear; it makes them visible and stops new ones
appearing unrecorded:

  * a command in the source that the ledger does not list fails the check, so adding a GUI command
    means deciding, in the same commit, whether Python has it;
  * a command in the ledger that no longer exists fails (stale);
  * a Session method is written "Session.name" and must be declared on class Session in the stubs
  * a Python name the ledger claims must be a function the module defines (src/python/module.cpp)
    and the stub file declares (src/python/librecam.pyi);
  * the stub file declares exactly the functions the module defines, with the same argument names.

Usage: command_parity.py [--update] [--report]
  --update  add new commands to the ledger as gaps, drop stale ones, rewrite the coverage line in
            docs/api/python.md
  --report  print the commands that have no Python equivalent
Exit: 0 consistent, 1 findings, 2 unreadable input.
"""
import argparse
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
REGISTRY = ROOT / "src" / "app" / "commands" / "command_registry.cpp"
MODULE = ROOT / "src" / "python" / "module.cpp"
STUBS = ROOT / "src" / "python" / "librecam.pyi"
LEDGER = ROOT / "docs" / "api" / "command_parity.json"
DOC = ROOT / "docs" / "api" / "python.md"

COMMAND = re.compile(r'register_command\(\s*Command\{\s*"([a-z0-9_]+(?:\.[a-z0-9_]+)+)"')
DEF = re.compile(r'\bm\.def\(\s*"([A-Za-z_]\w*)"')
ARG = re.compile(r'nb::arg\("(\w+)"\)')
STUB_DEF = re.compile(r"^def\s+(\w+)\s*\(([^)]*)\)", re.MULTILINE | re.DOTALL)
COVERAGE_MARK = re.compile(r"<!-- parity: (\d+)/(\d+) -->")


def gui_commands(text):
    """Command ids in the order the registry defines them."""
    seen = []
    for cid in COMMAND.findall(text):
        if cid not in seen:
            seen.append(cid)
    return seen


def module_functions(text):
    """{name: [argument names]} for each m.def in the module source."""
    out = {}
    for match in DEF.finditer(text):
        # The definition runs to the next m.def or the end of the module body.
        nxt = DEF.search(text, match.end())
        body = text[match.start():nxt.start() if nxt else len(text)]
        out[match.group(1)] = ARG.findall(body)
    return out


def stub_functions(text):
    """{name: [argument names]} for each `def` in the stub file."""
    out = {}
    for name, params in STUB_DEF.findall(text):
        args = []
        for part in params.split(","):
            part = part.strip()
            if not part or part == "*":
                continue
            args.append(re.split(r"[:=\s]", part, maxsplit=1)[0])
        out[name] = args
    return out


SESSION_CLASS = re.compile(r"^class Session.*?(?=^\S)", re.MULTILINE | re.DOTALL)
SESSION_DEF = re.compile(r"^\s+def\s+(\w+)\s*\(", re.MULTILINE)


def session_methods(stub_text):
    """Method names the stub file declares on class Session (the GUI's own facade)."""
    block = SESSION_CLASS.search(stub_text + "\nend")
    return set(SESSION_DEF.findall(block.group(0))) if block else set()


def check(commands, ledger, module, stubs, session=frozenset()):
    """Finding strings; empty when the ledger, the module and the stubs agree."""
    findings = []
    listed = ledger.get("commands", {})
    for cid in commands:
        if cid not in listed:
            findings.append(f"{cid}: GUI command is not in the parity ledger; add it with its "
                            "Python equivalent, or null if there is none yet")
    for cid in listed:
        if cid not in commands:
            findings.append(f"{cid}: in the ledger but no longer a GUI command")
    for cid, entry in listed.items():
        py = entry.get("python") if isinstance(entry, dict) else None
        if py is not None and py.startswith("Session."):
            if py[len("Session."):] not in session:
                findings.append(f"{cid}: claims '{py}', which the stubs do not declare on Session")
            continue
        if py is not None and py not in module:
            findings.append(f"{cid}: claims Python function '{py}', which the module does not define")
        if py is not None and py not in stubs:
            findings.append(f"{cid}: claims Python function '{py}', which the stubs do not declare")
    for name, args in module.items():
        if name not in stubs:
            findings.append(f"stubs: '{name}' is defined by the module but not declared")
        elif args and stubs[name][: len(args)] != args:
            findings.append(f"stubs: '{name}' takes {args} in the module but {stubs[name]} in the stubs")
    for name in stubs:
        if name not in module:
            findings.append(f"stubs: '{name}' is declared but the module does not define it")
    return findings


def coverage(ledger, commands):
    listed = ledger.get("commands", {})
    have = sum(1 for c in commands if isinstance(listed.get(c), dict) and listed[c].get("python"))
    return have, len(commands)


def updated_ledger(ledger, commands):
    old = ledger.get("commands", {})
    new = {}
    for cid in commands:
        entry = old.get(cid)
        new[cid] = entry if isinstance(entry, dict) else {"python": None}
    return {"schema_version": "0.1", "commands": new}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--update", action="store_true")
    parser.add_argument("--report", action="store_true")
    args = parser.parse_args(argv)
    try:
        commands = gui_commands(REGISTRY.read_text("utf-8"))
        module = module_functions(MODULE.read_text("utf-8"))
        stubs = stub_functions(STUBS.read_text("utf-8"))
        ledger = json.loads(LEDGER.read_text("utf-8")) if LEDGER.exists() else {"commands": {}}
    except (OSError, ValueError) as exc:
        print(f"cannot read input: {exc}", file=sys.stderr)
        return 2

    if args.update:
        ledger = updated_ledger(ledger, commands)
        LEDGER.parent.mkdir(parents=True, exist_ok=True)
        LEDGER.write_text(json.dumps(ledger, indent=2, sort_keys=False) + "\n", encoding="utf-8")
        have, total = coverage(ledger, commands)
        if DOC.exists():
            text = DOC.read_text("utf-8")
            DOC.write_text(COVERAGE_MARK.sub(f"<!-- parity: {have}/{total} -->", text),
                           encoding="utf-8")

    findings = check(commands, ledger, module, stubs, session_methods(STUBS.read_text("utf-8")))
    have, total = coverage(ledger, commands)
    if args.report:
        for cid in commands:
            if not ledger.get("commands", {}).get(cid, {}).get("python"):
                print(f"gap  {cid}")
    for finding in findings:
        print(finding, file=sys.stderr)
    print(f"python parity: {have} of {total} GUI commands have a Python equivalent")
    return 1 if findings else 0


if __name__ == "__main__":
    sys.exit(main())
