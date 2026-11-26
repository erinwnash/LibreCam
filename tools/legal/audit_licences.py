#!/usr/bin/env python3
"""Audit third-party licences (chunk 14C).

Reads THIRD_PARTY_NOTICES.md and vcpkg.json and checks that

  * every library has a licence this project may use: permissive licences pass; GPL, AGPL, SSPL,
    non-commercial terms and anything the audit cannot classify fail;
  * every weak-copyleft entry (LGPL, MPL, EPL, CDDL) has an owner approval line in the "Licence
    decisions" table, because the project's rule is to flag and ask for those;
  * every dependency in vcpkg.json appears in the notices, so nothing ships unrecorded.

A licence field with alternatives ("Apache-2.0 OR MIT") is judged by the most permissive one the
project can choose. A field naming several licences for different parts ("Apache-2.0, with bundled
BSD-3-Clause") takes the most restrictive of them. Words that are not licence names are read as
prose. Text in parentheses or after a semicolon is commentary and is not classified, but a banned
word there still fails: "MIT (links GPL code)" is refused until a person looks. A field with no
recognisable licence name is unknown and fails.

Usage: audit_licences.py [--notices FILE] [--vcpkg FILE] [--list]
Exit: 0 clean, 1 findings, 2 unreadable input.
"""
import argparse
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
PERMISSIVE = "permissive"
WEAK = "weak-copyleft"
BANNED = "banned"
UNKNOWN = "unknown"

_PERMISSIVE = re.compile(
    r"\b(mit|bsd(?:-[0-9a-z]+)*|apache(?:-2\.0)?|isc|zlib|bsl-1\.0|boost|cc0(?:-1\.0)?|"
    r"public domain|unlicense|0bsd|ofl(?:-1\.1)?|libpng|ijg|python-2\.0|psf|hpnd|curl|blessing|"
    r"khronos|ftl|cc-by(?:-4\.0)?|odc-by)\b",
    re.IGNORECASE,
)
_WEAK = re.compile(r"\b(lgpl(?:-[0-9.]+)?(?:-or-later)?|mpl(?:-[0-9.]+)?|epl(?:-[0-9.]+)?|"
                   r"cddl(?:-[0-9.]+)?|cpl)\b", re.IGNORECASE)
# Plain GPL/AGPL (not the L in LGPL), SSPL, and non-commercial / no-derivatives terms.
_BANNED = re.compile(
    r"(?<![a-z])(a?gpl(?:-[0-9.]+)?(?:-only|-or-later|\+)?|sspl(?:-[0-9.]+)?|busl|commons clause|"
    r"cc-by-nc\S*|cc-by-nd\S*|cc-by-sa\S*|odbl|non-?commercial|proprietary)\b",
    re.IGNORECASE,
)
_LGPL = re.compile(r"\blgpl", re.IGNORECASE)


def _strip_markup(text):
    return re.sub(r"[*_`]", "", text)


def _banned_in(text):
    """The banned licence word in `text`, or ''. LGPL is weak copyleft, not GPL."""
    hit = _BANNED.search(re.sub(r"\blgpl[-0-9.a-z+]*", "", text, flags=re.IGNORECASE))
    return hit.group(0) if hit else ""


def _split_commentary(field):
    """(licence part, commentary): parentheses and anything after ';' are commentary."""
    field = _strip_markup(field)
    main = re.sub(r"\([^)]*\)", " ", field.split(";")[0])
    commentary = " ".join(re.findall(r"\(([^)]*)\)", field) + field.split(";")[1:])
    return main, commentary


def classify(field):
    """(class, detail) for a licence field."""
    main, commentary = _split_commentary(field)
    if not main.strip():
        return UNKNOWN, "no licence given"
    if _banned_in(commentary):  # a banned word in the commentary fails until a person looks
        return BANNED, _banned_in(commentary)
    rank = {PERMISSIVE: 0, WEAK: 1, UNKNOWN: 2, BANNED: 3}
    best = None
    for alt in re.split(r"\s+OR\s+", main):
        # Every licence the alternative names must be acceptable; other words are prose.
        classes = []
        if _banned_in(alt):
            classes.append(BANNED)
        if _WEAK.search(alt):
            classes.append(WEAK)
        if _PERMISSIVE.search(alt):
            classes.append(PERMISSIVE)
        worst = max(classes, key=lambda c: rank[c]) if classes else UNKNOWN
        if best is None or rank[worst] < rank[best]:
            best = worst
    return best, (_banned_in(main) if best == BANNED else main.strip())


def _table_rows(text, heading_pattern=None):
    """Rows (list of cells) of the markdown tables; `heading_pattern` limits to one section."""
    rows = []
    in_section = heading_pattern is None
    for line in text.splitlines():
        if line.startswith("#"):
            in_section = heading_pattern is None or bool(re.search(heading_pattern, line, re.I))
            continue
        if in_section and line.startswith("|"):
            cells = [c.strip() for c in line.strip().strip("|").split("|")]
            if all(re.fullmatch(r":?-{3,}:?", c) for c in cells if c):
                continue
            rows.append(cells)
    return rows


def parse_notices(text):
    """({name: (version, licence)}, [decision rows]) from THIRD_PARTY_NOTICES.md."""
    libs = {}
    decisions = []
    for cells in _table_rows(text):
        if len(cells) >= 5 and cells[0].lower() != "name":
            libs[cells[0]] = (cells[1], cells[2])
    for cells in _table_rows(text, r"licence decisions"):
        if len(cells) == 2 and cells[0].lower() != "item":
            decisions.append(cells)
    return libs, decisions


def _norm(name):
    return re.sub(r"[^a-z0-9]", "", name.lower())


def has_approval(name, decisions):
    """A decision row that names the library and says approved / allowed, not refused."""
    key = _norm(name)
    first_word = _norm(re.split(r"[\s(/,]", name.strip())[0]) if name.strip() else ""
    for item, decision in decisions:
        names_it = key in _norm(item) or (len(first_word) >= 3 and first_word in _norm(item))
        if names_it and re.search(r"\bapproved?\b|\bacceptable\b|\bfine\b", decision, re.I) \
                and not re.search(r"\bnot (used|approved)\b|\bdropped\b|\brejected\b", decision, re.I):
            return True
    return False


def vcpkg_names(path):
    data = json.loads(Path(path).read_text("utf-8"))
    names = []
    for dep in data.get("dependencies", []):
        names.append(dep if isinstance(dep, str) else dep.get("name", ""))
    return [n for n in names if n]


def recorded(vcpkg_name, notice_names):
    stem = _norm(re.sub(r"\d+$", "", vcpkg_name))
    return any(_norm(n).startswith(stem) or stem.startswith(_norm(n)) for n in notice_names if _norm(n))


def audit(notices_text, dependencies):
    """List of finding strings."""
    findings = []
    libs, decisions = parse_notices(notices_text)
    if not libs:
        return ["THIRD_PARTY_NOTICES.md lists no libraries"]
    for name, (_version, licence) in libs.items():
        klass, detail = classify(licence)
        if klass == BANNED:
            findings.append(f"{name}: licence '{detail}' is not allowed")
        elif klass == UNKNOWN and not has_approval(name, decisions):
            findings.append(f"{name}: licence not recognised ({licence[:60]!r}); record a licence "
                            "this audit can classify, or ask for sign-off")
        elif klass == WEAK and not has_approval(name, decisions):
            findings.append(f"{name}: weak-copyleft licence with no owner approval line in the "
                            "Licence decisions table")
    for dep in dependencies:
        if not recorded(dep, libs):
            findings.append(f"{dep}: in vcpkg.json but not in THIRD_PARTY_NOTICES.md")
    return findings


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--notices", type=Path, default=ROOT / "THIRD_PARTY_NOTICES.md")
    parser.add_argument("--vcpkg", type=Path, default=ROOT / "vcpkg.json")
    parser.add_argument("--list", action="store_true", help="print every library and its class")
    args = parser.parse_args(argv)
    try:
        text = args.notices.read_text("utf-8")
        deps = vcpkg_names(args.vcpkg) if args.vcpkg.exists() else []
    except (OSError, ValueError) as exc:
        print(f"cannot read input: {exc}", file=sys.stderr)
        return 2
    if args.list:
        libs, decisions = parse_notices(text)
        for name, (version, licence) in libs.items():
            klass, _ = classify(licence)
            note = " (approved)" if klass == WEAK and has_approval(name, decisions) else ""
            print(f"{klass:14} {name} {version}{note}")
    findings = audit(text, deps)
    for finding in findings:
        print(finding, file=sys.stderr)
    if findings:
        print(f"licence audit: FAILED - {len(findings)} finding(s)", file=sys.stderr)
        return 1
    print("licence audit: OK")
    return 0


if __name__ == "__main__":
    sys.exit(main())
