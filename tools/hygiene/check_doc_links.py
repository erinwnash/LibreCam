#!/usr/bin/env python3
"""Check the links between tracked Markdown files (chunks 12N, 14D, 14E).

For every `[text](target)` and `[label]: target` in a tracked .md file outside code, a relative
target must exist in the repository (a file or a folder), and a `#anchor` on a Markdown target must
match a heading there (GitHub's slug rules). Web links, mail links and bare anchors to the same
file are checked only for the anchor; nothing is fetched from the network.

Usage: check_doc_links.py [--root DIR] [--skip GLOB ...] [PATH ...]
  With PATHs, only those files are checked (links in them may point anywhere in the repository).
Exit: 0 all links resolve, 1 broken links (path:line: target), 2 usage / git error.
"""
import argparse
import fnmatch
import re
import subprocess
import sys
from pathlib import Path
from urllib.parse import unquote

INLINE = re.compile(r"(?<!\!)\[(?:[^\]\\]|\\.)*\]\(\s*<?([^)\s>]+)>?(?:\s+\"[^\"]*\")?\s*\)")
IMAGE = re.compile(r"!\[(?:[^\]\\]|\\.)*\]\(\s*<?([^)\s>]+)>?(?:\s+\"[^\"]*\")?\s*\)")
REFERENCE = re.compile(r"^\s{0,3}\[[^\]]+\]:\s*<?(\S+?)>?(?:\s+\"[^\"]*\")?\s*$")
HEADING = re.compile(r"^\s{0,3}(#{1,6})\s+(.*?)\s*#*\s*$")
FENCE = re.compile(r"^\s{0,3}(```|~~~)")
INLINE_CODE = re.compile(r"`[^`\n]*`")
EXTERNAL = re.compile(r"^(?:[a-zA-Z][a-zA-Z0-9+.-]*:|//)")


def slug(heading):
    """GitHub's anchor for a heading: lower case, punctuation dropped, spaces to hyphens."""
    text = re.sub(r"`([^`]*)`", r"\1", heading)
    text = re.sub(r"\[([^\]]*)\]\([^)]*\)", r"\1", text)
    text = re.sub(r"(?<!\w)_(.+?)_(?!\w)", r"\1", text)  # _emphasis_, but not snake_case
    text = re.sub(r"[*~]", "", text).strip().lower()
    text = re.sub(r"[^\w\- ]", "", text, flags=re.UNICODE)
    return text.replace(" ", "-")


def anchors_of(text):
    """The set of anchors a Markdown file offers, with GitHub's -1, -2 suffixes for repeats."""
    seen = {}
    out = set()
    in_fence = False
    for line in text.splitlines():
        if FENCE.match(line):
            in_fence = not in_fence
            continue
        if in_fence:
            continue
        m = HEADING.match(line)
        if m:
            base = slug(m.group(2))
            n = seen.get(base, 0)
            out.add(base if n == 0 else f"{base}-{n}")
            seen[base] = n + 1
    return out


def links_in(text):
    """(line number, target) for every link outside code."""
    found = []
    in_fence = False
    for number, line in enumerate(text.splitlines(), 1):
        if FENCE.match(line):
            in_fence = not in_fence
            continue
        if in_fence:
            continue
        stripped = INLINE_CODE.sub("", line)
        for rx in (INLINE, IMAGE):
            found += [(number, m.group(1)) for m in rx.finditer(stripped)]
        ref = REFERENCE.match(stripped)
        if ref:
            found.append((number, ref.group(1)))
    return found


def tracked(root):
    run = subprocess.run(["git", "-C", str(root), "ls-files", "-z"], capture_output=True)
    if run.returncode != 0:
        raise RuntimeError(run.stderr.decode("utf-8", "replace").strip() or "git ls-files failed")
    return [f for f in run.stdout.decode("utf-8").split("\0") if f]


def check(root, files, universe, skip):
    """[(file, line, target, reason)] for every broken link in `files`."""
    root = Path(root)
    known = set(universe)
    folders = {str(Path(f).parent.as_posix()) for f in universe}
    for f in list(folders):  # every ancestor folder counts
        for parent in Path(f).parents:
            folders.add(parent.as_posix())
    cache = {}
    broken = []
    for rel in files:
        if not rel.endswith(".md") or any(fnmatch.fnmatch(rel, g) for g in skip):
            continue
        try:
            text = (root / rel).read_text(encoding="utf-8")
        except (OSError, UnicodeDecodeError):
            continue
        for number, target in links_in(text):
            if EXTERNAL.match(target):
                continue
            path_part, _, anchor = target.partition("#")
            path_part = unquote(path_part)
            if path_part == "":
                resolved = rel
            else:
                base = Path(rel).parent
                joined = (base / path_part) if not path_part.startswith("/") else Path(path_part[1:])
                parts = []
                for p in joined.parts:
                    if p == "..":
                        if not parts:
                            parts = None
                            break
                        parts.pop()
                    elif p != ".":
                        parts.append(p)
                if parts is None:
                    broken.append((rel, number, target, "points outside the repository"))
                    continue
                resolved = "/".join(parts)
                if resolved not in known and resolved.rstrip("/") not in folders and resolved != "":
                    broken.append((rel, number, target, "no such file"))
                    continue
            if anchor and resolved.endswith(".md") and resolved in known:
                if resolved not in cache:
                    cache[resolved] = anchors_of((root / resolved).read_text(encoding="utf-8"))
                if unquote(anchor).lower() not in cache[resolved]:
                    broken.append((rel, number, target, f"no heading '#{anchor}' in {resolved}"))
    return broken


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("paths", nargs="*")
    parser.add_argument("--root", type=Path, default=Path(__file__).resolve().parents[2])
    parser.add_argument("--skip", action="append", default=[], metavar="GLOB")
    args = parser.parse_args(argv)
    try:
        universe = tracked(args.root)
    except RuntimeError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2
    files = [p for p in args.paths] if args.paths else universe
    broken = check(args.root, files, universe, args.skip)
    for rel, number, target, reason in broken:
        print(f"{rel}:{number}: {target} - {reason}", file=sys.stderr)
    if broken:
        print(f"doc links: FAILED - {len(broken)} broken link(s)", file=sys.stderr)
        return 1
    print("doc links: OK")
    return 0


if __name__ == "__main__":
    sys.exit(main())
