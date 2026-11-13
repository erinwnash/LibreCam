"""Turn a failed shot into a regression case (chunk 13J).

Takes a project file of a shot the solver got wrong, removes everything that identifies a person,
a machine or a place on disk, and files it under tests/regress/cases/<id>/ with a manifest entry:

  project.json   the input the solver is given: camera, tracks and trackers, without any result
  truth.json     the poses and points to compare with (see --truth / --reference)
  case.json      what failed, how it is judged, and a hash of the input

By default paths and metadata are stripped: the project's provenance block and every unknown
field ("extra") are dropped, tracker names are replaced by their ids, and what is left is scanned
for file paths, home directories and e-mail addresses. If any remain the case is refused and the
offending fields are listed; nothing is written. --keep-metadata keeps provenance and unknown
fields but does not switch off that scan.

Truth. A synthetic or surveyed shot has a real truth: pass it with --truth FILE (a project holding
the poses and points). A field failure has none: --reference takes the poses and points already in
the project as the reference result and records it as such, which makes the case a "does not get
worse" check and says so, never a claim of accuracy.

Usage: add_case.py PROJECT --id ID --note TEXT --targets-failure TEXT
                   (--truth FILE | --reference) [--threshold NAME=VALUE ...]
                   [--metric NAME ...] [--keep-metadata] [--out-dir DIR] [--manifest FILE]
                   [--dry-run] [--force-duplicate]
Exit status: 0 filed (or would be), 1 refused, 2 usage or unreadable input.
"""
import argparse
import copy
import hashlib
import json
import os
import re
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
DEFAULT_OUT = ROOT / "tests" / "regress" / "cases"
DEFAULT_MANIFEST = ROOT / "tests" / "regress" / "manifest.json"
ID_RE = re.compile(r"^[a-z0-9]+(?:[-_][a-z0-9]+)*$")
DEFAULT_METRICS = ["abs_rotation_mean_deg", "rel_rotation_mean_deg"]
RESULT_KEYS = ("poses", "points")

# Strings that point at a person, a machine or a place on disk.
PATH_LIKE = re.compile(
    r"(?:[A-Za-z]:[\\/]|\\\\|(?<![\w.:])/(?:home|Users|mnt|tmp|var|etc|media|opt|srv|Volumes)\b|~/|"
    r"(?<![\w.])\.\./)"
)
EMAIL_LIKE = re.compile(r"[^\s@/\\]+@[^\s@/\\]+\.[^\s@/\\]+")


class Refused(Exception):
    """The case cannot be filed; the message says why."""


def sanitise(project, keep_metadata):
    """A copy of `project` without result, identity or metadata."""
    out = copy.deepcopy(project)
    if not keep_metadata:
        out.pop("provenance", None)
        out.pop("extra", None)
        if isinstance(out.get("camera"), dict):
            out["camera"].pop("extra", None)
        for key in list(out):
            if key not in {"schema_version", "camera", "poses", "tracks", "points", "trackers",
                           "priors", "proxy"}:
                del out[key]
    for tracker in out.get("trackers", []):
        if isinstance(tracker, dict) and "id" in tracker:
            tracker["name"] = f"t{tracker['id']}"
    return out


def find_identifying(value, where="$"):
    """(location, text) for each string that looks like a path or an address."""
    found = []
    if isinstance(value, str):
        if PATH_LIKE.search(value) or EMAIL_LIKE.search(value):
            found.append((where, value if len(value) <= 60 else value[:57] + "..."))
    elif isinstance(value, dict):
        for k, v in value.items():
            found += find_identifying(k, f"{where}.{k}(key)") if isinstance(k, str) else []
            found += find_identifying(v, f"{where}.{k}")
    elif isinstance(value, list):
        for i, v in enumerate(value):
            found += find_identifying(v, f"{where}[{i}]")
    return found


def canonical(doc):
    return json.dumps(doc, indent=2, sort_keys=True) + "\n"


def sha256(text):
    return hashlib.sha256(text.encode("utf-8")).hexdigest()


def parse_thresholds(items):
    out = {}
    for item in items or []:
        name, sep, value = item.partition("=")
        try:
            number = float(value)
        except ValueError:
            number = None
        if not sep or not name or number is None or number < 0 or number != number:
            raise Refused(f"threshold '{item}' must look like NAME=VALUE with a number of 0 or more")
        out[name] = number
    return out


def build_case(project, args):
    """Everything to write, as {relative path: text}, plus the manifest entry. No I/O."""
    if not ID_RE.match(args.id):
        raise Refused(f"id '{args.id}' must be lower case letters, digits, '-' and '_'")
    if not args.note.strip() or not args.targets_failure.strip():
        raise Refused("a case needs a note and the failure it targets, each in a sentence")
    if "tracks" not in project and "trackers" not in project:
        raise Refused("the project has no tracks: there is nothing for the solver to be given")
    if args.truth_project is None and not args.reference:
        raise Refused("say what to compare with: --truth FILE, or --reference to use the project's "
                      "own result")

    source = args.truth_project if args.truth_project is not None else project
    truth = {k: copy.deepcopy(source[k]) for k in RESULT_KEYS if k in source}
    if not truth.get("poses"):
        raise Refused("there are no poses to compare with: the truth file or the project must hold "
                      "the camera path")

    stripped = sanitise(project, args.keep_metadata)
    for key in RESULT_KEYS:
        stripped.pop(key, None)  # the solver is given the tracks, not the answer
    problems = find_identifying(stripped) + find_identifying(truth)
    if problems:
        listing = "\n".join(f"  {where}: {text!r}" for where, text in problems)
        raise Refused("these fields look like paths or addresses; remove them from the project and "
                      "try again:\n" + listing)

    project_text = canonical(stripped)
    truth_text = canonical(truth)
    case = {
        "schema_version": "0.1",
        "id": args.id,
        "note": args.note.strip(),
        "targets_failure": args.targets_failure.strip(),
        "truth": {
            "kind": "reference" if args.reference and args.truth_project is None else "truth",
            "file": "truth.json",
        },
        "metrics": args.metric or list(DEFAULT_METRICS),
        "thresholds": parse_thresholds(args.threshold),
        "expected_to_solve": True,
        "project_sha256": sha256(project_text),
    }
    if case["truth"]["kind"] == "reference":
        case["truth"]["warning"] = (
            "The reference is the result the solver produced on the failing shot, not a measured "
            "truth. This case guards against getting worse; it does not show the result is right."
        )
    files = {"project.json": project_text, "truth.json": truth_text, "case.json": canonical(case)}
    entry = {"id": args.id, "path": f"cases/{args.id}", "targets_failure": case["targets_failure"],
             "project_sha256": case["project_sha256"]}
    return files, entry


def load_manifest(path):
    if not path.exists():
        return {"schema_version": "0.1", "cases": []}
    try:
        manifest = json.loads(path.read_text("utf-8"))
    except ValueError as exc:
        raise Refused(f"{path} is not valid JSON: {exc}")
    if not isinstance(manifest, dict) or not isinstance(manifest.get("cases"), list):
        raise Refused(f"{path} is not a regression manifest")
    return manifest


def write_atomic(path, text):
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp = tempfile.mkstemp(dir=path.parent, prefix=path.name + ".", suffix=".part")
    try:
        with os.fdopen(fd, "w", encoding="utf-8", newline="\n") as handle:
            handle.write(text)
        os.replace(tmp, path)
    except BaseException:
        Path(tmp).unlink(missing_ok=True)
        raise


def file_case(project, args):
    """Files the case; returns the list of paths written (or that would be)."""
    files, entry = build_case(project, args)
    manifest = load_manifest(args.manifest)
    for existing in manifest["cases"]:
        if existing.get("id") == entry["id"]:
            raise Refused(f"a case with id '{entry['id']}' already exists")
        if existing.get("project_sha256") == entry["project_sha256"] and not args.force_duplicate:
            raise Refused(f"the same shot is already filed as '{existing.get('id')}' "
                          "(--force-duplicate to add it anyway)")
    target = args.out_dir / args.id
    if target.exists():
        raise Refused(f"{target} already exists")
    written = [target / name for name in files]
    if args.dry_run:
        return written
    manifest["cases"] = sorted(manifest["cases"] + [entry], key=lambda c: c["id"])
    for name, text in files.items():
        write_atomic(target / name, text)
    write_atomic(args.manifest, canonical(manifest))
    return written


def read_json(path, what):
    try:
        return json.loads(Path(path).read_text("utf-8"))
    except (OSError, ValueError) as exc:
        raise SystemExit(f"cannot read {what} {path}: {exc}") from None


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("project", type=Path)
    parser.add_argument("--id", required=True)
    parser.add_argument("--note", required=True, help="what went wrong, in one sentence")
    parser.add_argument("--targets-failure", required=True, help="the named failure mode")
    parser.add_argument("--truth", type=Path, help="project file holding the true poses and points")
    parser.add_argument("--reference", action="store_true",
                        help="use the project's own poses and points as the reference result")
    parser.add_argument("--threshold", action="append", metavar="NAME=VALUE")
    parser.add_argument("--metric", action="append")
    parser.add_argument("--keep-metadata", action="store_true")
    parser.add_argument("--out-dir", type=Path, default=DEFAULT_OUT)
    parser.add_argument("--manifest", type=Path, default=DEFAULT_MANIFEST)
    parser.add_argument("--dry-run", action="store_true")
    parser.add_argument("--force-duplicate", action="store_true")
    args = parser.parse_args(argv)
    args.truth_project = None

    try:
        project = read_json(args.project, "the project")
        if args.truth is not None:
            args.truth_project = read_json(args.truth, "the truth file")
    except SystemExit as exc:
        print(exc, file=sys.stderr)
        return 2
    if not isinstance(project, dict) or (args.truth is not None and not isinstance(args.truth_project, dict)):
        print("the project and truth files must be JSON objects", file=sys.stderr)
        return 2
    try:
        written = file_case(project, args)
    except Refused as exc:
        print(f"refused: {exc}", file=sys.stderr)
        return 1
    verb = "would write" if args.dry_run else "wrote"
    for path in written:
        print(f"{verb} {path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
