"""Validate the lens database (chunk 04M).

Checks every YAML file under data/lenses against docs/schema/lens_db.v0.schema.json, plus rules a
schema cannot express. An empty directory is valid: lens records are optional priors.

Usage: validate_lens_db.py [--schema FILE] [FILE_OR_DIR ...]
"""
import argparse
import json
import sys
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from validate_db import collect, schema_errors  # noqa: E402

ROOT = HERE.parents[1]
DEFAULT_SCHEMA = ROOT / "docs" / "schema" / "lens_db.v0.schema.json"
DEFAULT_DATA = ROOT / "data" / "lenses"
SCHEMA_MAJOR = 0


def record_errors(record):
    """Rules beyond the schema for one schema-valid record."""
    errors = []
    focal = record["focal_length_mm"]
    if focal["min"] > focal["max"]:
        errors.append("focal_length_mm: min exceeds max")

    def check_setting(where, at):
        if not focal["min"] * 0.999 <= at["focal_mm"] <= focal["max"] * 1.001:
            errors.append(f"{where}: focal {at['focal_mm']} mm is outside the lens's range")

    for i, sample in enumerate(record.get("entrance_pupil", [])):
        check_setting(f"entrance_pupil[{i}]", sample["at"])
    samples = record.get("distortion", {}).get("samples", [])
    for i, sample in enumerate(samples):
        check_setting(f"distortion.samples[{i}]", sample["at"])
        if len(sample["sigma"]) != len(sample["parameters"]):
            errors.append(f"distortion.samples[{i}]: needs one sigma per parameter")
        if len(sample["parameters"]) != len(samples[0]["parameters"]):
            errors.append(f"distortion.samples[{i}]: parameter count differs from sample 0")
    return errors


def validate_document(doc, schema):
    errors = schema_errors(doc, schema)
    if errors:
        return errors
    major = int(doc["schema_version"].split(".")[0])
    if major != SCHEMA_MAJOR:
        return [f"$.schema_version: unsupported major {major} (this tool reads {SCHEMA_MAJOR}.x)"]
    for record in doc["records"]:
        errors += [f"{record['id']}: {e}" for e in record_errors(record)]
    return errors


def validate_files(paths, schema):
    errors, seen = [], {}
    for path in paths:
        try:
            doc = yaml.safe_load(path.read_text(encoding="utf-8"))
        except yaml.YAMLError as exc:
            errors.append(f"{path.name}: not valid YAML: {exc}")
            continue
        file_errors = validate_document(doc, schema)
        errors += [f"{path.name}: {e}" for e in file_errors]
        if file_errors:
            continue
        for record in doc["records"]:
            if record["id"] in seen:
                errors.append(f"{path.name}: id {record['id']} already used in {seen[record['id']]}")
            seen[record["id"]] = path.name
    return errors


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--schema", type=Path, default=DEFAULT_SCHEMA)
    parser.add_argument("targets", nargs="*", type=Path, default=[DEFAULT_DATA])
    args = parser.parse_args(argv)
    schema = json.loads(args.schema.read_text(encoding="utf-8"))
    files = collect(args.targets)
    errors = validate_files(files, schema)
    for error in errors:
        print(error, file=sys.stderr)
    if errors:
        print(f"lens db: FAILED - {len(errors)} error(s)", file=sys.stderr)
        return 1
    print(f"lens db: OK ({len(files)} file(s) checked)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
