"""Validate the sensor database (chunk 04L).

Checks every YAML file under data/sensors against docs/schema/sensor.v0.schema.json, plus rules a
schema cannot express (unique ids, modes that fit the sensor, estimated_fields that resolve).

The JSON Schema subset the schema files use is implemented here so the check has no dependency
beyond PyYAML.

Usage: validate_db.py [--schema FILE] [FILE_OR_DIR ...]
"""
import argparse
import json
import re
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[2]
DEFAULT_SCHEMA = ROOT / "docs" / "schema" / "sensor.v0.schema.json"
DEFAULT_DATA = ROOT / "data" / "sensors"
SCHEMA_MAJOR = 0

_TYPES = {
    "object": dict,
    "array": list,
    "string": str,
    "boolean": bool,
}


def _is_type(value, name):
    if name == "number":
        return isinstance(value, (int, float)) and not isinstance(value, bool)
    if name == "integer":
        return isinstance(value, int) and not isinstance(value, bool)
    if name == "null":
        return value is None
    return isinstance(value, _TYPES[name])


def _resolve(schema, root):
    while "$ref" in schema:
        node = root
        for part in schema["$ref"].removeprefix("#/").split("/"):
            node = node[part]
        schema = node
    return schema


def schema_errors(value, schema, root=None, path="$"):
    """Errors of `value` against the supported JSON Schema subset, as 'path: message' strings."""
    root = schema if root is None else root
    schema = _resolve(schema, root)
    errors = []
    if "type" in schema and not _is_type(value, schema["type"]):
        return [f"{path}: expected {schema['type']}"]
    if "enum" in schema and value not in schema["enum"]:
        errors.append(f"{path}: must be one of {schema['enum']}")
    if isinstance(value, str):
        if "pattern" in schema and not re.search(schema["pattern"], value):
            errors.append(f"{path}: does not match {schema['pattern']}")
        if len(value) < schema.get("minLength", 0):
            errors.append(f"{path}: too short")
    if isinstance(value, (int, float)) and not isinstance(value, bool):
        if "minimum" in schema and value < schema["minimum"]:
            errors.append(f"{path}: must be >= {schema['minimum']}")
        if "exclusiveMinimum" in schema and value <= schema["exclusiveMinimum"]:
            errors.append(f"{path}: must be > {schema['exclusiveMinimum']}")
    if isinstance(value, list):
        if len(value) < schema.get("minItems", 0):
            errors.append(f"{path}: needs at least {schema['minItems']} item(s)")
        if "items" in schema:
            for i, item in enumerate(value):
                errors += schema_errors(item, schema["items"], root, f"{path}[{i}]")
    if isinstance(value, dict):
        properties = schema.get("properties", {})
        for key in schema.get("required", []):
            if key not in value:
                errors.append(f"{path}: missing {key}")
        for key, item in value.items():
            if key in properties:
                errors += schema_errors(item, properties[key], root, f"{path}.{key}")
            elif schema.get("additionalProperties", True) is False:
                errors.append(f"{path}: unknown field {key}")
    return errors


def _estimated_path_ok(record, dotted):
    """True when a dotted estimated_fields path names something in the record."""
    head, _, rest = dotted.partition(".")
    if head == "sensor":
        return rest.split(".")[0] in record["sensor"]
    if head == "modes":
        for mode in record["modes"]:
            prefix = mode["name"] + "."
            if rest.startswith(prefix):
                return rest[len(prefix):].split(".")[0] in mode
    return False


def record_errors(record):
    """Rules beyond the schema for one schema-valid record."""
    errors = []
    sensor = record["sensor"]
    area, grid = sensor["active_area_mm"], sensor["resolution"]
    pitch_mm = sensor["photosite_pitch_um"] / 1000.0
    for axis in ("width", "height"):
        implied = grid[axis] * pitch_mm
        if abs(implied - area[axis]) > 0.02 * area[axis]:
            errors.append(f"sensor {axis}: {grid[axis]} photosites x pitch = {implied:.3f} mm, "
                          f"but active area says {area[axis]} mm")
    names = set()
    for mode in record["modes"]:
        if mode["name"] in names:
            errors.append(f"duplicate mode name {mode['name']!r}")
        names.add(mode["name"])
        for axis in ("width", "height"):
            if mode["filmback_mm"][axis] > area[axis] * 1.001:
                errors.append(f"mode {mode['name']!r}: filmback {axis} exceeds the active area")
    for dotted in record.get("estimated_fields", []):
        if not _estimated_path_ok(record, dotted):
            errors.append(f"estimated_fields: {dotted!r} names nothing in this record")
    return errors


def validate_document(doc, schema):
    """All errors of one parsed database file."""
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
    """Errors over several files, including ids that repeat across them."""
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


def lookup_filmback(docs, body_id, mode_name, custom=None):
    """Filmback for a body and mode as {width, height, state}.

    A custom filmback always wins and never needs the body to be in the database. Returns None
    when nothing is known, which the caller treats as "estimate it", never as an error.
    """
    if custom is not None:
        return {"width": custom[0], "height": custom[1], "state": "user"}
    for doc in docs:
        for record in doc["records"]:
            if record["id"] != body_id:
                continue
            for mode in record["modes"]:
                if mode["name"] == mode_name:
                    path = f"modes.{mode_name}.filmback_mm"
                    estimated = path in record.get("estimated_fields", [])
                    return {**mode["filmback_mm"], "state": "estimated" if estimated else "known"}
    return None


def collect(targets):
    files = []
    for target in targets:
        files += sorted(target.glob("*.yaml")) if target.is_dir() else [target]
    return files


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
        print(f"db: FAILED - {len(errors)} error(s)", file=sys.stderr)
        return 1
    print(f"db: OK ({len(files)} file(s) checked)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
