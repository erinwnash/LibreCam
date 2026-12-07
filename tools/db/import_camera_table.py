"""Import a camera table from an outside camera database into LibreCam sensor records (YAML).

Usage:
    python -I tools/db/import_camera_table.py cameras.csv --licence CC-BY-4.0 \\
        --source https://example.org/camera-db --out ~/.local/share/LibreCam/LibreCam/database/imported.yaml

The table is CSV with a header row. Columns (names are matched without case; the first of each list that is present is
used):

    maker              maker, manufacturer, brand
    model              model, camera, name
    sensor width mm    sensor_width_mm, width_mm, sensor_width
    sensor height mm   sensor_height_mm, height_mm, sensor_height
    resolution         resolution_width / resolution_height (also width_px / height_px)
    optional           mode (a recording mode's name), pitch_um, shutter (rolling or global), kind (cine, phone,
                       stills, other)

Rows with the same maker and model become one camera with a mode per row.

The licence comes first. The table's licence must be given as an SPDX identifier and be permissive (the list is
LibreCam's ML plugin list, docs/ml/plugins.md): non-commercial, no-derivatives, research-only, custom or unknown
licences are refused and nothing is written. The licence is read from you, not from the data: check it on the
database's own site. Records written here go in your own records folder; adding a dataset to LibreCam's data/sensors
also needs an entry in THIRD_PARTY_NOTICES.md (data/sensors/README.md).

Every figure is marked estimated: it came from a compilation, not from the maker. Records say where they came from
and under what licence. Standard library and PyYAML only.
"""
from __future__ import annotations

import argparse
import csv
import re
import sys
from pathlib import Path

import yaml

PERMISSIVE = {
    "MIT", "MIT-0", "Apache-2.0", "BSD-2-Clause", "BSD-3-Clause", "ISC", "Zlib", "0BSD", "CC0-1.0", "CC-BY-4.0",
    "CC-BY-3.0", "Unlicense", "MPL-2.0", "BSL-1.0", "PSF-2.0", "Python-2.0", "OpenSSL", "BlueOak-1.0.0",
    "ODC-By-1.0", "PDDL-1.0", "CDLA-Permissive-2.0",
}

COLUMNS = {
    "maker": ("maker", "manufacturer", "brand"),
    "model": ("model", "camera", "name"),
    "width_mm": ("sensor_width_mm", "width_mm", "sensor_width"),
    "height_mm": ("sensor_height_mm", "height_mm", "sensor_height"),
    "width_px": ("resolution_width", "width_px", "res_width"),
    "height_px": ("resolution_height", "height_px", "res_height"),
    "mode": ("mode", "format", "recording_mode"),
    "pitch_um": ("pitch_um", "photosite_pitch_um", "pixel_pitch_um"),
    "shutter": ("shutter",),
    "kind": ("kind", "type"),
}


class ImportError_(ValueError):
    """The table or its licence cannot be used; nothing is written."""


def licence_verdict(spdx: str) -> str | None:
    """None when the SPDX expression may be used; else why not. OR needs one allowed branch, AND all of them."""
    expr = spdx.strip()
    while expr.startswith("(") and expr.endswith(")"):
        expr = expr[1:-1].strip()
    if not expr:
        return "no licence is given"
    if " OR " in expr:
        reasons = [licence_verdict(b) for b in expr.split(" OR ")]
        return None if any(r is None for r in reasons) else "; ".join(r for r in reasons if r)
    if " AND " in expr:
        for part in expr.split(" AND "):
            why = licence_verdict(part)
            if why:
                return why
        return None
    base = expr.split(" WITH ")[0].strip()
    up = base.upper()
    if up in ("NOASSERTION", "NONE", "UNKNOWN"):
        return "no licence is given"
    if "-NC" in up or "NONCOMMERCIAL" in up or "NON-COMMERCIAL" in up:
        return f"{base} forbids commercial use"
    if "-ND" in up:
        return f"{base} forbids derivatives"
    if "RESEARCH" in up or "ACADEMIC" in up:
        return f"{base} is for research only"
    if up.startswith("LICENSEREF-"):
        return f"{base} is a custom licence: have it reviewed"
    if base not in PERMISSIVE:
        return f"{base} is not on the list of permissive licences"
    return None


def slug(text: str) -> str:
    s = re.sub(r"[^a-z0-9]+", "-", text.lower()).strip("-")
    return s or "camera"


def pick(row: dict, field: str) -> str:
    lowered = {k.strip().lower(): (v or "").strip() for k, v in row.items() if k}
    for name in COLUMNS[field]:
        if lowered.get(name):
            return lowered[name]
    return ""


def number(text: str, what: str, line: int, integer: bool = False) -> float:
    try:
        value = int(text) if integer else float(text)
    except ValueError:
        raise ImportError_(f"line {line}: {what} \"{text}\" is not a number") from None
    if not value > 0:
        raise ImportError_(f"line {line}: {what} must be above zero")
    return value


def convert(rows: list[dict], source: str, licence: str) -> dict:
    cameras: dict[tuple[str, str], dict] = {}
    for line, row in enumerate(rows, start=2):
        maker, model = pick(row, "maker"), pick(row, "model")
        if not maker or not model:
            raise ImportError_(f"line {line}: a camera needs a maker and a model")
        w_mm = number(pick(row, "width_mm"), "the sensor width", line)
        h_mm = number(pick(row, "height_mm"), "the sensor height", line)
        w_px = int(number(pick(row, "width_px"), "the resolution width", line, integer=True))
        h_px = int(number(pick(row, "height_px"), "the resolution height", line, integer=True))
        mode = pick(row, "mode") or f"{w_px}x{h_px}"
        key = (maker, model)
        cam = cameras.get(key)
        if cam is None:
            pitch_text = pick(row, "pitch_um")
            shutter = pick(row, "shutter").lower() or "rolling"
            if shutter not in ("rolling", "global"):
                raise ImportError_(f"line {line}: shutter \"{shutter}\" is not rolling or global")
            kind = pick(row, "kind").lower() or "other"
            if kind not in ("cine", "phone", "stills", "other"):
                kind = "other"
            cam = {
                "id": slug(f"imported {maker} {model}"),
                "maker": maker,
                "model": model,
                "kind": kind,
                "sensor": {"shutter": shutter},
                "modes": [],
                "sources": [source],
                "estimated_fields": ["sensor.active_area_mm", "sensor.photosite_pitch_um", "sensor.resolution",
                                     "sensor.shutter"],
                "notes": f"Imported from {source} under {licence}: a compilation, not the maker's figures, so every "
                         "value is estimated. Check it against the maker's own publication before relying on it.",
                "_pitch": number(pitch_text, "the pitch", line) if pitch_text else None,
            }
            cameras[key] = cam
        if any(m["name"] == mode for m in cam["modes"]):
            raise ImportError_(f"line {line}: {maker} {model} has mode \"{mode}\" twice")
        cam["modes"].append({"name": mode, "resolution": {"width": w_px, "height": h_px},
                             "filmback_mm": {"width": w_mm, "height": h_mm}})
        cam["estimated_fields"].append(f"modes.{mode}.filmback_mm")
    # The sensor: as large as every mode on each axis; the pitch given, else that of the widest mode; the photosite
    # grid from the two, so area, grid and pitch agree as the database requires.
    for cam in cameras.values():
        width = max(m["filmback_mm"]["width"] for m in cam["modes"])
        height = max(m["filmback_mm"]["height"] for m in cam["modes"])
        widest = max(cam["modes"], key=lambda m: m["filmback_mm"]["width"])
        pitch = cam.pop("_pitch") or round(1000.0 * widest["filmback_mm"]["width"] / widest["resolution"]["width"], 4)
        shutter = cam["sensor"]["shutter"]
        cam["sensor"] = {
            "active_area_mm": {"width": width, "height": height},
            "photosite_pitch_um": pitch,
            "resolution": {"width": max(1, round(1000.0 * width / pitch)),
                           "height": max(1, round(1000.0 * height / pitch))},
            "shutter": shutter,
        }
        # Keep the keys in the database's usual order.
        cam["sensor"] = {k: cam["sensor"][k] for k in ("active_area_mm", "photosite_pitch_um", "resolution", "shutter")}
        ordered = {k: cam[k] for k in ("id", "maker", "model", "kind", "sensor", "modes", "sources",
                                       "estimated_fields", "notes")}
        cam.clear()
        cam.update(ordered)
    ids: set[str] = set()
    for cam in cameras.values():
        base, n = cam["id"], 2
        while cam["id"] in ids:
            cam["id"] = f"{base}-{n}"
            n += 1
        ids.add(cam["id"])
    return {"schema_version": "0.1", "records": list(cameras.values())}


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("table", type=Path, help="the CSV table")
    parser.add_argument("--licence", required=True, help="the table's licence, as an SPDX identifier")
    parser.add_argument("--source", required=True, help="where the table comes from (https://...)")
    parser.add_argument("--out", type=Path, required=True, help="the YAML file to write (in your records folder)")
    args = parser.parse_args(argv)
    why = licence_verdict(args.licence)
    if why:
        print(f"refused: {why}. Nothing was written.", file=sys.stderr)
        return 2
    if not args.source.startswith("https://"):
        print("refused: the source must be an https:// address", file=sys.stderr)
        return 2
    if args.out.exists():
        print(f"refused: {args.out} exists; choose a new file", file=sys.stderr)
        return 2
    try:
        with args.table.open(newline="", encoding="utf-8-sig") as f:
            doc = convert(list(csv.DictReader(f)), args.source, args.licence)
    except (OSError, ImportError_) as e:
        print(f"refused: {e}. Nothing was written.", file=sys.stderr)
        return 1
    header = (f"# Imported by tools/db/import_camera_table.py from {args.source} under {args.licence}.\n"
              "# Every figure is estimated: it is a compilation, not the makers' own publication.\n")
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(header + yaml.safe_dump(doc, sort_keys=False, allow_unicode=True), encoding="utf-8")
    print(f"{len(doc['records'])} camera(s) written to {args.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
