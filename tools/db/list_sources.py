"""Lists every camera in the sensor database with its formats and the maker's pages the figures came from.

    python -I tools/db/list_sources.py [data/sensors] [-o docs/data/camera-sources]

Writes <out>.md (a table per maker, for reading) and <out>.csv (one row per camera, for spreadsheets). Both are made
from the YAML records alone, so they always match the database; run it again after adding records.
"""

import argparse
import csv
import sys
from pathlib import Path

import yaml

KIND_ORDER = {"cine": 0, "stills": 1, "other": 2, "phone": 3}


def load(folder):
    records = []
    for path in sorted(Path(folder).glob("*.yaml")):
        doc = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
        for record in doc.get("records", []):
            record["_file"] = path.name
            records.append(record)
    records.sort(key=lambda r: (KIND_ORDER.get(r.get("kind"), 9), r["maker"].lower(), r["model"].lower()))
    return records


def figures(record):
    """'published' when nothing is derived, 'derived' when the filmbacks or sensor are, 'mixed' otherwise."""
    # A pitch worked out from a printed size and photosite count changes no size: it does not count here.
    estimated = [f for f in record.get("estimated_fields", []) if f != "sensor.photosite_pitch_um"]
    modes = record.get("modes", [])
    derived_modes = sum(1 for f in estimated if f.startswith("modes."))
    derived_sensor = any(f.startswith("sensor.active_area") or f == "sensor.resolution" for f in estimated)
    if not estimated:
        return "published"
    if derived_sensor or derived_modes >= len(modes):
        return "derived (estimated)"
    return "mixed"


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("folder", nargs="?", default="data/sensors")
    parser.add_argument("-o", "--out", default="docs/data/camera-sources")
    args = parser.parse_args(argv)
    records = load(args.folder)
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)

    with out.with_suffix(".csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["Kind", "Maker", "Camera", "Record id", "Sensor (mm)", "Formats", "Figures", "Sources", "File"])
        for r in records:
            area = r["sensor"]["active_area_mm"]
            w.writerow([r.get("kind", ""), r["maker"], r["model"], r["id"], f"{area['width']} x {area['height']}",
                        len(r.get("modes", [])), figures(r), " ".join(r.get("sources", [])), r["_file"]])

    lines = ["# Camera sources",
             "",
             "Every camera in LibreCam's sensor database (`data/sensors`), with the maker's own pages its figures come",
             "from. Made by `tools/db/list_sources.py`; do not edit by hand. **Figures**: *published* means every size is",
             "as the maker prints it; *derived* means a size is the maker's photosite count times its pitch (or another",
             "calculation from published figures), carried as estimated in the software; *mixed* is some of each. Each",
             "record's notes say what was derived and why. Cameras still to find are in `sensor-todo.csv`.",
             ""]
    current = None
    for r in records:
        group = f"{r['maker']}" + (" (phones)" if r.get("kind") == "phone" else "")
        if group != current:
            current = group
            lines += ["", f"## {group}", "", "| Camera | Sensor (mm) | Formats | Figures | Sources |",
                      "|---|---|---|---|---|"]
        area = r["sensor"]["active_area_mm"]
        links = "<br>".join(f"[{i + 1}]({u})" for i, u in enumerate(r.get("sources", [])))
        model = r["model"].replace("|", "/")
        lines.append(f"| {model} | {area['width']} x {area['height']} | {len(r.get('modes', []))} | {figures(r)} | {links} |")
    lines += ["", f"{len(records)} cameras, {sum(len(r.get('modes', [])) for r in records)} formats.", "",
              "## Film", "",
              "Film gates have no photosites, so they are listed by the app itself (`src/app/sensor_catalog.cpp`), not in",
              "the database: 35 mm 4-, 3-, 2- and 8-perf (VistaVision), 65 mm 5- and 15-perf (IMAX), Super 16, Super 8",
              "and Super 8 extended, at Kodak's published capture areas:",
              "[Kodak, Film Formats for Every Look and Budget]"
              "(https://www.kodak.com/content/products-brochures/Film/Film-Format-Choices-Infographic.pdf).", ""]
    out.with_suffix(".md").write_text("\n".join(lines), encoding="utf-8", newline="\n")
    print(f"{len(records)} cameras -> {out.with_suffix('.md')} and {out.with_suffix('.csv')}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
