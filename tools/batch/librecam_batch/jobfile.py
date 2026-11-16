"""Write and read LibreCam run files (JSON or XML) for ``librecam batch``.

A run file is a ``defaults`` block and a list of ``jobs``; see docs/batch.md. The same document can be
written as JSON or as XML, and read back from either, with the same typing rules as the engine.
"""

from __future__ import annotations

import json
import os
import xml.etree.ElementTree as ET
from typing import Optional

from . import RUN_FILE_VERSION
from .crawl import Sequence

#: Settings for a run that tracks robustly and solves, saving beside each plate.
DEFAULT_SETTINGS = {
    "output_dir": ".autotracking",
    "fit_lens": True,
    "tracking": {"target_points": 100, "robust": True},
    "solve": {"enabled": True, "loss": "cauchy"},
}

# Text values that stay text when read from XML, whatever they look like (as in the engine).
_TEXT_KEYS = {"name", "images", "output_dir", "output_name", "lens_profile", "matte", "id", "loss"}
_GROUPS = ("tracking", "solve")


def job_for(sequence: Sequence, name: Optional[str] = None, first: Optional[int] = None,
            last: Optional[int] = None, **settings) -> dict:
    """A job for a plate. ``first``/``last`` default to the longest unbroken stretch of frames, which
    leaves a stray slate frame out. Further settings (``tracking``, ``solve``, ...) are added as given."""
    if first is None or last is None:
        run_first, run_last = sequence.longest_run()
        first = run_first if first is None else first
        last = run_last if last is None else last
    job = {"name": name or sequence.name, "images": sequence.pattern, "first": int(first), "last": int(last)}
    job.update(settings)
    return job


def build_document(jobs: list, defaults: Optional[dict] = None) -> dict:
    """The document: ``{"version": 1, "defaults": {...}, "jobs": [...]}``."""
    return {"version": RUN_FILE_VERSION, "defaults": defaults if defaults is not None else DEFAULT_SETTINGS, "jobs": jobs}


# ---- JSON

def write_json(path: str, document: dict) -> None:
    with open(path, "w", encoding="utf-8", newline="\n") as f:
        json.dump(document, f, indent=2)
        f.write("\n")


# ---- XML

def _attribute(value) -> str:
    if isinstance(value, bool):
        return "true" if value else "false"
    return str(value)


def _fill(element: ET.Element, settings: dict) -> None:
    for key, value in settings.items():
        if key in _GROUPS and isinstance(value, dict):
            group = ET.SubElement(element, key)
            for k, v in value.items():
                group.set(k, _attribute(v))
        elif key == "exports":
            for export_id in value:
                ET.SubElement(element, "export", {"id": str(export_id)})
        else:
            element.set(key, _attribute(value))


def to_xml(document: dict) -> str:
    root = ET.Element("librecam_batch", {"version": str(document.get("version", RUN_FILE_VERSION))})
    if document.get("defaults"):
        _fill(ET.SubElement(root, "defaults"), document["defaults"])
    for job in document.get("jobs", []):
        _fill(ET.SubElement(root, "job"), job)
    ET.indent(root, space="  ")
    return '<?xml version="1.0" encoding="UTF-8"?>\n' + ET.tostring(root, encoding="unicode") + "\n"


def write_xml(path: str, document: dict) -> None:
    with open(path, "w", encoding="utf-8", newline="\n") as f:
        f.write(to_xml(document))


def to_text(document: dict, fmt: str) -> str:
    """The file's text for ``fmt`` ("json" or "xml")."""
    return to_xml(document) if fmt == "xml" else json.dumps(document, indent=2) + "\n"


def write(path: str, document: dict, fmt: Optional[str] = None) -> str:
    """Writes ``document`` in the format named by ``fmt`` or, failing that, the extension. Returns
    the format used."""
    fmt = fmt or ("xml" if os.path.splitext(path)[1].lower() == ".xml" else "json")
    (write_xml if fmt == "xml" else write_json)(path, document)
    return fmt


# ---- reading

def _typed(key: str, text: str):
    if key in _TEXT_KEYS:
        return text
    if text == "true":
        return True
    if text == "false":
        return False
    try:
        return int(text)
    except ValueError:
        pass
    try:
        return float(text)
    except ValueError:
        return text


def _from_element(element: ET.Element) -> dict:
    out: dict = {k: _typed(k, v) for k, v in element.attrib.items()}
    for child in element:
        if child.tag == "job":
            out.setdefault("jobs", []).append(_from_element(child))
        elif child.tag == "export":
            if "id" not in child.attrib:
                raise ValueError("an <export> needs an id")
            out.setdefault("exports", []).append(child.attrib["id"])
        elif child.tag in ("defaults", "tracking", "solve"):
            out[child.tag] = _from_element(child)
        else:
            raise ValueError("unknown element <{}> inside <{}>".format(child.tag, element.tag))
    return out


def from_xml(text: str) -> dict:
    root = ET.fromstring(text)
    if root.tag == "job":
        return {"jobs": [_from_element(root)]}
    if root.tag != "librecam_batch":
        raise ValueError("the root element is <{}>, expected <librecam_batch>".format(root.tag))
    return _from_element(root)


def read(path: str) -> dict:
    """Reads a run file written as JSON or XML."""
    with open(path, "r", encoding="utf-8-sig") as f:
        text = f.read()
    if os.path.splitext(path)[1].lower() == ".xml" or text.lstrip().startswith("<"):
        return from_xml(text)
    return json.loads(text)
