"""Tests for the lens database validator (chunk 04M)."""
import json
import sys
from pathlib import Path

import yaml

HERE = Path(__file__).parent
sys.path.insert(0, str(HERE))
import validate_lens_db as db  # noqa: E402

SCHEMA = json.loads(db.DEFAULT_SCHEMA.read_text(encoding="utf-8"))


def good_doc():
    return {
        "schema_version": "0.1",
        "records": [{
            "id": "acme-zoom-24-70",
            "maker": "Acme",
            "model": "Zoom 24-70",
            "mount": "PL",
            "focal_length_mm": {"min": 24.0, "max": 70.0},
            "nominal_squeeze": 1.0,
            "coverage_circle_mm": 46.3,
            "entrance_pupil": [{"at": {"focal_mm": 24.0}, "offset_mm": 110.0}],
            "distortion": {
                "model": {"id": "brown_conrady", "version": 1},
                "samples": [
                    {"at": {"focal_mm": 24.0, "focus_m": 2.0, "aperture": 2.8},
                     "parameters": [-0.08, 0.01, 0.0, 0.0], "sigma": [0.02, 0.01, 0.001, 0.001]},
                    {"at": {"focal_mm": 70.0},
                     "parameters": [0.01, 0.0, 0.0, 0.0], "sigma": [0.02, 0.01, 0.001, 0.001]},
                ],
            },
            "provenance": "measured",
            "licence": "CC0-1.0",
            "sources": ["https://example.org/acme-zoom"],
        }],
    }


def test_shipped_database_is_valid():
    assert db.main([]) == 0


def test_good_document_passes():
    assert db.validate_document(good_doc(), SCHEMA) == []


def test_minimal_record_needs_no_distortion():
    doc = good_doc()
    record = doc["records"][0]
    for key in ("distortion", "entrance_pupil", "nominal_squeeze", "coverage_circle_mm"):
        del record[key]
    assert db.validate_document(doc, SCHEMA) == []


def test_provenance_licence_and_source_are_required():
    for key in ("provenance", "licence", "sources", "mount"):
        doc = good_doc()
        del doc["records"][0][key]
        assert any(key in e for e in db.validate_document(doc, SCHEMA)), key


def test_share_alike_and_unknown_values_are_rejected():
    for mutate in (
        lambda r: r.update(licence="CC-BY-SA-3.0"),
        lambda r: r.update(provenance="exact"),
        lambda r: r.update(nominal_squeeze=0.5),
        lambda r: r.update(sources=["ftp://example.org/x"]),
        lambda r: r["distortion"]["samples"][0].update(sigma=[0.0, 0.01, 0.001, 0.001]),
        lambda r: r["distortion"]["samples"][0].pop("sigma"),
    ):
        doc = good_doc()
        mutate(doc["records"][0])
        assert db.validate_document(doc, SCHEMA), mutate


def test_consistency_rules():
    doc = good_doc()
    doc["records"][0]["distortion"]["samples"][1]["at"]["focal_mm"] = 85.0
    assert any("outside" in e for e in db.validate_document(doc, SCHEMA))
    doc = good_doc()
    doc["records"][0]["distortion"]["samples"][1]["sigma"] = [0.02]
    assert any("one sigma per parameter" in e for e in db.validate_document(doc, SCHEMA))
    doc = good_doc()
    doc["records"][0]["distortion"]["samples"][1]["parameters"] = [0.01]
    assert any("parameter count" in e for e in db.validate_document(doc, SCHEMA))
    doc = good_doc()
    doc["records"][0]["focal_length_mm"] = {"min": 70.0, "max": 24.0}
    assert any("min exceeds max" in e for e in db.validate_document(doc, SCHEMA))


def test_duplicate_ids_across_files(tmp_path):
    for name in ("a.yaml", "b.yaml"):
        (tmp_path / name).write_text(yaml.safe_dump(good_doc()), encoding="utf-8")
    assert db.main([str(tmp_path)]) == 1


def test_readme_states_the_honest_scope():
    text = (db.DEFAULT_DATA / "README.md").read_text(encoding="utf-8")
    assert "priors, never exact" in text
