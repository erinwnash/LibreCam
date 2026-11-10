"""Tests for the sensor database validator (chunk 04L)."""
import copy
import json
import sys
from pathlib import Path

import yaml

HERE = Path(__file__).parent
sys.path.insert(0, str(HERE))
import validate_db as db  # noqa: E402

SCHEMA = json.loads(db.DEFAULT_SCHEMA.read_text(encoding="utf-8"))


def good_doc():
    return {
        "schema_version": "0.1",
        "records": [{
            "id": "acme-one",
            "maker": "Acme",
            "model": "One",
            "kind": "cine",
            "sensor": {
                "active_area_mm": {"width": 24.0, "height": 12.0},
                "photosite_pitch_um": 6.0,
                "resolution": {"width": 4000, "height": 2000},
                "shutter": "rolling",
                "readout_time_ms": 8.0,
            },
            "modes": [
                {"name": "full", "resolution": {"width": 4000, "height": 2000},
                 "filmback_mm": {"width": 24.0, "height": 12.0}},
                {"name": "ana", "resolution": {"width": 2000, "height": 2000},
                 "filmback_mm": {"width": 12.0, "height": 12.0}, "desqueeze": 2.0},
            ],
            "sources": ["https://example.org/acme-one-specs"],
        }],
    }


def test_shipped_database_is_valid():
    assert db.main([]) == 0
    files = db.collect([db.DEFAULT_DATA])
    assert {f.name for f in files} >= {"cine.yaml", "phones.yaml"}


def test_good_document_passes():
    assert db.validate_document(good_doc(), SCHEMA) == []


def test_schema_version_is_required_and_checked():
    doc = good_doc()
    del doc["schema_version"]
    assert any("schema_version" in e for e in db.validate_document(doc, SCHEMA))
    doc = good_doc()
    doc["schema_version"] = "1.0"
    assert db.validate_document(doc, SCHEMA)


def test_source_url_is_required():
    doc = good_doc()
    doc["records"][0]["sources"] = []
    assert db.validate_document(doc, SCHEMA)
    doc["records"][0]["sources"] = ["a forum post"]
    assert db.validate_document(doc, SCHEMA)


def test_schema_rejects_bad_values():
    for mutate in (
        lambda r: r["sensor"].update(shutter="leaf"),
        lambda r: r["sensor"].update(photosite_pitch_um=0),
        lambda r: r.update(colour="red"),
        lambda r: r["modes"][1].update(desqueeze=0.5),
        lambda r: r.update(id="Acme One"),
        lambda r: r["sensor"]["resolution"].update(width=4000.5),
    ):
        doc = good_doc()
        mutate(doc["records"][0])
        assert db.validate_document(doc, SCHEMA), mutate


def test_consistency_rules():
    doc = good_doc()
    doc["records"][0]["sensor"]["active_area_mm"]["width"] = 30.0
    assert any("photosites x pitch" in e for e in db.validate_document(doc, SCHEMA))
    doc = good_doc()
    doc["records"][0]["modes"][0]["filmback_mm"]["width"] = 25.0
    assert any("exceeds" in e for e in db.validate_document(doc, SCHEMA))
    doc = good_doc()
    doc["records"][0]["estimated_fields"] = ["modes.nope.filmback_mm"]
    assert any("names nothing" in e for e in db.validate_document(doc, SCHEMA))
    doc["records"][0]["estimated_fields"] = ["modes.ana.filmback_mm", "sensor.active_area_mm"]
    assert db.validate_document(doc, SCHEMA) == []


def test_duplicate_ids_across_files(tmp_path):
    for name in ("a.yaml", "b.yaml"):
        (tmp_path / name).write_text(yaml.safe_dump(good_doc()), encoding="utf-8")
    errors = db.validate_files(db.collect([tmp_path]), SCHEMA)
    assert len(errors) == 1 and "already used" in errors[0]
    assert db.main([str(tmp_path)]) == 1


def test_custom_filmback_is_always_allowed():
    docs = [good_doc()]
    assert db.lookup_filmback(docs, "acme-one", "full") == {
        "width": 24.0, "height": 12.0, "state": "known"}
    # Unknown body, unknown mode, even an empty database: the user's value stands.
    for body, mode, source in (("nobody", "x", docs), ("acme-one", "nope", docs), ("x", "y", [])):
        assert db.lookup_filmback(source, body, mode, custom=(23.76, 13.365)) == {
            "width": 23.76, "height": 13.365, "state": "user"}
    # Nothing known is not an error.
    assert db.lookup_filmback(docs, "nobody", "x") is None
    estimated = copy.deepcopy(docs)
    estimated[0]["records"][0]["estimated_fields"] = ["modes.full.filmback_mm"]
    assert db.lookup_filmback(estimated, "acme-one", "full")["state"] == "estimated"
