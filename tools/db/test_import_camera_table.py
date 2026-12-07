"""Tests for the camera table importer: the licence gate, and records that pass the database validator."""
import json
import sys
from pathlib import Path

import yaml

HERE = Path(__file__).parent
sys.path.insert(0, str(HERE))
import import_camera_table as imp  # noqa: E402
import validate_db as db  # noqa: E402

SCHEMA = json.loads(db.DEFAULT_SCHEMA.read_text(encoding="utf-8"))

TABLE = """Manufacturer,Camera,Mode,Sensor_Width_mm,Sensor_Height_mm,Resolution_Width,Resolution_Height
Acme,One,Open Gate,24.0,16.0,6000,4000
Acme,One,UHD,23.0,12.94,3840,2160
Brand X,Two,,13.2,8.8,5472,3648
"""


def test_licences_are_gated():
    assert imp.licence_verdict("CC-BY-4.0") is None
    assert imp.licence_verdict("CC0-1.0 OR CC-BY-NC-4.0") is None
    assert "commercial" in imp.licence_verdict("CC-BY-NC-SA-4.0")
    assert "derivatives" in imp.licence_verdict("CC-BY-ND-4.0")
    assert imp.licence_verdict("")
    assert imp.licence_verdict("LicenseRef-proprietary")
    assert imp.licence_verdict("MIT AND CC-BY-NC-4.0")


def test_a_table_becomes_valid_estimated_records(tmp_path):
    table = tmp_path / "cams.csv"
    table.write_text(TABLE, encoding="utf-8")
    out = tmp_path / "db" / "imported.yaml"
    assert imp.main([str(table), "--licence", "CC-BY-4.0", "--source", "https://example.org/db", "--out",
                     str(out)]) == 0
    doc = yaml.safe_load(out.read_text(encoding="utf-8"))
    assert db.validate_document(doc, SCHEMA) == []
    one, two = doc["records"]
    assert one["model"] == "One" and len(one["modes"]) == 2
    assert one["sensor"]["active_area_mm"] == {"width": 24.0, "height": 16.0}  # the largest mode
    assert "sensor.active_area_mm" in one["estimated_fields"]
    assert "CC-BY-4.0" in one["notes"]
    assert two["modes"][0]["name"] == "5472x3648"
    assert two["sensor"]["photosite_pitch_um"] == round(1000 * 13.2 / 5472, 4)


def test_a_refused_licence_writes_nothing(tmp_path):
    table = tmp_path / "cams.csv"
    table.write_text(TABLE, encoding="utf-8")
    out = tmp_path / "imported.yaml"
    assert imp.main([str(table), "--licence", "CC-BY-NC-4.0", "--source", "https://example.org/db", "--out",
                     str(out)]) == 2
    assert not out.exists()


def test_bad_rows_are_refused(tmp_path):
    table = tmp_path / "cams.csv"
    table.write_text("maker,model,width_mm,height_mm,width_px,height_px\nAcme,,24,16,6000,4000\n", encoding="utf-8")
    assert imp.main([str(table), "--licence", "MIT", "--source", "https://example.org", "--out",
                     str(tmp_path / "o.yaml")]) == 1
