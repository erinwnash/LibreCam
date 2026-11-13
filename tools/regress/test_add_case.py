"""Tests for the failure-to-regression tool (chunk 13J)."""
import json
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).parent
sys.path.insert(0, str(HERE))
import add_case as ac  # noqa: E402


def shot(with_result=True):
    doc = {
        "schema_version": "1.0",
        "camera": {"image_width": 1920, "image_height": 1080, "fx": 1500.0, "fy": 1500.0,
                   "cx": 960.0, "cy": 540.0, "source": "estimated"},
        "tracks": [{"id": 1, "observations": [{"frame": 0, "uv": [10.0, 20.0]},
                                              {"frame": 1, "uv": [11.0, 20.5]}]}],
        "trackers": [{"id": 1, "name": "Sarah's door handle"}],
        "provenance": {"track": {"librecam_version": "0.0.1", "input": "/home/sarah/shots/a.exr"}},
        "extra": {"notes_to_self": "ask Bob"},
    }
    if with_result:
        doc["poses"] = [{"frame": 0, "q": [1, 0, 0, 0], "t": [0, 0, 0]},
                        {"frame": 1, "q": [1, 0, 0, 0], "t": [0.1, 0, 0]}]
        doc["points"] = [{"track_id": 1, "position": [1.0, 2.0, 3.0]}]
    return doc


def args_for(tmp_path, **overrides):
    values = dict(
        project=tmp_path / "shot.json", id="lost-pose-40", note="Pose lost after frame 40.",
        targets_failure="the foreground leaves and the background has no parallax",
        truth=None, reference=True, threshold=None, metric=None, keep_metadata=False,
        out_dir=tmp_path / "cases", manifest=tmp_path / "manifest.json", dry_run=False,
        force_duplicate=False, truth_project=None)
    values.update(overrides)
    return type("Args", (), values)()


def file(tmp_path, project=None, **overrides):
    return ac.file_case(project if project is not None else shot(), args_for(tmp_path, **overrides))


def test_a_case_is_filed_with_input_truth_and_description(tmp_path):
    written = file(tmp_path)
    assert {p.name for p in written} == {"project.json", "truth.json", "case.json"}
    case_dir = tmp_path / "cases" / "lost-pose-40"
    project = json.loads((case_dir / "project.json").read_text())
    truth = json.loads((case_dir / "truth.json").read_text())
    case = json.loads((case_dir / "case.json").read_text())
    assert "poses" not in project and "points" not in project  # the solver is not given the answer
    assert len(truth["poses"]) == 2 and truth["points"][0]["track_id"] == 1
    assert case["id"] == "lost-pose-40"
    assert case["targets_failure"].startswith("the foreground leaves")
    assert case["expected_to_solve"] is True
    assert case["metrics"] == ac.DEFAULT_METRICS
    manifest = json.loads((tmp_path / "manifest.json").read_text())
    assert [c["id"] for c in manifest["cases"]] == ["lost-pose-40"]
    assert manifest["cases"][0]["project_sha256"] == case["project_sha256"]


def test_paths_and_metadata_are_stripped_by_default(tmp_path):
    file(tmp_path)
    text = (tmp_path / "cases" / "lost-pose-40" / "project.json").read_text()
    project = json.loads(text)
    assert "provenance" not in project and "extra" not in project
    assert project["trackers"][0]["name"] == "t1"  # the name was personal
    for leaked in ("sarah", "Sarah", "/home", "Bob", "door handle"):
        assert leaked not in text


def test_keeping_metadata_keeps_it_but_still_scans(tmp_path):
    clean = shot()
    clean["provenance"] = {"track": {"librecam_version": "0.0.1"}}
    clean["extra"] = {"note": "handheld"}
    file(tmp_path, clean, keep_metadata=True)
    project = json.loads((tmp_path / "cases" / "lost-pose-40" / "project.json").read_text())
    assert project["provenance"]["track"]["librecam_version"] == "0.0.1"
    assert project["extra"]["note"] == "handheld"

    with pytest.raises(ac.Refused, match="/home/sarah"):  # the path is still caught
        file(tmp_path, shot(), id="other", keep_metadata=True, out_dir=tmp_path / "c2",
             manifest=tmp_path / "m2.json")


@pytest.mark.parametrize("value", [
    "/home/sarah/a.exr", "/Users/sarah/a.exr", r"C:\shots\a.exr", "C:/shots/a.exr",
    r"\\server\share\a.exr", "~/shots/a.exr", "../up/a.exr", "mail me@example.org",
    "/mnt/storage/proj/a.exr",
])
def test_identifying_strings_are_refused_and_nothing_is_written(tmp_path, value):
    project = shot()
    project["trackers"].append({"id": 2, "mode": "pattern", "custom": value})
    with pytest.raises(ac.Refused) as err:
        file(tmp_path, project)
    assert "custom" in str(err.value)
    assert not (tmp_path / "cases").exists() and not (tmp_path / "manifest.json").exists()


@pytest.mark.parametrize("value", ["pattern", "estimated", "1.0", "0.1", "t1", "a/b is fine as prose"])
def test_ordinary_strings_pass(value):
    assert ac.find_identifying({"x": value}) == []


def test_a_path_hidden_in_a_key_is_found():
    found = ac.find_identifying({"/home/sarah/x": 1})
    assert found and "(key)" in found[0][0]


def test_truth_can_come_from_another_file(tmp_path):
    truth = {"poses": [{"frame": 0, "q": [1, 0, 0, 0], "t": [9, 9, 9]}], "points": []}
    file(tmp_path, shot(with_result=False), reference=False, truth_project=truth)
    case = json.loads((tmp_path / "cases" / "lost-pose-40" / "case.json").read_text())
    saved = json.loads((tmp_path / "cases" / "lost-pose-40" / "truth.json").read_text())
    assert case["truth"]["kind"] == "truth" and "warning" not in case["truth"]
    assert saved["poses"][0]["t"] == [9, 9, 9]


def test_a_reference_is_labelled_as_not_a_truth(tmp_path):
    file(tmp_path)
    case = json.loads((tmp_path / "cases" / "lost-pose-40" / "case.json").read_text())
    assert case["truth"]["kind"] == "reference"
    assert "not a measured truth" in case["truth"]["warning"]


def test_a_case_needs_something_to_compare_with(tmp_path):
    with pytest.raises(ac.Refused, match="compare with"):
        file(tmp_path, reference=False)
    with pytest.raises(ac.Refused, match="no poses"):
        file(tmp_path, shot(with_result=False))  # reference, but the project has no result


@pytest.mark.parametrize("bad", ["Upper", "has space", "-lead", "trail-", "a--b", "", "../x"])
def test_ids_are_checked(tmp_path, bad):
    with pytest.raises(ac.Refused, match="id"):
        file(tmp_path, id=bad)


def test_a_case_needs_its_story(tmp_path):
    with pytest.raises(ac.Refused, match="note"):
        file(tmp_path, note=" ")
    with pytest.raises(ac.Refused, match="note"):
        file(tmp_path, targets_failure="")


def test_a_project_without_tracks_is_refused(tmp_path):
    empty = {"schema_version": "1.0", "camera": shot()["camera"], "poses": shot()["poses"]}
    with pytest.raises(ac.Refused, match="no tracks"):
        file(tmp_path, empty)


def test_thresholds_and_metrics(tmp_path):
    file(tmp_path, threshold=["abs_rotation_mean_deg=0.5", "rel_rotation_mean_deg=0.05"],
         metric=["abs_rotation_mean_deg"])
    case = json.loads((tmp_path / "cases" / "lost-pose-40" / "case.json").read_text())
    assert case["thresholds"] == {"abs_rotation_mean_deg": 0.5, "rel_rotation_mean_deg": 0.05}
    assert case["metrics"] == ["abs_rotation_mean_deg"]
    for bad in ("nothing", "x=", "x=abc", "x=-1", "=3", "x=nan"):
        with pytest.raises(ac.Refused, match="threshold"):
            ac.parse_thresholds([bad])


def test_duplicates_are_refused(tmp_path):
    file(tmp_path)
    with pytest.raises(ac.Refused, match="already exists"):
        file(tmp_path)  # same id
    with pytest.raises(ac.Refused, match="same shot"):
        file(tmp_path, id="again")  # same content, new id
    file(tmp_path, id="again", force_duplicate=True)
    manifest = json.loads((tmp_path / "manifest.json").read_text())
    assert [c["id"] for c in manifest["cases"]] == ["again", "lost-pose-40"]  # sorted by id


def test_an_existing_case_folder_is_never_overwritten(tmp_path):
    (tmp_path / "cases" / "lost-pose-40").mkdir(parents=True)
    with pytest.raises(ac.Refused, match="already exists"):
        file(tmp_path)


def test_dry_run_writes_nothing(tmp_path):
    written = file(tmp_path, dry_run=True)
    assert len(written) == 3
    assert not (tmp_path / "cases").exists() and not (tmp_path / "manifest.json").exists()


def test_filing_is_deterministic(tmp_path):
    file(tmp_path, out_dir=tmp_path / "a" / "cases", manifest=tmp_path / "a" / "m.json")
    file(tmp_path, out_dir=tmp_path / "b" / "cases", manifest=tmp_path / "b" / "m.json")
    for name in ("project.json", "truth.json", "case.json"):
        assert ((tmp_path / "a" / "cases" / "lost-pose-40" / name).read_bytes()
                == (tmp_path / "b" / "cases" / "lost-pose-40" / name).read_bytes())
    assert (tmp_path / "a" / "m.json").read_bytes() == (tmp_path / "b" / "m.json").read_bytes()


def test_a_broken_manifest_is_not_overwritten(tmp_path):
    (tmp_path / "manifest.json").write_text("{not json", encoding="utf-8")
    with pytest.raises(ac.Refused, match="not valid JSON"):
        file(tmp_path)
    (tmp_path / "manifest.json").write_text('{"cases": 3}', encoding="utf-8")
    with pytest.raises(ac.Refused, match="not a regression manifest"):
        file(tmp_path)
    assert not (tmp_path / "cases").exists()


def test_the_input_is_not_modified(tmp_path):
    project = shot()
    before = json.dumps(project, sort_keys=True)
    file(tmp_path, project)
    assert json.dumps(project, sort_keys=True) == before


def test_cli(tmp_path, capsys):
    path = tmp_path / "shot.json"
    path.write_text(json.dumps(shot()), encoding="utf-8")
    base = [str(path), "--id", "lost-pose-40", "--note", "Pose lost.", "--targets-failure",
            "no parallax", "--reference", "--out-dir", str(tmp_path / "cases"), "--manifest",
            str(tmp_path / "manifest.json")]
    assert ac.main(base + ["--dry-run"]) == 0
    assert "would write" in capsys.readouterr().out
    assert ac.main(base) == 0
    assert (tmp_path / "cases" / "lost-pose-40" / "case.json").is_file()
    assert ac.main(base) == 1  # filed already
    assert "refused" in capsys.readouterr().err
    assert ac.main([str(tmp_path / "missing.json")] + base[1:]) == 2
    path.write_text("[1, 2]", encoding="utf-8")
    assert ac.main(base[:1] + ["--id", "x", "--note", "n", "--targets-failure", "t", "--reference"]) == 2
