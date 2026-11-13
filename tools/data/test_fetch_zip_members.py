import json
import zipfile

import pytest

import fetch_zip_members as f


@pytest.fixture
def archive(tmp_path):
    path = tmp_path / "a.zip"
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as z:
        z.writestr("data/sony/one.txt", "hello " * 200)
        z.writestr("data/sony/two.txt", "world " * 50)
        z.writestr("data/other/three.txt", "junk " * 80)
        z.writestr("data/other/four.txt", "more junk")
    return path


def test_everything_not_kept_is_flagged_junk_and_not_fetched(archive, tmp_path):
    out = tmp_path / "out"
    summary = f.run(f.LocalFile(archive), out, r"/sony/")
    assert summary["use"] == 2 and summary["junk"] == 2 and summary["fetched"] == 2
    manifest = {m["name"]: m["status"] for m in json.loads((out / "MANIFEST.json").read_text())["members"]}
    assert manifest["data/other/three.txt"] == "junk" and manifest["data/sony/one.txt"] == "use"
    assert (out / "data/sony/one.txt").read_text() == "hello " * 200
    assert not (out / "data/other").exists()


def test_a_second_run_skips_what_is_there_and_a_corrupt_file_is_refetched(archive, tmp_path):
    out = tmp_path / "out"
    f.run(f.LocalFile(archive), out, r"/sony/")
    (out / "data/sony/two.txt").write_text("damaged")
    again = f.run(f.LocalFile(archive), out, r"/sony/")
    assert again["skipped"] == 1 and again["fetched"] == 1
    assert (out / "data/sony/two.txt").read_text() == "world " * 50


def test_list_only_writes_the_manifest_and_downloads_nothing(archive, tmp_path):
    out = tmp_path / "out"
    summary = f.run(f.LocalFile(archive), out, r"/sony/", list_only=True)
    assert summary["fetched"] == 0 and (out / "MANIFEST.json").is_file()
    assert not (out / "data").exists()


def test_a_member_path_that_escapes_is_refused(tmp_path):
    with pytest.raises(ValueError):
        f.safe_target(tmp_path / "out", "../evil.txt")


def test_not_a_zip_is_an_error(tmp_path):
    bad = tmp_path / "x.zip"
    bad.write_bytes(b"not a zip at all")
    with pytest.raises(ValueError):
        f.read_directory(f.LocalFile(bad))
