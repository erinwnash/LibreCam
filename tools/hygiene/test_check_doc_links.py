"""Tests for the Markdown link check."""
import subprocess
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).parent
sys.path.insert(0, str(HERE))
import check_doc_links as dl  # noqa: E402


@pytest.mark.parametrize("heading,expected", [
    ("Getting started", "getting-started"),
    ("What `add_case.py` does", "what-add_casepy-does"),
    ("Truth and reference", "truth-and-reference"),
    ("Q&A: 100% sure?", "qa-100-sure"),
    ("**Bold** and _italic_", "bold-and-italic"),
    ("A [link](http://x) here", "a-link-here"),
    ("Données", "données"),
])
def test_slugs_follow_github(heading, expected):
    assert dl.slug(heading) == expected


def test_repeated_headings_get_numbered_anchors():
    text = "# Title\n## Notes\ntext\n## Notes\n## Notes\n"
    assert dl.anchors_of(text) == {"title", "notes", "notes-1", "notes-2"}


def test_headings_in_code_fences_are_not_anchors():
    assert dl.anchors_of("# Real\n```\n# Fake\n```\n") == {"real"}


def test_links_are_found_outside_code_only():
    text = ("[a](one.md) and [b](two.md#x \"title\")\n"
            "`[no](code.md)` is code\n"
            "```\n[no](fenced.md)\n```\n"
            "![img](pic.png)\n"
            "[ref]: three.md\n")
    assert [t for _, t in dl.links_in(text)] == ["one.md", "two.md#x", "pic.png", "three.md"]


def git(root, *args):
    subprocess.run(["git", "-C", str(root), *args], check=True, capture_output=True)


@pytest.fixture
def repo(tmp_path):
    git(tmp_path, "init", "-q")
    return tmp_path


def add(repo, relative, text=""):
    path = repo / relative
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text, encoding="utf-8")
    git(repo, "add", relative)


def run(repo, *argv):
    return dl.main(["--root", str(repo), *argv])


def test_good_links_pass(repo, capsys):
    add(repo, "README.md", "[guide](docs/guide.md) [sec](docs/guide.md#setup) [here](#top)\n"
        "[folder](docs) [pic](docs/pic.png) [web](https://example.org) [mail](mailto:a@b.org)\n"
        "# Top\n")
    add(repo, "docs/guide.md", "# Guide\n## Setup\n[back](../README.md#top)\n")
    add(repo, "docs/pic.png", "x")
    assert run(repo) == 0
    assert "OK" in capsys.readouterr().out


@pytest.mark.parametrize("link,reason", [
    ("[x](missing.md)", "no such file"),
    ("[x](docs/missing.md)", "no such file"),
    ("[x](docs/guide.md#nope)", "no heading"),
    ("[x](#nope)", "no heading"),
    ("[x](../../outside.md)", "outside the repository"),
])
def test_broken_links_are_reported_with_line(repo, capsys, link, reason):
    add(repo, "README.md", f"# Top\n\n{link}\n")
    add(repo, "docs/guide.md", "# Guide\n")
    assert run(repo) == 1
    err = capsys.readouterr().err
    assert "README.md:3:" in err and reason in err


def test_percent_encoded_and_dot_segments(repo):
    add(repo, "a b/note.md", "# N\n")
    add(repo, "README.md", "[n](a%20b/note.md) [n2](./a%20b/../a%20b/note.md)\n")
    assert run(repo) == 0


def test_skip_and_explicit_paths(repo, capsys):
    add(repo, "README.md", "[x](missing.md)\n")
    add(repo, "docs/ok.md", "# fine\n")
    assert run(repo, "--skip", "README.md") == 0
    assert run(repo, "docs/ok.md") == 0
    assert run(repo, "README.md") == 1


def test_non_markdown_files_are_not_scanned(repo):
    add(repo, "notes.txt", "[x](missing.md)\n")
    assert run(repo) == 0


def test_outside_a_repository(tmp_path, capsys):
    assert dl.main(["--root", str(tmp_path)]) == 2


def test_the_real_repository_has_no_broken_links():
    assert dl.main([]) == 0
