"""Tests for the outbound-network check (chunk 14G)."""
import subprocess
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).parent
sys.path.insert(0, str(HERE))
import check_network_calls as net  # noqa: E402


def names(text, suffix):
    patterns = net.patterns_for(f"x{suffix}")
    return [n for _, n in net.scan_text(text, patterns)]


@pytest.mark.parametrize("line", [
    '#include <curl/curl.h>',
    '#  include "curl/easy.h"',
    '#include <QNetworkAccessManager>',
    "QTcpSocket* s;",
    '#include <boost/asio.hpp>',
    '#include <asio.hpp>',
    '#include <sys/socket.h>',
    '#include <winsock2.h>',
    'getaddrinfo(host, port, &h, &r);',
    'HINTERNET h = WinHttpOpen(...)',
    '#include "httplib.h"',
])
def test_cxx_network_use_is_found(line):
    assert names(line, ".cpp")


@pytest.mark.parametrize("line", [
    "import urllib.request",
    "from urllib.request import urlopen",
    "data = urlopen(url).read()",
    "import requests",
    "from httpx import Client",
    "import http.client",
    "import socket",
    "  import ssl",
    "subprocess.run(['curl', '-L', url])".replace("['curl', '-L'", "'curl -L'"),
])
def test_python_network_use_is_found(line):
    assert names(line, ".py"), line


@pytest.mark.parametrize("line,suffix", [
    ("curl -L https://example.org/x", ".sh"),
    ("wget -q $URL", ".sh"),
    ("run: curl https://example.org", ".yml"),
])
def test_script_downloads_are_found(line, suffix):
    assert names(line, suffix)


@pytest.mark.parametrize("line", [
    "#include <vector>",
    "#include <filesystem>",
    "auto url = std::string(\"https://example.org\");",  # a string is not a connection
    "// see https://example.org for the formula",
    "import json",
    "from urllib.parse import quote",
    "curling is a sport",
    "# discuss the socket wrench set",  # prose, not an import
    "uncurled = 1",
])
def test_ordinary_code_is_not_flagged(line):
    assert names(line, ".cpp") == [] and names(line, ".py") == []


def test_build_files():
    patterns = net.patterns_for("CMakeLists.txt")
    assert net.scan_text("find_package(CURL REQUIRED)", patterns) == [(1, "network dependency")]
    assert net.scan_text("find_package(Qt6 COMPONENTS Core Widgets Network)", patterns)
    assert net.scan_text("file(DOWNLOAD https://x y)", patterns)
    assert net.scan_text("FetchContent_Declare(foo)", patterns)
    assert net.scan_text("find_package(Qt6 COMPONENTS Core Widgets)", patterns) == []
    assert net.scan_text('"name": "libcurl"', net.patterns_for("vcpkg.json"))
    assert net.scan_text('"name": "eigen3"', net.patterns_for("vcpkg.json")) == []


def test_documents_and_the_check_itself_are_skipped():
    assert net.skipped("docs/privacy.md")
    assert net.skipped("README.md")
    assert net.skipped("tools/hygiene/check_network_calls.py")
    assert not net.skipped("src/core/x.cpp")


def test_the_downloader_is_allowed_and_nothing_else():
    allow = net.DEFAULT_ALLOW
    assert net.allowed("tools/db/download_lenses.py", allow)
    assert net.allowed("src/core/db_downloader.cpp", allow)
    assert net.allowed("src/app/db/db_download_panel.cpp", allow)
    assert not net.allowed("tools/db/validate_db.py", allow)
    assert not net.allowed("src/core/tracker.cpp", allow)


def git(root, *args):
    subprocess.run(["git", "-C", str(root), *args], check=True, capture_output=True)


@pytest.fixture
def repo(tmp_path):
    git(tmp_path, "init", "-q")
    git(tmp_path, "config", "user.email", "t@example.org")
    git(tmp_path, "config", "user.name", "t")
    return tmp_path


def add(repo, relative, text):
    path = repo / relative
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text, encoding="utf-8")
    git(repo, "add", relative)


def test_check_finds_a_hit_outside_the_downloader(repo):
    add(repo, "src/core/ok.cpp", "#include <vector>\n")
    add(repo, "src/core/phone_home.cpp", "#include <vector>\n#include <curl/curl.h>\n")
    hits = net.check(repo, net.DEFAULT_ALLOW)
    assert hits == [("src/core/phone_home.cpp", 2, "libcurl")]


def test_check_lets_the_downloader_through(repo):
    add(repo, "tools/db/download_lenses.py", "import urllib.request\n")
    add(repo, "src/core/db_downloader.cpp", "#include <curl/curl.h>\n")
    assert net.check(repo, net.DEFAULT_ALLOW) == []


def test_check_ignores_docs_and_unknown_files(repo):
    add(repo, "docs/notes.md", "we use curl https://example.org\n")
    add(repo, "data/readme.txt", "import socket\n")
    assert net.check(repo, net.DEFAULT_ALLOW) == []


def test_main_exit_codes(repo, capsys):
    add(repo, "a.py", "import json\n")
    assert net.main(["--root", str(repo)]) == 0
    assert "OK" in capsys.readouterr().out
    add(repo, "b.py", "import requests\n")
    assert net.main(["--root", str(repo)]) == 1
    err = capsys.readouterr().err
    assert "b.py:1: requests" in err and "FAILED" in err
    assert net.main(["--root", str(repo), "--allow", "b.py"]) == 0


def test_main_outside_a_repository_is_an_error(tmp_path, capsys):
    assert net.main(["--root", str(tmp_path)]) == 2


def test_the_real_repository_is_clean():
    root = Path(__file__).resolve().parents[2]
    assert net.check(root, net.DEFAULT_ALLOW) == []
