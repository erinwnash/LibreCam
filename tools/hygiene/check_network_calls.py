#!/usr/bin/env python3
"""Fail if tracked code can open a network connection outside the database downloader (chunk 14G).

LibreCam collects nothing and talks to no server by default (docs/privacy.md). The one place that
may use the network is the opt-in database downloader. This check looks in every tracked source,
build and script file for the usual ways to reach the network - HTTP and socket libraries, Qt's
network module, `curl` and `wget` - and fails on any hit outside the allowed files, so a stray
call cannot arrive unnoticed. It is a grep, not a proof: it cannot see a call built from strings
or reached through a library it does not know. Reviewers still read the diff.

Documentation (docs/, *.md) is not scanned; this script and its test are exempt because they name
the patterns.

Usage: check_network_calls.py [--root DIR] [--allow GLOB ...]
Exit: 0 clean, 1 hits found (path:line: pattern), 2 usage / git error.
"""
import argparse
import fnmatch
import re
import subprocess
import sys
from pathlib import Path

# (name, regex) per kind of file. Patterns are deliberately plain.
CXX_PATTERNS = [
    ("libcurl", r"#\s*include\s*[<\"]curl/"),
    ("Qt network", r"QtNetwork|QNetworkAccessManager|QNetworkRequest|QTcpSocket|QUdpSocket|QWebSocket|QSslSocket"),
    ("asio", r"#\s*include\s*[<\"](boost/)?asio"),
    ("BSD sockets", r"#\s*include\s*<(sys/socket|netinet/in|arpa/inet|netdb)\.h>"),
    ("Winsock", r"#\s*include\s*<(winsock2?|ws2tcpip)\.h>"),
    ("name lookup", r"\bgetaddrinfo\s*\(|\bgethostbyname\s*\("),
    ("Windows HTTP", r"\bWinHttp\w*|\bWinINet\b|InternetOpen\w*\s*\("),
    ("HTTP library", r"#\s*include\s*[<\"](httplib|cpr/cpr|Poco/Net)"),
]
PY_PATTERNS = [
    ("urllib", r"^\s*(import|from)\s+urllib\.(request|parse\.urlopen)|\burlopen\s*\("),
    ("requests", r"^\s*(import|from)\s+(requests|httpx|aiohttp|urllib3)\b"),
    ("http client", r"^\s*(import|from)\s+http\.(client|server)\b"),
    ("socket", r"^\s*(import|from)\s+(socket|socketserver|ssl|ftplib|smtplib|telnetlib|xmlrpc)\b"),
]
SCRIPT_PATTERNS = [
    ("curl or wget", r"(?<![\w-])(curl|wget)\s+(-|https?:|\$)"),
]
BUILD_PATTERNS = [
    ("network dependency", r"(?i)\b(libcurl|curl|cpr|cpp-httplib|boost-asio|qt6-network|qtnetwork|poco)\b"),
    ("Qt Network component", r"(?i)find_package\s*\(\s*Qt\d?\b[^)]*\bNetwork\b"),
    ("download at configure time", r"(?i)\bfile\s*\(\s*DOWNLOAD\b|\bFetchContent_Declare\b|\bExternalProject_Add\b"),
]
CXX_SUFFIXES = {".c", ".cc", ".cpp", ".cxx", ".h", ".hh", ".hpp", ".hxx", ".mm"}
PY_SUFFIXES = {".py", ".pyi"}
SCRIPT_SUFFIXES = {".sh", ".bash", ".ps1", ".bat", ".cmd", ".yml", ".yaml"}
BUILD_NAMES = {"CMakeLists.txt", "vcpkg.json", "vcpkg-configuration.json"}
BUILD_SUFFIXES = {".cmake"}

# The opt-in database downloader and the opt-in live connection (localhost only, docs/privacy.md) are the allowed
# users of the network.
DEFAULT_ALLOW = [
    "src/app/live/live_server*",
    "src/app/live/qt_network.cmake",
    "tools/live/*",
    "tools/db/download*",
    "src/*/db_download*",
    "src/*/*/db_download*",
    "tools/data/fetch_zip_members.py",  # developer tool, run by hand to fetch research data
]
# These name the patterns on purpose.
EXEMPT = [
    "tools/hygiene/check_network_calls.py",
    "tools/hygiene/test_check_network_calls.py",
]


def patterns_for(path):
    p = Path(path)
    found = []
    if p.suffix in CXX_SUFFIXES:
        found += CXX_PATTERNS
    if p.suffix in PY_SUFFIXES:
        found += PY_PATTERNS + SCRIPT_PATTERNS
    if p.suffix in SCRIPT_SUFFIXES:
        found += SCRIPT_PATTERNS
    if p.name in BUILD_NAMES or p.suffix in BUILD_SUFFIXES:
        found += BUILD_PATTERNS
    return [(n, re.compile(rx)) for n, rx in found]


def skipped(path):
    p = Path(path)
    return p.suffix == ".md" or p.parts[:1] == ("docs",) or path in EXEMPT


def scan_text(text, patterns):
    """(line number, pattern name) for each line matching any pattern."""
    hits = []
    for number, line in enumerate(text.splitlines(), 1):
        for name, rx in patterns:
            if rx.search(line):
                hits.append((number, name))
                break
    return hits


def allowed(path, allow):
    return any(fnmatch.fnmatch(path, pattern) for pattern in allow)


def tracked_files(root):
    run = subprocess.run(["git", "-C", str(root), "ls-files", "-z"], capture_output=True)
    if run.returncode != 0:
        raise RuntimeError(run.stderr.decode("utf-8", "replace").strip() or "git ls-files failed")
    return [f for f in run.stdout.decode("utf-8").split("\0") if f]


def check(root, allow):
    """[(path, line, pattern name)] for every hit outside the allowed files."""
    hits = []
    for path in tracked_files(root):
        if skipped(path) or allowed(path, allow):
            continue
        patterns = patterns_for(path)
        if not patterns:
            continue
        try:
            text = (Path(root) / path).read_text(encoding="utf-8", errors="replace")
        except OSError:
            continue
        hits += [(path, number, name) for number, name in scan_text(text, patterns)]
    return hits


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--root", type=Path, default=Path(__file__).resolve().parents[2])
    parser.add_argument("--allow", action="append", default=None, metavar="GLOB",
                        help="extra allowed path pattern (default: the database downloader)")
    args = parser.parse_args(argv)
    allow = DEFAULT_ALLOW + (args.allow or [])
    try:
        hits = check(args.root, allow)
    except RuntimeError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2
    for path, number, name in hits:
        print(f"{path}:{number}: {name}", file=sys.stderr)
    if hits:
        print(f"network check: FAILED - {len(hits)} hit(s) outside the database downloader and the live connection",
              file=sys.stderr)
        return 1
    print("network check: OK (no network calls outside the database downloader and the live connection)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
