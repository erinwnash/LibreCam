"""Fetch chosen members of a remote zip by HTTP range requests, and keep a manifest that flags
everything not fetched as junk.

  fetch_zip_members.py URL OUT_DIR --keep REGEX [--workers N] [--list-only]

The zip's central directory is read from the tail of the file (Zip64 aware), every member is
classified (`use` when its path matches --keep, otherwise `junk`), and only the `use` members are
downloaded and CRC-checked. OUT_DIR/MANIFEST.json records the decision for every member. Members
already present with the right CRC are skipped, so an interrupted run resumes. Standard library
only; stored and deflate members.
"""
import argparse
import concurrent.futures
import json
import re
import struct
import urllib.request
import zlib
from pathlib import Path


class RemoteFile:
    """Range reads from a URL."""

    def __init__(self, url):
        if not url.lower().startswith("https://"):
            raise ValueError("only https URLs are fetched")
        self.url = url
        req = urllib.request.Request(url, method="HEAD")
        with urllib.request.urlopen(req) as r:
            self.size = int(r.headers["Content-Length"])

    def read(self, start, length):
        req = urllib.request.Request(self.url, headers={"Range": f"bytes={start}-{start + length - 1}"})
        with urllib.request.urlopen(req) as r:
            data = r.read()
        if len(data) != length:
            raise IOError(f"range {start}+{length} returned {len(data)} bytes; server ignores ranges?")
        return data


class LocalFile:
    """The same interface over a local file, for tests."""

    def __init__(self, path):
        self.path = path
        self.size = Path(path).stat().st_size

    def read(self, start, length):
        with open(self.path, "rb") as f:
            f.seek(start)
            return f.read(length)


def read_directory(src):
    """Members of the zip: name, method, compressed size, size, local header offset, crc."""
    tail_len = min(src.size, 262144)
    tail = src.read(src.size - tail_len, tail_len)
    i = tail.rfind(b"PK\x05\x06")
    if i < 0:
        raise ValueError("not a zip: no end-of-central-directory record")
    count, cd_size, cd_off = struct.unpack("<HLL", tail[i + 10:i + 20])
    if 0xFFFFFFFF in (cd_size, cd_off) or count == 0xFFFF:
        j = tail.rfind(b"PK\x06\x06")
        if j < 0:
            raise ValueError("Zip64 record not found in the tail")
        count, cd_size, cd_off = struct.unpack("<QQQ", tail[j + 32:j + 56])
    cd = src.read(cd_off, cd_size)
    members, p = [], 0
    while p < len(cd) and cd[p:p + 4] == b"PK\x01\x02":
        (_, _, _, flags, method, _, _, crc, csz, usz, nl, el, cl, _, _, _, lho) = struct.unpack(
            "<4sHHHHHHLLLHHHHHLL", cd[p:p + 46])
        raw = cd[p + 46:p + 46 + nl]
        name = raw.decode("utf-8" if flags & 0x800 else "cp437", "replace")
        extra = cd[p + 46 + nl:p + 46 + nl + el]
        if 0xFFFFFFFF in (usz, csz, lho):
            q = 0
            while q < len(extra):
                hid, hs = struct.unpack("<HH", extra[q:q + 4])
                if hid == 1:
                    f, k = extra[q + 4:q + 4 + hs], 0
                    if usz == 0xFFFFFFFF:
                        usz, k = struct.unpack("<Q", f[k:k + 8])[0], k + 8
                    if csz == 0xFFFFFFFF:
                        csz, k = struct.unpack("<Q", f[k:k + 8])[0], k + 8
                    if lho == 0xFFFFFFFF:
                        lho = struct.unpack("<Q", f[k:k + 8])[0]
                q += 4 + hs
        members.append({"name": name, "method": method, "csize": csz, "usize": usz, "offset": lho,
                        "crc": crc})
        p += 46 + nl + el + cl
    if len(members) != count:
        raise ValueError(f"central directory has {len(members)} members, header says {count}")
    return members


def safe_target(out_dir, name):
    target = (out_dir / name).resolve()
    if out_dir.resolve() not in target.parents:
        raise ValueError(f"member path escapes the output directory: {name}")
    return target


def fetch_member(src, m, out_dir):
    """Download one member and check its CRC. Returns 'skipped' or 'fetched'."""
    target = safe_target(out_dir, m["name"])
    if m["name"].endswith("/"):
        target.mkdir(parents=True, exist_ok=True)
        return "skipped"
    if target.is_file() and target.stat().st_size == m["usize"]:
        if zlib.crc32(target.read_bytes()) == m["crc"]:
            return "skipped"
    header = src.read(m["offset"], 30)
    if header[:4] != b"PK\x03\x04":
        raise ValueError(f"bad local header for {m['name']}")
    nl, el = struct.unpack("<HH", header[26:30])
    data = src.read(m["offset"] + 30 + nl + el, m["csize"])
    if m["method"] == 0:
        raw = data
    elif m["method"] == 8:
        raw = zlib.decompress(data, -15)
    else:
        raise ValueError(f"unsupported compression {m['method']} for {m['name']}")
    if zlib.crc32(raw) != m["crc"] or len(raw) != m["usize"]:
        raise ValueError(f"checksum mismatch for {m['name']}")
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_bytes(raw)
    return "fetched"


def run(src, out_dir, keep, workers=4, list_only=False):
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    pattern = re.compile(keep)
    members = read_directory(src)
    manifest = []
    for m in members:
        status = "use" if pattern.search(m["name"]) or m["name"].endswith("/") else "junk"
        manifest.append({"name": m["name"], "status": status, "size": m["usize"], "crc32": m["crc"]})
    (out_dir / "MANIFEST.json").write_text(json.dumps(
        {"keep": keep, "members": manifest}, indent=1))
    wanted = [m for m, e in zip(members, manifest) if e["status"] == "use"]
    summary = {"members": len(members), "use": len(wanted),
               "junk": sum(1 for e in manifest if e["status"] == "junk"),
               "use_bytes": sum(m["csize"] for m in wanted), "fetched": 0, "skipped": 0}
    if list_only:
        return summary
    with concurrent.futures.ThreadPoolExecutor(workers) as pool:
        for outcome in pool.map(lambda m: fetch_member(src, m, out_dir), wanted):
            summary[outcome] += 1
    return summary


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("url")
    ap.add_argument("out")
    ap.add_argument("--keep", required=True, help="regex a member path must match to be kept")
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--list-only", action="store_true")
    a = ap.parse_args()
    src = LocalFile(a.url) if Path(a.url).is_file() else RemoteFile(a.url)
    print(json.dumps(run(src, a.out, a.keep, a.workers, a.list_only)))


if __name__ == "__main__":
    main()
