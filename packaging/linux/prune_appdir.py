#!/usr/bin/env python3
"""Trim an AppDir made by linuxdeploy to what LibreCam needs (packaging/linux/appimage.sh).

linuxdeploy's Qt plugin copies every plugin the system's Qt has in the folders it deploys, and
some of those are not Qt's own: a desktop's image-format plugins pull in its whole framework and
the libraries under it, none of which LibreCam uses or has a notice for. This keeps the plugins
listed in KEEP_PLUGINS, then removes every library in usr/lib that nothing kept needs (the closure
of DT_NEEDED from usr/bin, the OFX plugin and the kept plugins) and the system libraries in
SYSTEM_LIBS, which the system provides.

    prune_appdir.py APPDIR [--dry-run]

Prints what it removed. Exit 0 done, 2 usage.
"""

import argparse
import fnmatch
import re
import subprocess
import sys
from pathlib import Path

# Qt's own plugins the window needs: X11 and Wayland windows and their GL integration, the compose
# key, the SVG icon engine, and Qt's own image formats. Anything else in usr/plugins goes.
KEEP_PLUGINS = [
    "platforms/libqxcb.so",
    "platforms/libqwayland*.so",
    "platforms/libqoffscreen.so",
    "platforms/libqminimal.so",
    "xcbglintegrations/*",
    "wayland-shell-integration/libxdg-shell.so",
    "wayland-decoration-client/libbradient.so",
    "wayland-graphics-integration-client/*",
    "platforminputcontexts/libcomposeplatforminputcontextplugin.so",
    "iconengines/libqsvgicon.so",
    "imageformats/libqsvg.so",
    "imageformats/libqjpeg.so",
    "imageformats/libqgif.so",
    "imageformats/libqico.so",
]

# Libraries every desktop Linux has, with stable sonames, that are not bundled: the system's copy is used.
# glib, systemd and dbus are LGPL or GPL-dual and not approved for bundling (THIRD_PARTY_NOTICES.md), so
# they stay out even though Qt needs them; libcap comes in through systemd.
SYSTEM_LIBS = ["libglib-2.0.so*", "libgobject-2.0.so*", "libgio-2.0.so*", "libgmodule-2.0.so*",
               "libsystemd.so*", "libdbus-1.so*", "libcap.so*"]

NEEDED = re.compile(r"\(NEEDED\)\s+Shared library: \[([^\]]+)\]")


def needed(path):
    run = subprocess.run(["readelf", "-d", str(path)], capture_output=True, text=True)
    return NEEDED.findall(run.stdout) if run.returncode == 0 else []


def is_elf(path):
    try:
        with open(path, "rb") as f:
            return f.read(4) == b"\x7fELF"
    except OSError:
        return False


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("appdir", type=Path)
    parser.add_argument("--dry-run", action="store_true")
    args = parser.parse_args(argv)
    usr = args.appdir / "usr"
    if not (usr / "bin").is_dir():
        print(f"not an AppDir: {args.appdir}", file=sys.stderr)
        return 2

    removed = []
    plugins = usr / "plugins"
    kept_plugins = []
    if plugins.is_dir():
        for p in sorted(plugins.rglob("*.so")):
            rel = p.relative_to(plugins).as_posix()
            if any(fnmatch.fnmatch(rel, pat) for pat in KEEP_PLUGINS):
                kept_plugins.append(p)
            else:
                removed.append(p)

    roots = [p for p in (usr / "bin").iterdir() if p.is_file() and is_elf(p)]
    roots += [p for p in (usr / "OFX").rglob("*.ofx")] if (usr / "OFX").is_dir() else []
    roots += kept_plugins
    lib = usr / "lib"
    by_name = {p.name: p for p in lib.iterdir()} if lib.is_dir() else {}
    reachable = set()
    todo = list(roots)
    def system(name):
        return any(fnmatch.fnmatch(name, pat) for pat in SYSTEM_LIBS)

    while todo:
        for name in needed(todo.pop()):
            if name in by_name and name not in reachable and not system(name):
                reachable.add(name)
                todo.append(by_name[name])
    for name, p in sorted(by_name.items()):
        if name not in reachable and is_elf(p):
            removed.append(p)

    for p in removed:
        print(f"removed {p.relative_to(args.appdir)}")
        if not args.dry_run:
            p.unlink()
    print(f"{len(removed)} file(s) removed, {len(reachable)} librar(ies) kept")
    return 0


if __name__ == "__main__":
    sys.exit(main())
