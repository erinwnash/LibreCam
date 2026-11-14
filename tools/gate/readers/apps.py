"""Alembic and the three scripted packages: only where an independent reader or the application exists."""
from __future__ import annotations

import shutil

from .common import Check, skipped


def check_alembic(folder, truth) -> Check:
    for tool in ("abcls", "abcdump", "abcconvert"):
        if shutil.which(tool):
            return skipped("alembic", f"{tool} is installed but no comparison with it is written yet")
    try:
        import alembic  # noqa: F401
        return skipped("alembic", "a Python alembic module is installed but no comparison with it is written yet")
    except ImportError:
        return skipped("alembic", "no Alembic reader (abcls, abcdump or the Python module) is installed; "
                                  "the C++ test reads the file back with the library's own reader")


def check_scripts(folder, truth):
    """The Blender, Maya and Houdini scripts have to be run in the application."""
    apps = {"blender": ("blender",), "maya": ("maya", "mayapy"), "houdini": ("hython", "houdini")}
    out = []
    for name, binaries in apps.items():
        found = next((b for b in binaries if shutil.which(b)), None)
        why = (f"{found} is installed but no reader script is written yet" if found
               else f"{name} is not installed; the script has not been run in the application")
        out.append(skipped(name, why))
    return out
