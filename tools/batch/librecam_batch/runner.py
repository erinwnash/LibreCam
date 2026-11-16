"""Find the ``librecam`` program and run a batch with it, line by line."""

from __future__ import annotations

import os
import shutil
import subprocess
import sys
from typing import Callable, Iterable, Optional

_NAMES = ("librecam.exe", "librecam")


def find_librecam(explicit: Optional[str] = None) -> Optional[str]:
    """The program to run: the path given, ``$LIBRECAM``, one on the PATH, or a build in this repo."""
    for candidate in (explicit, os.environ.get("LIBRECAM")):
        if candidate and os.path.isfile(candidate):
            return candidate
    on_path = shutil.which("librecam")
    if on_path:
        return on_path
    here = os.path.dirname(os.path.abspath(__file__))
    repo = os.path.abspath(os.path.join(here, "..", "..", ".."))
    build = os.path.join(repo, "build")
    if os.path.isdir(build):
        found = []
        for folder, _dirs, files in os.walk(os.path.join(build)):
            if os.sep + "cli" in folder and any(n in files for n in _NAMES):
                for n in _NAMES:
                    if n in files:
                        path = os.path.join(folder, n)
                        found.append((os.path.getmtime(path), path))
        if found:
            return max(found)[1]  # the newest build
    return None


def batch_command(exe: str, run_file: str, extra: Iterable = ()) -> list:
    """The command line that runs a run file."""
    return [exe, "batch", run_file, *extra]


def run_batch(exe: str, run_file: str, extra: Iterable = (), on_line: Optional[Callable] = None,
              should_stop: Optional[Callable] = None) -> int:
    """Runs the batch and passes every line it prints to ``on_line``. Returns its exit code (3 when it
    could not be started; the reason goes to ``on_line``). Stops the batch when ``should_stop()``."""
    flags = subprocess.CREATE_NO_WINDOW if sys.platform == "win32" else 0
    try:
        process = subprocess.Popen(batch_command(exe, run_file, extra), stdout=subprocess.PIPE,
                                   stderr=subprocess.STDOUT, text=True, encoding="utf-8", errors="replace",
                                   creationflags=flags)
    except OSError as e:
        if on_line:
            on_line("cannot start {}: {}".format(exe, e))
        return 3
    assert process.stdout is not None
    for line in process.stdout:
        if on_line:
            on_line(line.rstrip("\n"))
        if should_stop is not None and should_stop():
            process.terminate()
            break
    return process.wait()
