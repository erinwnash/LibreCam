"""Find image sequences (plates) under a folder.

A plate is a run of files that differ only in a frame number: ``shot.0001.exr``, ``shot_0001.dpx``,
``shot0001.png``. Files are grouped by folder, the text before the number, and the extension.
Folders whose names start with a dot (such as ``.autotracking``) are not entered.
"""

from __future__ import annotations

import os
import re
from dataclasses import dataclass, field
from typing import Callable, Iterable, Iterator, Optional

#: Extensions treated as frames of a plate.
IMAGE_EXTENSIONS = (".exr", ".dpx", ".tif", ".tiff", ".png", ".jpg", ".jpeg", ".hdr", ".cin")

# prefix, then the frame number, then one extension. The last number before the extension is the frame.
_FRAME = re.compile(r"^(?P<prefix>.*?)(?P<number>\d+)(?P<suffix>\.[^.\\/]+)$")


@dataclass
class Sequence:
    """A run of frames in one folder."""

    folder: str
    prefix: str
    suffix: str
    padding: int  # digits the numbers are padded to; 0 when they are not padded
    frames: list = field(default_factory=list)  # sorted frame numbers

    @property
    def pattern(self) -> str:
        """The path the engine reads the plate with: ``folder/shot.%04d.exr``."""
        number = "%0{}d".format(self.padding) if self.padding else "%d"
        return os.path.join(self.folder, self.prefix + number + self.suffix).replace("\\", "/")

    @property
    def name(self) -> str:
        """A short name: the text before the frame number without trailing separators."""
        stem = self.prefix.rstrip("._- ")
        return _safe(stem) if stem else _safe(os.path.basename(self.folder.rstrip("/\\")) or "plate")

    @property
    def first(self) -> int:
        return self.frames[0]

    @property
    def last(self) -> int:
        return self.frames[-1]

    @property
    def count(self) -> int:
        return len(self.frames)

    def runs(self) -> list:
        """The unbroken stretches of frames as ``(first, last)`` pairs."""
        out = []
        start = previous = None
        for f in self.frames:
            if start is None:
                start = previous = f
            elif f == previous + 1:
                previous = f
            else:
                out.append((start, previous))
                start = previous = f
        if start is not None:
            out.append((start, previous))
        return out

    @property
    def missing(self) -> int:
        """Frame numbers absent between the first and the last."""
        return (self.last - self.first + 1) - self.count if self.frames else 0

    def longest_run(self) -> tuple:
        """The longest unbroken stretch: a stray slate frame far from the rest is left out of it."""
        return max(self.runs(), key=lambda r: (r[1] - r[0], -r[0]))


def _safe(text: str) -> str:
    return "".join(c if (c.isalnum() or c in "._-") else "_" for c in text) or "plate"


def find_sequences(
    root: str,
    min_frames: int = 3,
    max_depth: Optional[int] = None,
    extensions: Iterable = IMAGE_EXTENSIONS,
    on_folder: Optional[Callable] = None,
    should_stop: Optional[Callable] = None,
) -> list:
    """Every sequence of at least ``min_frames`` frames under ``root``, in folder and name order.

    ``max_depth`` counts folder levels below ``root`` (0: only ``root`` itself; None: no limit).
    ``on_folder(path)`` is called for each folder entered and ``should_stop()`` is polled between
    folders, so a window can show progress and cancel a long walk.
    """
    wanted = tuple(e.lower() for e in extensions)
    root = os.path.abspath(root)
    base_depth = root.rstrip("\\/").count(os.sep)
    found = []
    for folder, dirs, files in os.walk(root):
        if should_stop is not None and should_stop():
            break
        depth = folder.rstrip("\\/").count(os.sep) - base_depth
        dirs[:] = sorted(d for d in dirs if not d.startswith("."))
        if max_depth is not None and depth >= max_depth:
            dirs[:] = []
        if on_folder is not None:
            on_folder(folder)
        groups: dict = {}
        for name in files:
            if name.startswith(".") or not name.lower().endswith(wanted):
                continue
            match = _FRAME.match(name)
            if match is None:
                continue
            key = (match.group("prefix"), match.group("suffix"))
            groups.setdefault(key, []).append(match.group("number"))
        for (prefix, suffix), numbers in groups.items():
            if len(numbers) < min_frames:
                continue
            frames = sorted({int(n) for n in numbers})
            if len(frames) < min_frames:
                continue
            lengths = {len(n) for n in numbers}
            # Padded when every number has the same length (and is not a lone digit).
            padding = lengths.pop() if len(lengths) == 1 and max(len(n) for n in numbers) > 1 else 0
            found.append(Sequence(folder=folder, prefix=prefix, suffix=suffix, padding=padding, frames=frames))
    found.sort(key=lambda s: (s.folder.lower(), s.name.lower(), s.suffix.lower()))
    return found


def unique_names(sequences: list) -> list:
    """Names for the sequences that no two share: a repeat gets its folder's name, then a counter."""
    names: list = []
    used: set = set()
    for s in sequences:
        name = s.name
        if name in used:
            folder = _safe(os.path.basename(s.folder.rstrip("/\\")) or "plate")
            name = "{}_{}".format(folder, s.name) if folder != s.name else s.name
        base, n = name, 2
        while name in used:
            name = "{}_{}".format(base, n)
            n += 1
        used.add(name)
        names.append(name)
    return names
