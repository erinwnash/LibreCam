"""Dense-matching autotrack for LibreCam, using RoMaV2 (MIT, https://github.com/Parskatt/RoMaV2).

LibreCam starts this script as a separate process (argv only) when the user picks "Track with RoMaV2".
Nothing of RoMaV2 or its weights ships with LibreCam: the user installs it into their own Python
(see docs/user/romav2.md). Its weights and the DINOv3 backbone come under their own terms.

Protocol (version 1). Everything goes over the pipes; the script writes no files.

  stdin   one line of JSON (the request), then for each frame in `frames`, in order, width*height bytes
          of 8-bit grey, row by row.
  stdout  one JSON object per line:
            {"event": "ready", "device": "cuda"}
            {"event": "progress", "done": i, "total": n, "live": k}
            {"event": "tracks", "tracks": [[[frame, x, y, certainty], ...], ...]}
            {"event": "error", "message": "..."}
          Positions are in LibreCam pixels: the centre of the top-left pixel is (0, 0).
  stderr  free text (downloads, warnings); LibreCam shows the last lines when something fails.

Request fields: version, width, height, frames (frame numbers, increasing), target (points to keep
alive), min_distance_px, min_certainty (0..1), fb_px (forward-backward limit in pixels; 0 is off),
setting ("turbo" | "fast" | "base" | "precise"), min_track_length.
"""

from __future__ import annotations

import json
import math
import sys
from dataclasses import dataclass, field
from typing import BinaryIO, Callable, TextIO

PROTOCOL_VERSION = 1


@dataclass
class Request:
    width: int
    height: int
    frames: list[int]
    target: int = 300
    min_distance_px: float = 12.0
    min_certainty: float = 0.5
    fb_px: float = 1.0
    setting: str = "precise"
    min_track_length: int = 5

    @staticmethod
    def parse(line: bytes | str) -> "Request":
        data = json.loads(line)
        if data.get("version") != PROTOCOL_VERSION:
            raise ValueError(f"unsupported request version {data.get('version')!r}")
        req = Request(
            width=int(data["width"]),
            height=int(data["height"]),
            frames=[int(f) for f in data["frames"]],
            target=int(data.get("target", 300)),
            min_distance_px=float(data.get("min_distance_px", 12.0)),
            min_certainty=float(data.get("min_certainty", 0.5)),
            fb_px=float(data.get("fb_px", 1.0)),
            setting=str(data.get("setting", "precise")),
            min_track_length=int(data.get("min_track_length", 5)),
        )
        if req.width <= 0 or req.height <= 0:
            raise ValueError("width and height must be positive")
        if any(b <= a for a, b in zip(req.frames, req.frames[1:])):
            raise ValueError("frames must be increasing")
        if req.setting not in ("turbo", "fast", "base", "precise"):
            raise ValueError(f"unknown setting {req.setting!r}")
        return req


@dataclass
class Track:
    points: list[list[float]] = field(default_factory=list)  # [frame, x, y, certainty]
    alive: bool = True

    @property
    def last(self) -> tuple[float, float]:
        return self.points[-1][1], self.points[-1][2]


@dataclass
class PairMatch:
    """What a matcher found between frame A and frame B, as torch tensors on any device.

    warp_ab: (H, W, 2) where each cell of A lands in B, normalised [-1, 1] (RoMaV2's convention,
             cell centres at -1 + 1/n ... 1 - 1/n). overlap_ab: (H, W) in 0..1.
    warp_ba: (H, W, 2) or None, the same from B to A. score_ab: (H, W) ranking where new points start
             (higher is better), or None to rank by overlap alone.
    """

    warp_ab: object
    overlap_ab: object
    warp_ba: object = None
    score_ab: object = None


Matcher = Callable[[object, object], PairMatch]


def to_normalised(xy, width: int, height: int):
    """LibreCam pixels (centre of the top-left pixel at 0) to grid_sample coordinates."""
    import torch

    scale = torch.tensor([2.0 / width, 2.0 / height], dtype=xy.dtype, device=xy.device)
    return (xy + 0.5) * scale - 1.0


def to_pixels(xy, width: int, height: int):
    import torch

    scale = torch.tensor([width / 2.0, height / 2.0], dtype=xy.dtype, device=xy.device)
    return (xy + 1.0) * scale - 0.5


def sample_field(field_hwc, xy_norm):
    """Bilinear sample of an (H, W, C) field at N normalised points: (N, C)."""
    import torch.nn.functional as F

    grid = xy_norm.reshape(1, 1, -1, 2).to(field_hwc.dtype)
    out = F.grid_sample(field_hwc.permute(2, 0, 1)[None], grid, mode="bilinear", align_corners=False)
    return out[0, :, 0, :].T


class Chainer:
    """Follows points from frame to frame through a dense matcher and starts new ones where few remain."""

    def __init__(self, req: Request):
        self.req = req
        self.tracks: list[Track] = []

    def live(self) -> list[Track]:
        return [t for t in self.tracks if t.alive]

    def seed(self, frame: int, match: PairMatch) -> None:
        """Start points on `frame` (the A side of `match`) until `target` are alive."""
        import torch

        need = self.req.target - len(self.live())
        # Like the built-in autotracker: top up once the count falls 15 % short.
        if need <= 0 or (self.tracks and need < 0.15 * self.req.target):
            return
        overlap = match.overlap_ab
        score = match.score_ab if match.score_ab is not None else overlap
        h, w = overlap.shape
        score = torch.where(overlap >= self.req.min_certainty, score, torch.full_like(score, -math.inf))
        sx, sy = self.req.width / w, self.req.height / h
        # The matcher grid is finer than the spacing, so the best cells bunch together: take the best cell of each
        # spacing-sized block first, then the strongest blocks.
        import torch.nn.functional as F

        bh = max(1, int(self.req.min_distance_px / sy))
        bw = max(1, int(self.req.min_distance_px / sx))
        pooled, where = F.max_pool2d(score[None, None].float(), (bh, bw), stride=(bh, bw), ceil_mode=True,
                                     return_indices=True)
        values, order = torch.sort(pooled.reshape(-1), descending=True, stable=True)
        index = where.reshape(-1)[order][values > -math.inf].cpu().tolist()
        cell = max(self.req.min_distance_px, 1.0)
        grid: dict[tuple[int, int], list[tuple[float, float]]] = {}
        for x, y in (t.last for t in self.live()):
            grid.setdefault((int(x // cell), int(y // cell)), []).append((x, y))
        d2 = self.req.min_distance_px ** 2
        border = 2.0

        def crowded(x: float, y: float, cx: int, cy: int) -> bool:
            for ny in (cy - 1, cy, cy + 1):
                for nx in (cx - 1, cx, cx + 1):
                    for px, py in grid.get((nx, ny), ()):
                        if (px - x) ** 2 + (py - y) ** 2 < d2:
                            return True
            return False

        for i in index:
            if need <= 0:
                break
            gy, gx = divmod(i, w)
            # Cell centre of the matcher grid, in LibreCam pixels.
            x = (gx + 0.5) * sx - 0.5
            y = (gy + 0.5) * sy - 0.5
            if x < border or y < border or x > self.req.width - 1 - border or y > self.req.height - 1 - border:
                continue
            cx, cy = int(x // cell), int(y // cell)
            if crowded(x, y, cx, cy):
                continue
            self.tracks.append(Track(points=[[frame, x, y, float(overlap[gy, gx])]]))
            grid.setdefault((cx, cy), []).append((x, y))
            need -= 1

    def advance(self, frame_b: int, match: PairMatch) -> None:
        """Carry every live point from A to `frame_b`; a point is lost (its track ends) when unsure."""
        import torch

        live = self.live()
        if not live:
            return
        device = match.warp_ab.device
        a = torch.tensor([t.last for t in live], dtype=torch.float32, device=device)
        a_norm = to_normalised(a, self.req.width, self.req.height)
        b_norm = sample_field(match.warp_ab.float(), a_norm)
        certainty = sample_field(match.overlap_ab.float()[..., None], a_norm)[:, 0]
        b = to_pixels(b_norm, self.req.width, self.req.height)
        ok = certainty >= self.req.min_certainty
        ok &= (b[:, 0] >= 0) & (b[:, 1] >= 0) & (b[:, 0] <= self.req.width - 1) & (b[:, 1] <= self.req.height - 1)
        if match.warp_ba is not None and self.req.fb_px > 0:
            back = to_pixels(sample_field(match.warp_ba.float(), b_norm), self.req.width, self.req.height)
            ok &= (back - a).norm(dim=1) <= self.req.fb_px
        for t, keep, pos, c in zip(live, ok.cpu().tolist(), b.cpu().tolist(), certainty.cpu().tolist()):
            if keep:
                t.points.append([frame_b, pos[0], pos[1], c])
            else:
                t.alive = False

    def result(self) -> list[list[list[float]]]:
        return [t.points for t in self.tracks if len(t.points) >= max(2, self.req.min_track_length)]


def romav2_matcher(setting: str) -> tuple[Matcher, object]:
    import torch
    from romav2 import RoMaV2
    from romav2.device import device

    torch.set_float32_matmul_precision("highest")  # RoMaV2's forward refuses anything else
    model = RoMaV2(RoMaV2.Cfg(setting=setting))

    def match(img_a, img_b) -> PairMatch:
        preds = model.match(img_a, img_b)
        overlap = preds["overlap_AB"][0, ..., 0]
        score = overlap
        precision = preds.get("precision_AB")
        if precision is not None:
            # Rank by the weaker direction of the match precision: well-defined spots, not flat ones.
            p = precision[0].float()
            a, b, d = p[..., 0, 0], p[..., 0, 1], p[..., 1, 1]
            weak = 0.5 * (a + d) - torch.sqrt((0.5 * (a - d)) ** 2 + b * b)
            score = overlap * torch.log1p(weak.clamp(min=0))
        warp_ba = preds.get("warp_BA")
        return PairMatch(
            warp_ab=preds["warp_AB"][0],
            overlap_ab=overlap,
            warp_ba=warp_ba[0] if warp_ba is not None else None,
            score_ab=score,
        )

    return match, device


def to_image(gray: bytes, width: int, height: int, device):
    import numpy as np
    import torch

    pixels = np.frombuffer(gray, dtype=np.uint8).reshape(height, width)
    img = torch.from_numpy(pixels.copy()).to(device).float().div_(255.0)
    return img[None, None].expand(1, 3, height, width).contiguous()


def read_exact(stream: BinaryIO, n: int) -> bytes:
    chunks = []
    while n > 0:
        chunk = stream.read(n)
        if not chunk:
            raise EOFError("the frames ended early")
        chunks.append(chunk)
        n -= len(chunk)
    return b"".join(chunks)


def run(stdin: BinaryIO, out: TextIO, make_matcher: Callable[[str], tuple[Matcher, object]]) -> int:
    def emit(obj) -> None:
        out.write(json.dumps(obj, separators=(",", ":")) + "\n")
        out.flush()

    try:
        req = Request.parse(stdin.readline())
        match, device = make_matcher(req.setting)
        emit({"event": "ready", "device": str(device)})
        chain = Chainer(req)
        size = req.width * req.height
        previous = None
        total = len(req.frames)
        for i, frame in enumerate(req.frames):
            image = to_image(read_exact(stdin, size), req.width, req.height, device)
            if previous is not None:
                result = match(previous, image)
                chain.seed(req.frames[i - 1], result)
                chain.advance(frame, result)
            previous = image
            emit({"event": "progress", "done": i + 1, "total": total, "live": len(chain.live())})
        emit({"event": "tracks", "tracks": chain.result()})
        return 0
    except Exception as e:  # reported to LibreCam rather than as a traceback it cannot read
        emit({"event": "error", "message": f"{type(e).__name__}: {e}"})
        return 1


def main() -> int:
    # Libraries that print (downloads, logging set up to stdout) must not mix with the protocol.
    protocol = sys.stdout
    sys.stdout = sys.stderr
    return run(sys.stdin.buffer, protocol, romav2_matcher)


if __name__ == "__main__":
    sys.exit(main())
