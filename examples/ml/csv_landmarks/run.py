"""A LibreCam landmarks plugin with no model: it answers from landmarks.csv in its own folder.

It shows the plugin protocol (docs/ml/plugins.md) end to end, and is useful as it is: run any face or object
landmark detector yourself, write what it finds as

    frame,name,x,y,confidence
    1001,nose_tip,812.4,430.1,0.93

(pixel centres at whole numbers, y down, the names as in librecam-ml.json), and LibreCam takes it in as a proposal.
A plugin with a real model reads the frames listed in the request instead (with ONNX Runtime, say) and answers the
same way. Standard library only.
"""
from __future__ import annotations

import csv
import json
import sys
from pathlib import Path


def main() -> int:
    request = json.load(sys.stdin)
    if request.get("protocol") != 1:
        print("this plugin speaks protocol 1", file=sys.stderr)
        return 2
    wanted = {f["frame"] for f in request.get("frames", [])}
    names = {l["name"] for l in json.loads((Path(__file__).parent / "librecam-ml.json").read_text())["landmarks"]}
    source = Path(__file__).parent / "landmarks.csv"
    if not source.is_file():
        print(f"no {source.name} beside the plugin: write one with your landmark tool first", file=sys.stderr)
        return 1
    by_frame: dict[int, list[dict]] = {}
    with source.open(newline="", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            frame = int(row["frame"])
            if frame not in wanted or row["name"] not in names:
                continue
            by_frame.setdefault(frame, []).append({
                "name": row["name"],
                "x": float(row["x"]),
                "y": float(row["y"]),
                "confidence": float(row.get("confidence") or 1.0),
            })
    answer = {"protocol": 1,
              "frames": [{"frame": frame, "landmarks": marks} for frame, marks in sorted(by_frame.items())]}
    json.dump(answer, sys.stdout)
    return 0


if __name__ == "__main__":
    sys.exit(main())
