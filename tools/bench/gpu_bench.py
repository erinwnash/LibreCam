#!/usr/bin/env python3
"""GPU benchmark runner and regression check (chunk 06G).

Runs `librecam-gpu-bench`, prints the hardware it ran on and the throughput figures, and compares
them with the baselines recorded in docs/perf/baselines.md. Only a large regression (more than
MAX_REGRESSION below the baseline) fails, so run-to-run noise does not. A hardware class with no
baseline yet is reported and passes; record one with --record.

A class is "<device>/<build>", e.g. "cpu/debug" or "vulkan: <GPU name>/release".

Exit: 0 pass, 1 regression, 2 setup error (binary missing, bad output, bad baselines file).
"""
import argparse
import json
import os
import platform
import re
import subprocess
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
BASELINES = REPO / "docs" / "perf" / "baselines.md"
MAX_REGRESSION = 0.30  # Fail only when a figure falls more than this far below its baseline.
METRICS = ("zncc_trackers_per_s", "klt_trackers_per_s", "warp_megapixels_per_s")
BLOCK = re.compile(r"(```json\n)(.*?)(\n```)", re.S)


def find_bench(explicit):
    if explicit:  # An explicit path is never replaced by a guess.
        return explicit if Path(explicit).is_file() else None
    candidates = [os.environ.get("LIBRECAM_GPU_BENCH")]
    for preset in ("linux-release", "linux-debug"):
        candidates.append(REPO / "build" / preset / "src" / "gpu" / "librecam-gpu-bench")
    for candidate in candidates:
        if candidate and Path(candidate).is_file():
            return str(candidate)
    return None


def cpu_model():
    try:
        for line in Path("/proc/cpuinfo").read_text().splitlines():
            if line.startswith("model name"):
                return line.split(":", 1)[1].strip()
    except OSError:
        pass
    return platform.processor() or platform.machine()


def hardware_lines(result):
    lines = [f"host: {platform.system()} {platform.release()} on {cpu_model()}",
             f"build: {result.get('build', '?')}"]
    for kind in ("cpu", "gpu"):
        if kind in result:
            lines.append(f"{kind} device: {result[kind]['device']} ({result[kind]['trackers']} trackers)")
    if "gpu" not in result:
        lines.append("gpu device: none usable (CPU twin only)")
    return lines


def class_name(section, build):
    return f"{section['device']}/{build}"


def load_baselines(path):
    text = Path(path).read_text()
    match = BLOCK.search(text)
    if not match:
        raise ValueError(f"no JSON block in {path}")
    return json.loads(match.group(2))


def save_baselines(path, data):
    text = Path(path).read_text()
    match = BLOCK.search(text)
    block = json.dumps(data, indent=2, sort_keys=True)
    Path(path).write_text(text[:match.start(2)] + block + text[match.end(2):])


def check(result, baselines, max_regression=MAX_REGRESSION):
    """Return (failures, notes): figures below baseline by more than max_regression."""
    failures, notes = [], []
    build = result.get("build", "?")
    for kind in ("cpu", "gpu"):
        if kind not in result:
            continue
        section = result[kind]
        name = class_name(section, build)
        base = baselines.get("classes", {}).get(name)
        if base is None:
            notes.append(f"{name}: no baseline recorded (use --record)")
            continue
        for metric in METRICS:
            if metric not in base or metric not in section["results"]:
                continue
            value, ref = section["results"][metric], base[metric]
            floor = ref * (1.0 - max_regression)
            line = f"{name}: {metric} {value:.4g} (baseline {ref:.4g}, floor {floor:.4g})"
            (failures if value < floor else notes).append(line)
    return failures, notes


def record(result, baselines):
    build = result.get("build", "?")
    for kind in ("cpu", "gpu"):
        if kind in result:
            section = result[kind]
            baselines.setdefault("classes", {})[class_name(section, build)] = {
                m: round(section["results"][m], 3) for m in METRICS if m in section["results"]}
    return baselines


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--bench", help="path to librecam-gpu-bench")
    parser.add_argument("--baselines", default=str(BASELINES))
    parser.add_argument("--record", action="store_true", help="write this run as the baseline")
    parser.add_argument("--trackers", type=int, default=2000)
    parser.add_argument("--cpu-trackers", type=int, default=100)
    parser.add_argument("--repeats", type=int, default=3)
    args = parser.parse_args(argv)

    bench = find_bench(args.bench)
    if not bench:
        print("error: librecam-gpu-bench not found (build it, or pass --bench)", file=sys.stderr)
        return 2
    run = subprocess.run([bench, "--trackers", str(args.trackers), "--cpu-trackers",
                          str(args.cpu_trackers), "--repeats", str(args.repeats)],
                         capture_output=True, text=True)
    if run.returncode != 0:
        print(f"error: benchmark failed: {run.stderr.strip()}", file=sys.stderr)
        return 2
    try:
        result = json.loads(run.stdout)
        baselines = load_baselines(args.baselines)
    except (ValueError, OSError) as e:
        print(f"error: {e}", file=sys.stderr)
        return 2

    for line in hardware_lines(result):
        print(line)
    for kind in ("cpu", "gpu"):
        if kind in result:
            for metric, value in sorted(result[kind]["results"].items()):
                print(f"  {kind}: {metric} = {value:.4g}")
    if args.record:
        save_baselines(args.baselines, record(result, baselines))
        print(f"recorded baselines in {args.baselines}")
        return 0
    failures, notes = check(result, baselines)
    for line in notes:
        print(f"ok: {line}")
    for line in failures:
        print(f"REGRESSION: {line}")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
