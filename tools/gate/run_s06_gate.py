#!/usr/bin/env python3
"""S06 gate: the GPU path matches the CPU, is fast enough, and the CPU fallback still passes (06H).

  1. Parity: the device, ZNCC, KLT, warp and scheduler tests run on the best available Vulkan
     device, a software one (LIBRECAM_GPU=any) when there is no GPU. A parity test that was
     skipped because no Vulkan device started at all is NOT a pass: the gate fails unless
     --allow-no-gpu says this machine has none (the skip is then printed, never silent).
  2. Fallback: with LIBRECAM_GPU=cpu the whole test suite (ctest) passes. --quick runs only the
     GPU test tags instead.
  3. Throughput: on a real GPU, the ZNCC batch rate covers `interactive_trackers_per_frame` at
     `interactive_fps` (thresholds from docs/perf/baselines.md), and no figure has regressed
     more than 30 % from its recorded baseline. A software device cannot measure that: the check
     is then reported NOT MEASURED, and fails only if the baselines file sets
     `throughput_required` (set it once a reference machine exists).

Exit: 0 pass, 1 a check failed, 2 setup error (binary missing, bad baselines).
"""
import argparse
import json
import os
import re
import subprocess
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "tools" / "bench"))
import gpu_bench  # noqa: E402

GPU_TAGS = "[device],[zncc_parity],[klt_parity],[warp_parity],[scheduler]"
SUMMARY = re.compile(r"test cases:\s*(\d+)\s*\|\s*(\d+) passed(?:\s*\|\s*(\d+) failed)?"
                     r"(?:\s*\|\s*(\d+) skipped)?")
ALL_PASSED = re.compile(r"All tests passed \((\d+) assertions in (\d+) test cases?\)")


def parse_summary(text):
    """Return (cases, passed, failed, skipped) from a Catch2 run's output, or None."""
    m = SUMMARY.search(text)
    if m:
        cases, passed, failed, skipped = (int(g or 0) for g in m.groups())
        return cases, passed, failed, skipped
    m = ALL_PASSED.search(text)
    if m:
        cases = int(m.group(2))
        return cases, cases, 0, 0
    return None


def find(explicit, relative):
    for candidate in [explicit] + [REPO / "build" / p / relative
                                   for p in ("linux-release", "linux-debug")]:
        if candidate and Path(candidate).is_file():
            return str(candidate)
    return None


SOFTWARE = ("llvmpipe", "lavapipe", "swiftshader", "software")


def is_software(device_name):
    return any(word in device_name.lower() for word in SOFTWARE)


def run_tests(binary, tags, env=None):
    run = subprocess.run([binary, tags], capture_output=True, text=True, env=env)
    return run.returncode, parse_summary(run.stdout + run.stderr), run.stdout + run.stderr


def check_parity(binary, allow_no_gpu):
    code, summary, _ = run_tests(binary, GPU_TAGS, dict(os.environ, LIBRECAM_GPU="any"))
    if summary is None:
        return False, "parity: no test summary in the output"
    cases, passed, failed, skipped = summary
    if failed or code not in (0, 4):
        return False, f"parity: {failed} test case(s) failed"
    if skipped:
        message = f"parity: {skipped} GPU test(s) SKIPPED, no usable GPU on this machine"
        return (True, message + " (allowed)") if allow_no_gpu else (False, message)
    return True, f"parity: {passed}/{cases} test cases passed on the GPU and the CPU twin"


def check_fallback(binary, ctest_preset, quick):
    env = dict(os.environ, LIBRECAM_GPU="cpu")
    if quick:
        code, summary, _ = run_tests(binary, GPU_TAGS, env)
        ok = summary is not None and summary[2] == 0 and code in (0, 4)
        return ok, "fallback (quick): GPU test tags pass on the CPU device" if ok else \
            "fallback (quick): failures with LIBRECAM_GPU=cpu"
    run = subprocess.run(["ctest", "--preset", ctest_preset, "--output-on-failure"],
                         capture_output=True, text=True, env=env, cwd=REPO)
    return run.returncode == 0, ("fallback: full ctest passes with LIBRECAM_GPU=cpu"
                                 if run.returncode == 0 else
                                 "fallback: ctest failed with LIBRECAM_GPU=cpu")


def check_throughput(result, baselines, allow_no_gpu):
    gate = baselines.get("gate", {})
    required = gate.get("throughput_required", False)
    if "gpu" not in result:
        message = "throughput: NOT MEASURED, no Vulkan device on this machine"
        return (True, message + " (allowed)") if allow_no_gpu else (False, message)
    device = result["gpu"]["device"]
    if is_software(device) and not required:
        return True, f"throughput: NOT MEASURED, {device} is a software device"
    needed = gate.get("interactive_trackers_per_frame", 5000) * gate.get("interactive_fps", 10)
    rate = result["gpu"]["results"].get("zncc_trackers_per_s", 0.0)
    failures, _ = gpu_bench.check(result, baselines)
    if rate < needed:
        return False, f"throughput: {rate:.0f} ZNCC trackers/s, interactive needs {needed:.0f}"
    if failures:
        return False, "throughput: regression, " + "; ".join(failures)
    return True, f"throughput: {rate:.0f} ZNCC trackers/s (needs {needed:.0f})"


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--tests", help="path to librecam_tests")
    parser.add_argument("--bench", help="path to librecam-gpu-bench")
    parser.add_argument("--baselines", default=str(gpu_bench.BASELINES))
    parser.add_argument("--ctest-preset", default="linux-debug")
    parser.add_argument("--quick", action="store_true", help="fallback check on GPU tags only")
    parser.add_argument("--allow-no-gpu", action="store_true")
    args = parser.parse_args(argv)

    tests = find(args.tests, "tests/librecam_tests")
    bench = gpu_bench.find_bench(args.bench)
    if not tests or not bench:
        print("error: librecam_tests or librecam-gpu-bench not found (build first)", file=sys.stderr)
        return 2
    try:
        baselines = gpu_bench.load_baselines(args.baselines)
    except (ValueError, OSError) as e:
        print(f"error: {e}", file=sys.stderr)
        return 2
    run = subprocess.run([bench, "--trackers", "5000", "--cpu-trackers", "100", "--repeats", "3"],
                         capture_output=True, text=True, env=dict(os.environ, LIBRECAM_GPU="any"))
    if run.returncode != 0:
        print(f"error: benchmark failed: {run.stderr.strip()}", file=sys.stderr)
        return 2
    result = json.loads(run.stdout)
    for line in gpu_bench.hardware_lines(result):
        print(line)

    checks = [check_parity(tests, args.allow_no_gpu),
              check_fallback(tests, args.ctest_preset, args.quick),
              check_throughput(result, baselines, args.allow_no_gpu)]
    for ok, message in checks:
        print(("PASS  " if ok else "FAIL  ") + message)
    return 0 if all(ok for ok, _ in checks) else 1


if __name__ == "__main__":
    sys.exit(main())
