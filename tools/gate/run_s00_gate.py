#!/usr/bin/env python3
"""S00 gate: prove the measuring stick works end to end (chunk 00G).

1. Generate a noiseless synthetic shot (tools/synth/synth_v0.py).
2. Run librecam-validate with the identity-truth solver: every metric must be ~0.
3. Run it with the seeded perturbed-truth solver: metrics must match recorded golden values.
4. Run it with a deliberately tight threshold: it must exit 1 (thresholds are enforced).

Exit code 0 only if all of the above hold. Uses argv lists only (no shell strings).
"""
import argparse
import json
import subprocess
import sys
import tempfile
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
SYNTH = REPO / "tools" / "synth" / "synth_v0.py"

SYNTH_ARGS = ["--seed", "1", "--frames", "30", "--points", "80", "--noise", "0"]
PERTURBED_ARGS = ["--solver", "perturbed-truth", "--seed", "1", "--noise", "0.02"]

IDENTITY_ABS_TOL = 1e-9
# Golden values for SYNTH_ARGS + PERTURBED_ARGS, recorded on first implementation (2026-11-09).
GOLDEN = {
    "reprojection_rms_px": 18.120667225877302,
    "abs_translation_rmse": 0.0351817748090828,
    "abs_rotation_mean_deg": 0.18906875297598874,
    "rel_translation_rmse": 0.051134931760012006,
    "rel_rotation_mean_deg": 0.2283017154279757,
    "point_rmse": 0.07482078116269453,
}
GOLDEN_REL_TOL = 1e-3


def check_identity(metrics):
    """Return a list of failure strings for an identity-truth result."""
    failures = []
    for name in GOLDEN:
        if abs(metrics[name]) > IDENTITY_ABS_TOL:
            failures.append(f"identity {name} = {metrics[name]:.3e} exceeds {IDENTITY_ABS_TOL:.0e}")
    return failures


def check_perturbed(metrics):
    """Return a list of failure strings for a perturbed-truth result."""
    failures = []
    for name, expected in GOLDEN.items():
        got = metrics[name]
        if abs(got - expected) > GOLDEN_REL_TOL * abs(expected):
            failures.append(f"perturbed {name} = {got!r}, expected {expected!r} (rel tol {GOLDEN_REL_TOL})")
    return failures


def find_validate_binary(explicit):
    if explicit:
        return Path(explicit)
    names = ["librecam-validate.exe", "librecam-validate"]
    for build in sorted((REPO / "build").glob("*")):
        for sub in (Path("src/validate"), Path("src/validate/Debug"), Path("src/validate/Release")):
            for name in names:
                candidate = build / sub / name
                if candidate.is_file():
                    return candidate
    return None


def run_validate(binary, project, truth, extra):
    cmd = [str(binary), str(project), str(truth), *extra]
    proc = subprocess.run(cmd, capture_output=True, text=True)
    return proc.returncode, proc.stdout, proc.stderr


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--validate-bin", help="path to librecam-validate (default: search build/)")
    args = ap.parse_args(argv)

    binary = find_validate_binary(args.validate_bin)
    if binary is None or not binary.is_file():
        print("S00 gate: FAILED - librecam-validate not found; build it first or pass --validate-bin")
        return 2

    failures = []
    with tempfile.TemporaryDirectory() as tmp:
        subprocess.run([sys.executable, "-I", str(SYNTH), *SYNTH_ARGS, "--out", tmp], check=True)
        project = Path(tmp) / "project.json"
        truth = Path(tmp) / "truth.json"

        code, out, err = run_validate(binary, project, truth, ["--solver", "identity-truth"])
        if code != 0:
            failures.append(f"identity-truth run exited {code}: {err.strip()}")
        else:
            failures += check_identity(json.loads(out)["metrics"])

        code, out, err = run_validate(binary, project, truth, PERTURBED_ARGS)
        if code != 0:
            failures.append(f"perturbed-truth run exited {code}: {err.strip()}")
        else:
            failures += check_perturbed(json.loads(out)["metrics"])

        code, _, _ = run_validate(binary, project, truth, [*PERTURBED_ARGS, "--max-point-rmse", "0.0001"])
        if code != 1:
            failures.append(f"tight threshold should exit 1, got {code}")

    if failures:
        print("S00 gate: FAILED")
        for f in failures:
            print("  -", f)
        return 1
    print("S00 gate: PASSED (identity ~0, perturbed matches golden, thresholds enforced)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
