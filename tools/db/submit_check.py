"""Checks for community lens-data submissions (chunk 12M).

A submission is a calibration profile (docs/schema/calibration_profile.v0.schema.json) that has been
through the anonymiser. This tool decides whether it can go into review:

  schema        the profile and the lens profile inside it match their schemas
  anonymised    the file says so, and nothing identifying is left in it
  identity      lens maker and model and the lens setting are given, so the data can be found
  provenance    the values were measured, not guessed or inherited
  bounds        parameters are finite and plausible; the covariance is symmetric and positive
                semi-definite
  residual      the fit quality is recorded and good enough
  duplicates    not the same data as an existing record or another submission
  sign-off      the commit message carries a Signed-off-by line (the Developer Certificate of
                Origin), and the licence offered is one the lens database accepts

Errors stop a submission; warnings are for the reviewer. Nothing here uploads anything.

Usage: submit_check.py [--existing DIR ...] [--commit-message FILE] [--licence ID]
                       [--max-rms PX] FILE [FILE ...]
Exit status: 0 no errors, 1 errors, 2 usage or unreadable input.
"""
import argparse
import copy
import hashlib
import json
import math
import re
import sys
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from validate_db import schema_errors  # noqa: E402

ROOT = HERE.parents[1]
SCHEMA_DIR = ROOT / "docs" / "schema"
DEFAULT_EXISTING = ROOT / "data" / "lenses"

MAX_ABS_PARAMETER = 10.0  # beyond this a distortion coefficient is not a lens
WARN_ABS_PARAMETER = 2.0
DEFAULT_MAX_RMS_PX = 1.0
WARN_RMS_PX = 0.5
DUPLICATE_FOCAL_FRACTION = 0.01
DUPLICATE_SETTING_FRACTION = 0.05
DUPLICATE_PARAM_TOLERANCE = 1e-3
SYMMETRY_TOLERANCE = 1e-9
RECOGNISED_TOP_LEVEL = {
    "schema_version", "anonymised", "lens", "setting", "squeeze", "camera", "profile", "capture",
    "notes",
}
IDENTIFYING_CAPTURE_FIELDS = ("created", "author", "host")
SIGNOFF = re.compile(r"^Signed-off-by: \S.* <[^<>@\s]+@[^<>@\s]+>\s*$", re.MULTILINE)
PATH_LIKE = re.compile(r"(?:[A-Za-z]:\\|\\\\|(?<![\w.])/(?:home|Users|mnt|tmp|var|etc|media)\b|~/)")
EMAIL_LIKE = re.compile(r"[^\s@]+@[^\s@]+\.[^\s@]+")


class Report:
    def __init__(self):
        self.errors = []
        self.warnings = []

    def error(self, check, message):
        self.errors.append(f"{check}: {message}")

    def warn(self, check, message):
        self.warnings.append(f"{check}: {message}")

    @property
    def ok(self):
        return not self.errors


def load_schema():
    """The calibration profile schema with its lens-profile reference filled in."""
    calibration = json.loads((SCHEMA_DIR / "calibration_profile.v0.schema.json").read_text("utf-8"))
    lens = json.loads((SCHEMA_DIR / "lens_profile.v0.schema.json").read_text("utf-8"))
    calibration = copy.deepcopy(calibration)
    calibration["properties"]["profile"] = lens
    return calibration


def accepted_licences():
    schema = json.loads((SCHEMA_DIR / "lens_db.v0.schema.json").read_text("utf-8"))
    return list(schema["$defs"]["lens"]["properties"]["licence"]["enum"])


def _number(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool)


def _norm(text):
    return " ".join(str(text).lower().split())


# -- individual checks --------------------------------------------------------------------------

def check_schema(doc, report, schema):
    errors = schema_errors(doc, schema)
    for e in errors:
        report.error("schema", e)
    return not errors


def check_anonymised(doc, report):
    if doc.get("anonymised") is not True:
        report.error("anonymised", "the file is not marked anonymised: true; run the anonymiser first")
    capture = doc.get("capture", {})
    for field in IDENTIFYING_CAPTURE_FIELDS:
        if capture.get(field):
            report.error("anonymised", f"capture.{field} is still present")
    if capture.get("source_files"):
        report.error("anonymised", "capture.source_files still lists file paths")
    if doc.get("lens", {}).get("serial"):
        report.error("anonymised", "lens.serial identifies one physical lens and its owner")
    unknown = sorted(set(doc) - RECOGNISED_TOP_LEVEL)
    if unknown:
        report.error("anonymised", "fields the anonymiser would have dropped: " + ", ".join(unknown))
    notes = doc.get("notes", "")
    if PATH_LIKE.search(notes):
        report.error("anonymised", "the notes contain a file path")
    if EMAIL_LIKE.search(notes):
        report.error("anonymised", "the notes contain an e-mail address")


def check_identity(doc, report):
    lens = doc.get("lens", {})
    for field in ("maker", "model"):
        if not str(lens.get(field, "")).strip():
            report.error("identity", f"lens.{field} is missing")
    if "focal_mm" not in doc.get("setting", {}):
        report.error("identity", "setting.focal_mm is missing: say what focal length this is")
    if not str(lens.get("mount", "")).strip():
        report.warn("identity", "lens.mount is missing")


def check_provenance(doc, report):
    prov = doc["profile"].get("provenance")
    if prov != "measured":
        report.error("provenance", f"a submission must be measured, not '{prov}'")


def _cholesky_ok(matrix):
    """True when the symmetric matrix is positive semi-definite (small negative pivots allowed)."""
    n = len(matrix)
    scale = max((abs(matrix[i][i]) for i in range(n)), default=0.0) or 1.0
    eps = 1e-10 * scale
    lower = [[0.0] * n for _ in range(n)]
    for i in range(n):
        for j in range(i + 1):
            total = matrix[i][j] - sum(lower[i][k] * lower[j][k] for k in range(j))
            if i == j:
                if total < -eps:
                    return False
                lower[i][j] = math.sqrt(max(total, 0.0))
            else:
                lower[i][j] = total / lower[j][j] if lower[j][j] > eps else 0.0
    return True


def check_bounds(doc, report):
    profile = doc["profile"]
    params = profile["parameters"]
    for i, v in enumerate(params):
        if not math.isfinite(v):
            report.error("bounds", f"parameters[{i}] is not finite")
        elif abs(v) > MAX_ABS_PARAMETER:
            report.error("bounds", f"parameters[{i}] = {v} is implausibly large")
        elif abs(v) > WARN_ABS_PARAMETER:
            report.warn("bounds", f"parameters[{i}] = {v} is large; check the fit")
    squeeze = doc.get("squeeze")
    if squeeze is not None and not 0.25 <= squeeze <= 4.0:
        report.error("bounds", f"squeeze {squeeze} is outside 0.25 to 4")
    cov = profile.get("covariance")
    if not cov:
        report.warn("bounds", "no covariance: the data cannot be weighted as a prior")
        return
    n = len(params)
    if len(cov) != n or any(len(row) != n for row in cov):
        report.error("bounds", f"covariance is not {n} x {n}")
        return
    if any(not math.isfinite(x) for row in cov for x in row):
        report.error("bounds", "covariance has non-finite entries")
        return
    for i in range(n):
        for j in range(i + 1, n):
            if abs(cov[i][j] - cov[j][i]) > SYMMETRY_TOLERANCE * (1 + abs(cov[i][j])):
                report.error("bounds", "covariance is not symmetric")
                return
    if any(cov[i][i] < 0 for i in range(n)):
        report.error("bounds", "covariance has a negative variance")
    elif not _cholesky_ok(cov):
        report.error("bounds", "covariance is not positive semi-definite")
    elif all(cov[i][i] == 0 for i in range(n)):
        report.warn("bounds", "covariance is all zero: the fit claims no uncertainty")


def check_residual(doc, report, max_rms):
    fit = doc["profile"].get("calibration")
    if not isinstance(fit, dict) or "rms_px" not in fit:
        report.error("residual", "the fit quality (calibration.rms_px) is not recorded")
        return
    rms = fit["rms_px"]
    if not _number(rms) or not math.isfinite(rms) or rms < 0:
        report.error("residual", f"calibration.rms_px = {rms!r} is not a valid residual")
        return
    if rms > max_rms:
        report.error("residual", f"RMS residual {rms:.3f} px is above the limit of {max_rms} px")
    elif rms > WARN_RMS_PX:
        report.warn("residual", f"RMS residual {rms:.3f} px is high; it may be worth recalibrating")
    views = fit.get("views_used")
    if views is not None and views < 3:
        report.warn("residual", f"only {views} view(s) were used; several angles give a better lens")


def content_key(doc):
    """What makes two submissions the same data: the lens, the setting and the numbers."""
    lens = doc.get("lens", {})
    material = {
        "maker": _norm(lens.get("maker", "")),
        "model": _norm(lens.get("model", "")),
        "setting": doc.get("setting", {}),
        "model_id": doc["profile"]["model"],
        "parameters": [round(float(p), 9) for p in doc["profile"]["parameters"]],
    }
    return hashlib.sha256(json.dumps(material, sort_keys=True).encode()).hexdigest()


def _close(a, b, fraction):
    return abs(a - b) <= fraction * max(abs(a), abs(b))


def check_duplicates(doc, report, others):
    """`others` is a list of (name, doc) pairs: existing records and other submissions."""
    key = content_key(doc)
    lens = doc.get("lens", {})
    mine = (_norm(lens.get("maker", "")), _norm(lens.get("model", "")))
    focal = doc.get("setting", {}).get("focal_mm")
    params = doc["profile"]["parameters"]
    for name, other in others:
        if "profile" in other and content_key(other) == key:
            report.error("duplicates", f"identical to {name}")
            continue
        olens = other.get("lens", {})
        if (_norm(olens.get("maker", "")), _norm(olens.get("model", ""))) != mine:
            continue
        ofocal = other.get("setting", {}).get("focal_mm")
        if focal is None or ofocal is None or not _close(focal, ofocal, DUPLICATE_FOCAL_FRACTION):
            continue
        same_setting = all(
            _close(doc["setting"][k], other["setting"][k], DUPLICATE_SETTING_FRACTION)
            for k in ("focus_m", "aperture")
            if k in doc.get("setting", {}) and k in other.get("setting", {})
        )
        oparams = other.get("profile", {}).get("parameters", [])
        if same_setting and len(oparams) == len(params) and all(
            abs(a - b) <= DUPLICATE_PARAM_TOLERANCE for a, b in zip(params, oparams)
        ):
            report.warn("duplicates", f"very close to {name}: same lens, setting and parameters")
        elif same_setting:
            report.warn("duplicates", f"{name} already covers this lens at this setting; "
                                       "review whether this adds anything")


def check_signoff(commit_message, licence, report):
    if commit_message is None:
        report.error("sign-off", "no commit message given to check for a Signed-off-by line")
    elif not SIGNOFF.search(commit_message):
        report.error("sign-off", "the commit message has no 'Signed-off-by: Name <email>' line "
                                  "(Developer Certificate of Origin)")
    accepted = accepted_licences()
    if licence is None:
        report.error("sign-off", "no licence stated; offer the data under one of " + ", ".join(accepted))
    elif licence not in accepted:
        report.error("sign-off", f"licence '{licence}' is not accepted; use one of " + ", ".join(accepted))


# -- driver ---------------------------------------------------------------------------------------

def load_existing(dirs):
    """Existing lens records, reshaped like submissions so they compare."""
    out = []
    for d in dirs:
        d = Path(d)
        if not d.is_dir():
            continue
        for path in sorted(d.glob("*.yaml")):
            try:
                doc = yaml.safe_load(path.read_text("utf-8")) or {}
            except yaml.YAMLError:
                continue
            for record in doc.get("records", []) if isinstance(doc, dict) else []:
                samples = record.get("distortion", {}).get("samples", [])
                for sample in samples:
                    out.append((f"{path.name}:{record.get('id')}", {
                        "lens": {"maker": record.get("maker", ""), "model": record.get("model", "")},
                        "setting": sample.get("at", {}) and {
                            "focal_mm": sample["at"].get("focal_mm"),
                            **{k: sample["at"][k] for k in ("focus_m", "aperture") if k in sample["at"]},
                        },
                        "profile": {"model": record.get("distortion", {}).get("model", {}),
                                    "parameters": sample.get("parameters", [])},
                    }))
    return out


def check_submission(doc, others=(), commit_message=None, licence=None, max_rms=DEFAULT_MAX_RMS_PX,
                     schema=None):
    report = Report()
    if not isinstance(doc, dict):
        report.error("schema", "the file is not a JSON object")
        return report
    if not check_schema(doc, report, schema or load_schema()):
        check_signoff(commit_message, licence, report)
        return report  # the other checks assume a well-formed file
    check_anonymised(doc, report)
    check_identity(doc, report)
    check_provenance(doc, report)
    check_bounds(doc, report)
    check_residual(doc, report, max_rms)
    check_duplicates(doc, report, list(others))
    check_signoff(commit_message, licence, report)
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("files", nargs="+", type=Path)
    parser.add_argument("--existing", action="append", type=Path, default=None,
                        help="directory of lens YAML records to compare with (default data/lenses)")
    parser.add_argument("--commit-message", type=Path, help="file holding the commit message")
    parser.add_argument("--licence", help="SPDX id the data is offered under")
    parser.add_argument("--max-rms", type=float, default=DEFAULT_MAX_RMS_PX)
    args = parser.parse_args(argv)

    message = None
    if args.commit_message is not None:
        try:
            message = args.commit_message.read_text("utf-8")
        except OSError as exc:
            print(f"cannot read the commit message: {exc}", file=sys.stderr)
            return 2
    docs = []
    for path in args.files:
        try:
            docs.append((path.name, json.loads(path.read_text("utf-8"))))
        except (OSError, ValueError) as exc:
            print(f"{path}: cannot read as JSON: {exc}", file=sys.stderr)
            return 2

    existing = load_existing(args.existing if args.existing is not None else [DEFAULT_EXISTING])
    schema = load_schema()
    failed = False
    for i, (name, doc) in enumerate(docs):
        others = list(existing) + [(n, d) for j, (n, d) in enumerate(docs) if j != i]
        report = check_submission(doc, others, message, args.licence, args.max_rms, schema)
        for w in report.warnings:
            print(f"{name}: warning: {w}")
        for e in report.errors:
            print(f"{name}: ERROR: {e}", file=sys.stderr)
        print(f"{name}: {'OK' if report.ok else 'FAILED'}"
              f" ({len(report.errors)} error(s), {len(report.warnings)} warning(s))")
        failed = failed or not report.ok
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
