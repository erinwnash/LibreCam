# Lens profile and calibration profile

Two files describe a lens. A **lens profile** is the lens model and its numbers. A **calibration
profile** wraps a lens profile with what it was measured on and how, and is the file people share.

## Lens profile

Schema: `docs/schema/lens_profile.v0.schema.json`; code: `src/core/lens_profile.cpp`.

| Field | Required | Meaning |
|---|---|---|
| `schema_version` | yes | `"0.1"` now. |
| `model` | yes | `{id, version}`: the lens model (`brown_conrady`, `division`, `rational`, `anamorphic`, `fisheye_*`, `tilt_shift`, ...) and the version of its formulation. A version number means the formula never changes under it. |
| `parameters` | yes | The parameter values in the model's order. The count must be one the model can have. |
| `parameter_meta` | no | Name, unit, default, bounds and default prior sigma for each parameter, for readers that do not know the model. |
| `covariance` | no | Symmetric covariance of the parameters. Absent when unknown. |
| `priors` | no | Named soft priors on parameter blocks, as in the project file. |
| `provenance` | yes | Where the numbers came from: `measured`, `community`, `family`, `generic`, `solved` or `estimated`. |

Any other field is kept and written back. A profile naming a model this build does not have is
still read: the numbers are data, and the model may come from a newer build or a plugin.

**Provenance is honest.** A guessed value stays `estimated` through every edit. `measured` means a
calibration of this lens; `community` means someone else's measurement; `family` and `generic` are
the best the database has for the lens type. Tools show the provenance and never present a
database value as exact.

## Calibration profile

Schema: `docs/schema/calibration_profile.v0.schema.json`; code: `src/core/calib_profile.cpp`.

| Field | Meaning |
|---|---|
| `schema_version` | `"0.1"`. |
| `profile` | The lens profile above. Required. |
| `lens` | `maker`, `model`, `mount`, `serial`. The serial identifies one physical lens. |
| `setting` | The lens state it was measured at: `focal_mm`, `focus_m`, `aperture`. |
| `squeeze` | Anamorphic squeeze factor. |
| `camera` | `body` and `filmback_mm {width, height}`. |
| `capture` | `created`, `author`, `host`, `software`, `source_files`. Identifies a person and a machine. |
| `notes` | Free text. |
| `anonymised` | True when the anonymiser has run. |

The anonymiser (`anonymise()`, opt-in, never run implicitly) removes the creation time, author, host,
source file paths and lens serial, drops every field it does not know, and replaces paths and names
in the notes. Read the result before sharing it. How to contribute a profile:
`docs/community/contributing-lens-data.md`.

## Versions

| File | Version | Change |
|---|---|---|
| lens profile | 0.1 | First version: model, parameters, meta, covariance, priors, provenance. |
| calibration profile | 0.1 | First version: lens profile plus lens, setting, squeeze, camera, capture, notes, anonymised. |

Both are major version 0: a reader accepts `0.x` and refuses any other major. Rules for changing
them are in [migrations.md](migrations.md).

## Related databases

The lens and sensor databases (`data/lenses`, `data/sensors`) are YAML validated by
`docs/schema/lens_db.v0.schema.json` and `sensor.v0.schema.json`. They hold priors, not exact
descriptions: each distortion sample carries a sigma per parameter. Each record names its licence
and sources. The validation result written by the gates is `result.v0.schema.json`.

## Using a measured profile in a solve

`librecam run --lens-profile FILE` (and Calc > Load Lens Profile in the window) takes a calibration
profile or a bare lens profile and uses it as the **starting point and a soft prior** of the solve,
never as the answer. A lens that has been re-mounted since the grid was shot sits a little
differently: it is rolled and decentred, so the tangential terms in particular no longer match, and
a radial-only profile is still good only for its own focus and zoom setting.

- The profile's parameters may move to whatever the shot supports. The prior is deliberately loose
  (a parameter may move by its own size, or 0.05, before it pushes back). A stiff prior was measured
  to be worse than no profile at all: k1 and focal length are weakly separated in a plate, so a firm
  prior picks the answer along that direction.
- The result is stored in the project as `solved`, never `known`, and exports carry it as an
  estimate.
- The solve reports how far the shot moved the profile, in units of "the shot agrees" (10% of the
  parameter, or 0.002). Over 1 means the profile is stale for this shot; the window says so.
- A profile with the wrong parameter count for its model is skipped, and the skip is shown in the
  status bar and the solve notes; the solve then continues without a lens.

Measured on a rendered plate with known truth (k1 = -0.15): a matching profile gives centre error
0.09 % of path length, rotation 0.04 degrees and focal 0.03 %; a stale one (k1 25 % off and a
decentring that is not there) gives 0.29 %, 0.14 degrees and 0.37 %. The check is
`tests/cli/plate_accuracy_test.py`.

### From a grid shoot to a profile file

`librecam-grid-check <folder of grid images> --scan --profile-out lens.json` detects the board in
each image, calibrates, and writes the result as a calibration profile that `librecam run
--lens-profile lens.json` and the window's Calc > Load Lens Profile read. The printed report also
carries `params_sigma`, the standard deviation of each lens parameter from the covariance. Read it:
a view set that does not reach the corners of the frame leaves the higher radial terms free, and
they may sit far from zero with a large sigma; shoot the board into the corners before trusting
them. The distortion parameters are normalised by the focal length of the grid session, so they
carry over to a shot at a different focal length of the same lens only as a starting point, which is
how the solver treats them.
