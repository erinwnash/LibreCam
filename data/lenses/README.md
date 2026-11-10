# Lens records

YAML files validated against `docs/schema/lens_db.v0.schema.json` by
`python -I tools/db/validate_lens_db.py`. A record describes a lens design: maker, model, mount,
focal range, nominal squeeze, coverage circle, entrance pupil position, and distortion parameters
sampled over focal length, focus distance and aperture.

## Honest scope: entries are priors, never exact

A record describes a design, not the copy on your camera. Copies differ, zooms and focus shift the
distortion, adapters and filters change it again. So:

- every distortion sample carries a `sigma` per parameter, and the solver uses the record as a soft
  prior that the footage can overrule;
- a record is never required. A lens that is not listed here is solved from the shot;
- `provenance` says how the numbers were obtained (`measured`, `community`, `family`, `generic`,
  `solved`, `estimated`) and travels with every value derived from the record.

## Rules for records

- Each record names its `licence` (permissive only; the schema lists the accepted identifiers) and
  at least one `https://` source.
- Share-alike or otherwise restricted data is never added here. See
  `docs/legal/lensfun-licence-analysis.md` for the reasoning and for how such data can still be
  used as a separate download.
- No records ship yet: the directory starts empty until measured profiles exist.

## Contributing a calibration

1. Calibrate the lens and save the result as a calibration profile
   (`docs/schema/calibration_profile.v0.schema.json`). It holds the lens profile, the lens and
   camera it was measured on, and a capture block (time, user, machine, source file paths).
2. Run the anonymiser on a copy. It is opt-in and never runs by itself. It removes the creation
   time, user name, machine name, source file paths and the lens serial, drops every field it does
   not know, and replaces paths and those names in the notes by `[removed]`. The optics and the
   software version stay. The copy is marked `anonymised: true`.
3. Read the anonymised file before sending it. Free-text notes can still say things only you can
   judge (a production title, a colleague's name).
4. Submit only files marked `anonymised: true`, state that you offer the data under CC0-1.0 or
   another licence the lens schema accepts, and say how it was measured (target, number of frames).
5. A maintainer checks the profile against the schema, pools it with other profiles of the same
   lens, and adds or updates the record here with provenance `community` (or `measured` for a
   documented calibration-target session).
