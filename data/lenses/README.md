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
