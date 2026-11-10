# Licence analysis: Lensfun data

Status: engineering analysis, not legal advice. Checked 2026-11-11 against the project's README at
<https://github.com/lensfun/lensfun>.

## What is licensed how

| Part | Licence | Fits our bundling rule? |
|---|---|---|
| Lens database (`data/`) | CC BY-SA 3.0 | No: share-alike |
| Library (`libs/`) | LGPL-3.0 | Not without asking (flag-and-ask class) |
| Applications (`apps/`) | GPL-3.0 | No |

LibreCam bundles only MIT, BSD, Apache, ISC, Zlib, CC0 and OFL material.

## Consequences

1. **The database is not bundled and not converted into `data/lenses/`.** A converted record is an
   adaptation of the original, so share-alike would follow it into our data set and from there into
   anything that merges with it. Our own records are offered under permissive terms, and mixing the
   two would leave users unable to tell which terms apply to which number.
2. **The library and applications are not linked or copied.** We do not need them: only the data
   would be of interest.
3. **Facts are not the issue, the compilation is.** A single published focal range is a fact. We
   still do not harvest the database field by field: a systematic extraction reproduces the
   compilation, and the distortion coefficients in it are measurements made by its contributors,
   not manufacturer facts.
4. **The parameterisation needs care.** The database stores coefficients for its own distortion
   formulas. Using them requires a conversion into our lens models, which is a fit with its own
   error; the result must be carried with provenance `community` and a widened sigma.

## Permitted route: separate optional download

- The user fetches the database themselves (or through an explicit, opt-in command that downloads
  it from its upstream location) into a directory outside the LibreCam installation.
- LibreCam reads it in place through an importer that keeps the records in a separate cache
  namespace, marked with their licence and attribution, and never writes them into `data/lenses/`
  or into a profile intended for community submission.
- Anything exported that contains such values carries the attribution and the share-alike notice.
- The importer itself is our own code under our own licence; reading a file format does not make
  the reader a derivative of the data.

## Open points for a lawyer

- Whether database rights (EU) add obligations beyond the copyright licence for partial use.
- Whether a profile solved by LibreCam with a share-alike prior as a starting point is an
  adaptation of that prior. Until answered, we treat it as one (see the export rule above).
