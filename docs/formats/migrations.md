# Format versions and migrations

LibreCam files carry a `schema_version` of the form `MAJOR.MINOR`. This page is the policy for
changing them and the list of what each version changed. The per-format tables are in
[project.md](project.md) and [lens_profile.md](lens_profile.md).

## The rules

1. **A minor version only adds.** New optional fields, new allowed values for a field a reader may
   ignore. A reader of the same major reads any minor: fields it does not know are kept and written
   back untouched, so nothing is lost passing through an older build.
2. **A major version may change or remove.** A build names the range of majors it reads and fails,
   with a message saying so, outside that range. It never guesses.
3. **Older majors are read and migrated forward.** A build reads from the oldest major it still
   supports and writes the newest. Migration is lossless where the older format carried the
   information, and says what it could not carry (for example, a version 0 project has no
   trackers, so a migrated one starts with none).
4. **Writes are always the current version.** A file is never written back in an older format; keep
   a copy before opening a project in an old build.
5. **Every change updates the schema, the reader, a test and these pages together,** in one commit,
   and bumps the version. A format change with no version bump is a bug.
6. **No silent defaults for guessed values.** If a field is missing and the reader has to assume
   something (a sensor size, a lens model), the assumption is recorded as `estimated`.
7. **Formulations are versioned separately.** A lens model's `version` is about its mathematics. If
   the formula changes, it is a new version of the model, and old profiles keep meaning what they
   meant.

## Current versions

| Format | Current | Reads |
|---|---|---|
| Project | 1.2 | 0.x to 1.x |
| Lens profile | 0.1 | 0.x |
| Calibration profile | 0.1 | 0.x |
| Lens database | 0.1 | 0.x |
| Sensor database | 0.1 | 0.x |
| Validation result | 0.1 | 0.x |
| STMap metadata (EXR attribute `librecam:stmap`) | unversioned | the fields `librecam/stmap.hpp` lists |
| OFX parameter file (`lens.ofx.json`, `librecam.ofx_params`) | 1 | 1 |

## History

| Format | Version | What changed |
|---|---|---|
| Project | 0.x | Camera, poses, tracks, points, priors, provenance. |
| Project | 1.0 | Adds `trackers`. A 0.x file migrates to a project with no trackers. |
| Project | 1.1 | Tracker `mode`, `point_group`, `quality`. |
| Project | 1.2 | Project-level `proxy`. |
| Project | 1.3 | Project-level `lens` (model, version, params, source). A file without it is an ideal plate. |
| Project | 1.4 | Track `weight` (default 1; 0 keeps the track out of the solve). |
| Lens profile | 0.1 | First version. |
| Calibration profile | 0.1 | First version. |
| Lens database | 0.1 | First version. |
| Sensor database | 0.1 | First version. |
| OFX parameter file | 1 | First version: lens model, intrinsics and parameters, per frame for zoom shots. |

## Adding a version

1. Change the schema file (or add `…v2.schema.json` for a new major).
2. Change the reader and writer; for a new major, write the migration from the old one.
3. Add tests: a file of the old version reads, migrates and round-trips; unknown fields survive.
4. Add a row to the history above and to the format's own page.
5. Run `python tools/hygiene/check_doc_links.py` so the pages still link.
