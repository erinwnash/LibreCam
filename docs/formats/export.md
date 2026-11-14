# Export formats

What each exporter writes, the conventions it uses, and how far it has been checked. Every export also
writes a report (`export_report.json`) saying which lens model was used and whether the sensor size was
known, estimated or typed in. A guessed value stays flagged `estimated`.

| Exporter id | Files | Checked against |
|---|---|---|
| `json`, `csv`, `chan` | `scene.json`, CSV, `camera.chan` | read back by our own readers |
| `blender`, `maya`, `houdini` | one import script | maths tested; scripts compile; **not run in the applications** |
| `lens` | STMaps, `lens.ofx.json`, `lens_profile.json` | STMap build tested; read by the OFX plugin core |
| `usd` | `camera.usda` | our own reader, and the real USD library through `tools/gate/usd_reader_check.py` (PASS with `usd-core`) |
| `alembic` | `camera.abc` (Ogawa) | the Alembic library's reader, transforms within 1e-9 |
| `nuke` | `scene.nk` | **unverified**: no real scene for any version has been compared |

## Conventions shared by usd, alembic and nuke
Y up, the camera looks down -z with +y up, matrices baked per solved frame (gaps in the solve stay gaps).
Focal length and apertures are in millimetres (Alembic stores apertures in centimetres). The principal
point is carried as an aperture or window offset. The scale of a solve is arbitrary unless a survey
constraint fixed it, so units are metres in name only and the report says `estimated`. Lens distortion
is not rendered by these formats; undistort the plate with the STMaps.

## USD
`.usda` text written by our own writer, no USD library linked. Camera transform as `matrix4d` time
samples (row-vector layout), a `Points` prim with `librecam:trackIds`, lens model and parameters as
`custom` attributes with provenance. Settings: `frames`, `scale`, `fps`.

## Alembic
An `OCamera` under an `OXform` on an acyclic time sampling (seconds = frame / fps), an `OPoints` with
ids, lens and states as user properties under `librecam`. Positions of points are single precision, as
Alembic stores them. FBX is not written: see `docs/export/fbx-recipe.md`.

## Nuke
Written from public node documentation, never compared with a scene saved by Nuke. Supported versions
are the table in `librecam/export/nuke.hpp` (newest first, a suggestion until the owner names the
versions in use); all are `unverified`. Setting `nuke_version` picks one.
- Written: Root, `Camera2` with curves for translate and rotate (order ZXY), focal, apertures,
  `win_translate` (assumed to be in units of the half image size), `Axis2` per point, and with a lens
  the `Read` and `STMap` nodes for the STMaps.
- Not written: Tracker nodes (their syntax cannot be guessed; tracker data is in the CSV and CHAN
  exports). The File > Export dialog does not yet ask for a version; the default is used.
- To verify a version: see `tests/export/golden/nuke/README.md`.
