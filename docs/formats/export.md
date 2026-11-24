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
| `nuke` | `scene.nk`, `geo_<name>.obj` | **unverified**: no real scene for any version has been compared |
| `nuke15` | `scene.nk`, `camera.usda` | **unverified**: the USD stage is the `usd` export; the script's GeoImport node is untested |

Setting `name` (the Export tab's Name) prefixes every file instead: `<name>.nk`, `<name>_nuke15.nk`, `<name>.usda`,
`<name>.abc`, `<name>.chan`, `<name>.csv`, `<name>_scene.json`, `<name>_<package>.py|mel`, `<name>_undistort.exr`,
`<name>_redistort.exr`, `<name>_lens.ofx.json`, `<name>_lens_profile.json`, `<name>_geo_<object>.obj`, and the report
`<name>_<exporter>_report.json`. Without it the fixed names above are used. The `lens` export warns when the overscan is
less than the lens needs to keep every plate pixel in the undistorted image (`overscan_for_plate`).

## Conventions shared by usd, alembic and nuke
Y up (Blender's script: Z up), the camera looks down -z with +y up. The world handed over is levelled to the chosen
up (`up_axis`, Y by default), and a package with the other up gets the quarter turn about X that keeps the ground at
the bottom, so the camera is above the ground in the file as it is in the scene. (Until 2026-11-24 these exports
turned the world over a second time: files from before then show the scene upside down.) matrices baked per solved frame (gaps in the solve stay gaps).
Focal length and apertures are in millimetres (Alembic stores apertures in centimetres). The principal
point is carried as an aperture or window offset. The scale of a solve is arbitrary unless a survey
constraint fixed it, so units are metres in name only and the report says `estimated`. Lens distortion
is not rendered by these formats; undistort the plate with the STMaps.

## USD
`.usda` text written by our own writer, no USD library linked. Camera transform as `matrix4d` time
samples (row-vector layout), a `Points` prim with `librecam:trackIds`, lens model and parameters as
`custom` attributes with provenance. A locator for each point, an `Xform` named `track_<id>` under
`/LibreCam/locators` (with `librecam:trackId`). The ground and the proxies on a layer of their own,
`/LibreCam/geometry`: an `Xform` per object with its own pivot (`librecam:kind` says what it is) and a `Mesh`
under it (none for a locator proxy); faces are anticlockwise (USD's default orientation). Settings: `frames`,
`scale`, `fps`, `locators` (false leaves them out); and through the session `geometry` (false: no ground and no
proxies), `ground` (false: no ground), `ground_scale` and `ground_lines` (as the Ground menu's size and density).

## Alembic
An `OCamera` under an `OXform` on an acyclic time sampling (seconds = frame / fps), an `OPoints` with
ids, lens and states as user properties under `librecam`. Positions of points are single precision, as
Alembic stores them. The locators (`/locators/track_<id>`) and the ground and proxies (`/geometry/<name>`, an
`OXform` with an `OPolyMesh` under it, faces clockwise as Alembic wants, `kind` as a `librecam` user property) are
laid out as in USD. Alembic has no locator type: packages read the locators as empty transforms. FBX is not
written: see `docs/export/fbx-recipe.md`.

## Nuke
Written from public node documentation, never compared with a scene saved by Nuke. Supported versions
are the table in `librecam/export/nuke.hpp` (newest first, a suggestion until the owner names the
versions in use); all are `unverified`. Setting `nuke_version` picks one.
- Written: Root, `Camera2` with curves for translate and rotate (order ZXY), focal, apertures,
  `win_translate` (assumed to be in units of the half image size), an `Axis2` per point into a `Scene`
  named `locators`, the ground and each proxy as an OBJ beside the script (`geo_<name>.obj`, vertices in
  Nuke's axes) read by a `ReadGeo2` into a `Scene` named `proxy_geometry`, and with a lens the `Read` and
  `STMap` nodes for the STMaps. This is the classic 3D system.
- `nuke15`, for the USD-based 3D system of Nuke 15 and later: `camera.usda` (the `usd` export above) and a
  `scene.nk` that imports it with a `GeoImport` node and adds the STMap nodes. The node and its `file_path`
  knob are written from the documentation and untested.
- Not written: Tracker nodes (their syntax cannot be guessed; tracker data is in the CSV and CHAN
  exports). The File > Export dialog does not yet ask for a version; the default is used.
- To verify a version: see `tests/export/golden/nuke/README.md`.
