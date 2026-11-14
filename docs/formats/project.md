# Project file

A LibreCam project is one JSON file holding the camera, the 2D tracks and trackers, and the
solved result (camera path and 3D points). The schema is `docs/schema/project.v1.schema.json`
(version 0 files: `project.v0.schema.json`). The code that reads and writes it is
`src/core/project.cpp`.

## Top level

| Field | Required | Meaning |
|---|---|---|
| `schema_version` | yes | `"MAJOR.MINOR"`, a string. The current version is `1.2`. |
| `camera` | yes | `image_width`, `image_height`, `fx`, `fy`, `cx`, `cy` (pixels) and `source`: `known`, `estimated` or `solved`. |
| `poses` | no | One `{frame, q, t}` per solved frame: `q` is the quaternion `[w, x, y, z]` and `t` the translation of `camera_from_world`. |
| `tracks` | no | The plain observations solvers read: `{id, obs: [[frame, u, v], ...]}`. |
| `trackers` | no | Editable trackers (version 1): `{id, name, mode, pattern, search, channel, point_group, quality, disabled, samples}`. |
| `points` | no | Solved 3D points: `{track, xyz}`. |
| `priors` | no | Named soft Gaussian priors on parameter blocks: `{value, covariance, provenance, confidence}`. |
| `lens` | no | Lens distortion of the plate (version 1.3): `model`, `version`, `params` in the model's order, `source` (known, estimated, solved). Absent means an ideal plate. A lens fitted from the tracks is stored as `estimated`. |
| `proxy` | no | How frames become the single-channel images trackers see (version 1.2). Unset means luma. |
| `provenance` | no | Where results came from (library version, input description). Free-form. |

Pixel positions are measured from the top left, with the centre of the top-left pixel at (0, 0).
The camera looks down +z with +x right and +y down. `camera_from_world` maps world points into
camera coordinates.

### Trackers

A tracker's `samples` are `[frame, u, v, state]` with `state` one of `start`, `key`, `tracked`,
`interpolated`, `invalid`, `end`. `mode` is `pattern`, `marker` or `corner`. `pattern` and `search`
are half-widths and half-heights in pixels. `channel.rgb_weights` is the per-tracker channel mix.
`disabled` lists `[first, last]` frame ranges the solver must ignore. `quality` holds
`[frame, score]` with the score in 0 to 1.

## Unknown fields are kept

Anything in a project the reader does not know, at the top level or inside `camera`, is kept and
written back unchanged (`extra`). A newer build's additions therefore survive a round trip through
an older one, as far as that older build touches them.

## Versions

Each version is listed with what it changed. Rules for moving between them are in
[migrations.md](migrations.md).

| Version | Introduced | Change |
|---|---|---|
| 0.x | S00 (00D) | Camera, poses, tracks, points, priors, provenance. No trackers. |
| 1.0 | S05 (05E) | Adds `trackers` with the frame state machine. Readers migrate a 0.x file by giving it no trackers. |
| 1.1 | S05 (05I) | Trackers gain `mode` (pattern, marker, corner), `point_group` and `quality`. |
| 1.2 | S05 (05B) | Adds the project-level `proxy` (colour transform, channel mix, filter). |
| 1.3 | lens stage | Adds the project-level `lens`. |
| 1.4 | track editing | Tracks gain `weight`: how hard the fit leans on the track. 1 is normal, 0 leaves it out of the solve. Written only when not 1. |

The schema describes `proxy` (1.2), `lens` (1.3) and the track `weight` (1.4).

## Reading and writing

- A reader accepts every `schema_version` from `0.x` to `1.x` and fails with a message naming the
  supported range for anything else.
- A writer always writes the current version.
- Writes are atomic (a temporary file, then a rename), so a crash does not leave half a project.
