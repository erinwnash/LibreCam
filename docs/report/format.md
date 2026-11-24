# Problem report format, version 1

A problem report (`.lcreport`) is one JSON object, UTF-8, gzip-compressed. Written by
`librecam::report::build_report` (`src/report/report.cpp`), read by `librecam::report::decode_report` and by
`tools/report_ingest/ingest.py`. A reader refuses a `librecam_problem_report` newer than it knows; fields may be added
within a version, so readers ignore what they do not know.

| Key | Type | Content |
|---|---|---|
| `librecam_problem_report` | int | format version, 1 |
| `report_id` | string | 16 hex digits, random |
| `created_utc` | string | `YYYY-MM-DDTHH:MMZ` |
| `app` | object | `version`, `commit` (at configure time), `build_type`, `compiler`, `os`, `os_release`, `arch`, `cpu`, `cores`, `memory_gb`, optional `qt`, `gpu` |
| `problem` | object | `category` (`tracking`, `solve`, `lens`, `export`, `crash`, `performance`, `interface`, `other`), optional `description` (scrubbed), `frame`, `trackers` |
| `plate` | object | `width`, `height`, `first`, `last`, `frames`, `pixel_aspect`, optional `fps`, `format` (extension), `input_space` |
| `project` | object | a project file (`docs/schema/project.v1.schema.json`) as `anonymised_project` leaves it; loads in LibreCam |
| `world` | string | `as_solved`, or `randomised` (a random similarity applied; world-placed fields dropped) |
| `flags` | array | flagged frames, most telling first (below) |
| `trackers` | array | per tracker: `id`, `mode`, `point_group`, `first`, `last`, `samples`, `usable`, `tracked`, `interpolated`, `invalid`, `keys`, `pattern_half`, `search_half`, `flags`, optional `mean_score`, `min_score` |
| `solve` | object | `poses`, `points`, `fx`, `kept_solves`, optional `last` (`frames`, `registered_frames`, `points`, `rms_px`), `up_against_cameras_deg`, `errors` (`observations`, `median_px`, `p90_px`, `p99_px`, `max_px`), `track_errors` (per track `track`, `frames`, `median_px`, `max_px`, `over_1px`) |
| `events` | array | the flight recorder: `t_ms`, `kind`, `fields` (numbers, booleans and short codes only) |
| `events_dropped` | int | optional: events dropped to stay within the recorder's capacity |
| `crash` | object | optional: `what`, `platform` (`windows`, `macos`, `linux`), `frames` (`module!function+offset (file:line)`) |
| `probes` | array | optional: local probe results (`docs/report/probes.md`) |
| `limits` | object | `score_maps`, `score_maps_max`, `unmeasured`, `flags`, `flags_kept`, `bytes`, optional `score_maps_dropped_for_size` |
| `redaction` | object | `removed` (where something was taken out), `pixels` (always `none`) |

## A flagged frame

| Key | Content |
|---|---|
| `tracker`, `frame` | which |
| `reasons` | most telling first: `outside_box`, `spike`, `high_error`, `lost`, `reacquired`, `repaired`, `low_score` |
| `score`, `error_px` | the tracker's score and the solve's error on the frame, when there are |
| `position`, `state` | what the tracker holds there |
| `measured` | whether a score map could be made (false: the frames could not be read, or the pattern leaves the image) |
| `score_map` | `reference_frame` (whose pattern), `target_frame` (searched), `centre` (whole pixel, tracking image), `half` (map half sizes), `pattern_half`, `scale` (1000), `values` (row by row from (-half, -half), ZNCC times 1000, -1000 where the pattern leaves the image), `best` and `second` (`dx`, `dy`, `score`; the second at least 3 px from the best), `sharpness`, optional `result` (where the track put the frame, on the map's grid), optional `image_scale` (tracking image over plate) |
| `reference_patch`, `patch` | statistics of the pattern on the reference frame and where the track put it on this one: `mean`, `contrast`, `noise`, `gradient`, `sharpness`, `clipped` |
| `anchor` | `frame` and `score`: the pattern on the key the track runs from, matched where the track put this frame |

For `lost` the flagged frame is the last good one and the map is of the frame after it (where the track stopped), so
there is no `result`. For the other reasons the map is of the flagged frame, searched from the good frame before it.
