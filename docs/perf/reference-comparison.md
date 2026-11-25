# Reference comparison

How to compare a LibreCam solve with the result of another tracker run on the same plates. No other
tool is bundled, named or called: the owner runs theirs and writes one neutral file.

## The interchange file (`librecam.reference.v1`)
JSON, one object:

| Field | Meaning |
|---|---|
| `format` | the string `librecam.reference.v1` |
| `frames_total` | frames in the shot (so a solve that registered fewer is seen) |
| `focal_px` | focal length in pixels, or null |
| `frames` | object keyed by frame number: `{"centre": [x, y, z], "rotation": [[3x3]]}`, the camera centre in the world and the world-from-camera rotation, right-handed, image y down, camera looking along +z |
| `lens` | `{"model": "brown_conrady", "params": [...]}` or null; compared only when our model id and length match |
| `residual_rms_px` | the tracker's own reprojection error, or null |

World frame, scale and handedness may differ: paths are aligned with a similarity transform first.

## Running it
```
python tools/bench/compare_reference.py project.json reference.json [--truth truth.json] [--out DIR]
```
`--truth` takes the synthetic generator's `truth.json`; with it the report also says which solve is
closer to truth. The report goes to `build/reference-comparison/report.json` by default (not tracked).

## What is reported
Path error (RMS distance between aligned camera centres over the path length), rotation error (max and
mean degrees), focal error (relative), lens parameter error (max, same model only), each solve's own
residual, and robustness (frames registered over frames in the shot). Fewer than three common frames
is reported as an error, not guessed.

## Not done
No real reference result has been compared yet: that needs the owner's runs. The harness is tested
with synthetic paths only (`tools/bench/test_compare_reference.py`).
