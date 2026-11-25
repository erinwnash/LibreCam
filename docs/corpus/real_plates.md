# Real-plate corpus

Real footage the S05 gate (`tools/gate/run_s05_gate.py`) tracks when present. No plate is committed:
plates live in `data/plates/<name>/` (gitignored) and are fetched or copied there by hand.

## Layout

```
data/plates/<name>/plate.json     metadata (below)
data/plates/<name>/<images>       an image sequence, e.g. frames/shot.%04d.exr
```

`plate.json`: `{"images": "frames", "min_length": 8, "min_tracks": 20, "licence": "...", "source": "URL"}`.
The gate checks track yield only (there is no truth for real plates). When the directory is empty
the gate prints `SKIPPED real plates` and still exits 0; it never reports a pass without saying so.

## Licence rule

Only plates under CC0, public domain, CC-BY or ODC-By are accepted. Each one is listed here with its
licence, source URL and required attribution, and in `THIRD_PARTY_NOTICES.md`. Share-alike, NC and
unclear terms are rejected.

## Plates

None yet. Add a row per plate:

| Name | Licence | Source | Attribution | Frames | Notes |
|---|---|---|---|---|---|
