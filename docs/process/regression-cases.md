# Regression cases from failures

A shot that failed in the field becomes a case in `tests/regress/` so the failure cannot come back.
`tools/regress/add_case.py` does the filing; this page is the policy around it. The synthetic
corpus workflow (`tools/synth/README_hard.md`) is the preferred route when a generator setting can
reproduce the failure, because then the truth is known. This tool is for the shot that cannot be
reproduced synthetically, or that you want to keep as it is.

## What a case holds

```
tests/regress/manifest.json        every case: id, folder, the failure it targets, a hash of its input
tests/regress/cases/<id>/
    project.json                   the input: camera, tracks, trackers. No poses, no points.
    truth.json                     the poses and points to compare with
    case.json                      the story, the metrics, the thresholds, the kind of truth
```

The solver is given `project.json` and its result is compared with `truth.json` on the metrics
named in `case.json`, under the thresholds recorded there.

## Filing a case

```bash
python tools/regress/add_case.py failed_shot.json \
    --id lost-pose-40 \
    --note "Pose lost after frame 40." \
    --targets-failure "the foreground leaves and the background has no parallax" \
    --truth surveyed.json                 # or --reference, see below
python tools/regress/add_case.py ... --dry-run     # see what would be written
```

An id is lower case letters, digits, `-` and `_`. A case must say what went wrong and which named
failure mode it targets, because a case with no story is a case nobody dares delete.

## Truth and reference

- `--truth FILE` is a project holding the correct poses and points: a synthetic twin's truth, or a
  surveyed shot. The case then measures accuracy.
- `--reference` takes the poses and points already in the failing project as the result to keep.
  That result came from the solver, and it may be wrong: the case is recorded as `reference`, with
  a warning in `case.json`, and means "do not get worse than this". It is never a claim the result
  is right. When the solver is later fixed, replace the reference with a truth if one can be found.

## Privacy

By default the tool strips what could identify a person, a machine or a place on disk:

- the project's `provenance` block and every unknown field (`extra`) are dropped;
- tracker names become `t<id>`;
- poses and points are taken out of `project.json` (they live in `truth.json`);
- what remains is scanned for file paths (`/home/…`, `C:\…`, `\\server\…`, `~/…`, `../…`) and
  e-mail addresses, in values and in keys.

If the scan finds anything the case is **refused** and the fields are listed; nothing is written.
Fix the project and run again. `--keep-metadata` keeps `provenance` and unknown fields, but the
scan still runs: there is no switch that files a path.

The scan cannot know that a number is a secret or that a tracker's position reveals a place. Read
`project.json` before you commit it.

## Images

Cases hold tracks, not pictures. Do not add plates to `tests/regress/`. Footage is only welcome in
the repository if it is CC0, public domain, CC-BY or ODC-By and small, under
`docs/corpus/real_plates.md`.

## Duplicates and thresholds

The tool refuses an id that exists and a shot whose input hashes the same as an existing case
(`--force-duplicate` overrides the second). Thresholds come from `--threshold NAME=VALUE`; set them
after the fix works, with a margin, and say in the commit message why they are what they are. A
case is never deleted because it is hard: if it cannot be solved yet, say so in the note, and keep
it as a standing target.
