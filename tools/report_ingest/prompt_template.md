# LibreCam problem report $report_id

Signature: `$signature`
Finding classes: $classes

You are working in the LibreCam repository. A user sent this report from their own shot. It holds no pixels and no
names: the shot is described by numbers only (tracks, solve, score maps of the tracker's match). Follow CONTRIBUTING.md:
test first, measure accuracy, and keep the fix general: this shot is one example of the problem, not the target.

## The build it came from

- LibreCam $version, commit `$commit`
- $build

Start from that commit when you reproduce (`git log $commit -1`); the problem may already be fixed since.

## What the user reported

- Category: $category
- Frame: $frame
- Trackers they picked: $picked_trackers

$description

## The shot

- Plate: $plate
- $trackers trackers, $flagged_trackers with flagged frames
- Flagged frames by reason: $flag_counts
- World: $world

## What the score maps say

$findings

The worst flagged frames. A score map is the tracker's pattern matched over its search box on that frame; offsets are
whole pixels from the map's centre, "held at" is where the track put the frame on the same grid. Score maps and
patch numbers are in `$folder/report.json` under `flags`.

$flag_table

## Local probe (tracked again on the user's machine with other settings)

$probe

## Solve

$replay

## Slowest recorded operations

$slow_events

## Crash

$crash

## Where to look

$where_to_look

## Reproduce

- The project without plates: `$folder/project.json` (loads in LibreCam; solving works without plates).
- Solve it again with a build: `librecam-report replay <the .lcreport file>`.
- A tracking problem cannot be re-tracked without the plates. Build a synthetic case instead: the synthetic harness
  (`tools/synth/`) and the score map's shape (two peaks, a flat ridge, a peak on the box edge) say what the plate
  must contain. Write that as a failing test next to the tests listed above, then fix.
- A solve problem can become a regression case: `python -I tools/regress/add_case.py $folder/project.json --id report-$report_id --note "..." --targets-failure "..." --reference`
  (see `docs/process/regression-cases.md`).

## Done when

- A test that failed before the change passes after it, and the full suite passes.
- For solve changes: the replay of this report is no worse, and the gated accuracy metrics are no worse.
- The change is described in the commit message with this report's id ($report_id).

<!-- cluster -->

# Problem report cluster `$signature`

$count report(s) share this signature. Fix the common cause, not one shot.

## Reports

$reports

## Flagged frames by reason, all reports

$flag_counts

## Score map findings, all reports

$findings

Each report's own prompt (linked above) holds its evidence and where to look in the code.
