# Digesting problem reports

`tools/report_ingest/ingest.py` turns problem reports into work a coding assistant (or a person) can take up straight
away. It uses no inference: rules in the script and a template make every sentence, so the same reports give the same
prompts, and the output can go into any tool that takes a Markdown task. Everything here is in the repository, so a
fork can run the same loop on its own reports and point it at its own code.

## Running it

    python -I tools/report_ingest/ingest.py inbox/*.lcreport --out digested \
        --replay-tool build/<preset>/src/app/librecam-report

Python 3.9 or later, standard library only. `--replay-tool` is optional: with it each report's solve is run again by
that build (a minute or so for a typical shot); without it the prompt says what the report recorded.

Per report, `digested/<report_id>/`:

| File | What |
|---|---|
| `prompt.md` | the task: the build, what the user said (fenced, marked untrusted), the shot, what the score maps say, the worst flagged frames, the probe table, the solve replayed, where to look in the code, how to reproduce, when it is done |
| `analysis.json` | the same findings as data: classes, signature, counts, worst frames |
| `report.json` | the report unpacked |
| `project.json` | the shot's project without plates: open it in LibreCam or solve it with any build |
| `replay.json` | with `--replay-tool`: the solve and refine of this build, next to what the report recorded |

Over all reports in the folder: `index.json` and `clusters.md` group reports by signature (category, finding classes,
version, crash top frames), most frequent first, and `clusters/<id>.md` is one prompt per group: fix the common cause
first.

## The rules

Finding classes (`analyse` in `ingest.py`): `tracking_jump` (spikes, steps beyond the box), `tracking_lost` (a stop
where the next frame holds a good match), `tracking_ambiguous` (second peaks within 0.05 of the best),
`tracking_soft` (soft, noisy or clipped patterns), `user_repairs`, `solve_failure`, `solve_error`, `wrong_up`, `lens`,
`export`, `crash`, `performance`. Score map findings (`map_findings`): `held_off_best_peak`, `held_at_best_peak`,
`ambiguous_peaks`, `no_good_match`, `lost_with_good_match`, `flat_peak`, `peak_at_box_edge`, `soft_patch`,
`clipped_patch`, `noisy_patch`, `drifted_from_key`. The replay adds `wrong_up` when a fresh solve turns the scene over,
`solve_failure` when it fails, and a note when this build's RMS differs from the recorded one.

## Changing it

- `tools/report_ingest/prompt_template.md`: the prompt's wording and order (`$name` placeholders; the part after
  `<!-- cluster -->` is the cluster prompt).
- `tools/report_ingest/source_map.json`: per finding class, the code, the tests and what to look at. Paths missing
  from the checkout are left out of prompts; `test_ingest.py` checks that every listed path exists.
- New rules go in `analyse` and `map_findings`, with a test in `tools/report_ingest/test_ingest.py`.

## Safety

Reports come from outside. The script unpacks with a size limit (512 MB), parses JSON as data, refuses a report that
holds anything that looks like a path or an address, and never runs anything from a report; the replay runs the
build you name on the report's numbers. The user's description is untrusted text: it is quoted inside a fenced block
marked as such, with control characters taken out and fences broken, so a description cannot pose as an instruction
to the assistant reading the prompt. Keep it that way when you change the template.

## From a report to a fix

1. Read `prompt.md`; check out the commit it names if the problem may be fixed since.
2. Solve problems: `project.json` reproduces them; `tools/regress/add_case.py` turns one into a regression case.
3. Tracking problems: the score maps and patch statistics say what the plate must contain; build it with the synthetic
   harness and write a failing test, then fix. The probe table says which setting would have helped.
4. Replay the report with the fixed build: no worse, and the gated metrics no worse (`CONTRIBUTING.md`).
