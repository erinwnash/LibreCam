# Problem reports

When something goes wrong (a track jumps, a solve fails, the camera comes out upside down, the program crashes), a
problem report gives the developers what they need to see and replay it, without anything of the shot itself.

**LibreCam sends nothing.** A report is one file. You make it, you read it, and you send it yourself, the way the
project asks (see "Sending a report" below). There is no upload, no telemetry and no network connection
(`docs/privacy.md`).

## Making one

- In the window: **Help > Report a Problem...** Say what went wrong, optionally which frame and trackers, and
  optionally a description. LibreCam makes the report on your machine, shows what it holds ("Show everything" shows
  every byte), and saves it where you choose.
- After a crash: on the next start LibreCam offers to make a report with the crash trace.
- From the command line: `librecam-report make project.json -o problem.lcreport --category tracking`
  (`librecam-report` with no arguments lists the options).

## What is in it

| Part | What it holds |
|---|---|
| Build | version, commit, release or debug, compiler, operating system and kernel or build number, processor name, cores, memory, Qt version |
| Problem | the category you picked, the frame and trackers you pointed at, your description (paths and e-mail addresses in it replaced) |
| Plate | width, height, pixel aspect, frame range, frame rate, the file extension (e.g. `exr`), the colour space name |
| Project | cameras, lens, tracks, trackers, solved points, priors, ground and dummies, as numbers: tracker and object names replaced by numbers, file paths, notes and labels left out, any field LibreCam does not know left out |
| Flagged frames | per tracker, the frames that look wrong (a one-frame jump, a step beyond the search box, a stop, a pick-up after a gap, a frame you corrected by hand, a low match score, a high solve error) |
| Score maps | at flagged frames: how well the tracker's pattern matches at every whole-pixel offset of its search box, as whole numbers from -1000 to 1000 |
| Patch statistics | at flagged frames: six numbers about the pattern (mean level, contrast, noise, gradient, sharpness, clipped fraction) |
| Probe results | if you ask for them: what tracking the flagged frames again with other settings found, as positions and scores |
| Recent actions | what the window did lately (opened, tracked, solved, exported), with times, counts and yes/no results, never text |
| Crash trace | after a crash: function and module names, no folders, no addresses, no memory |

## What is never in it

- **No pixels.** Not a frame, not a thumbnail, not a patch. Score maps are correlation values: a correlation surface
  keeps no phase, so the image cannot be rebuilt from it. They show how a match behaved (a clear peak, two peaks
  alike, a flat ridge), not what the plate shows.
- **No names or paths.** Not of files, folders, trackers, objects, the machine or you. Every string in the report is
  checked before it is written: anything that looks like a file path, an e-mail address or a web link is replaced and
  listed under `redaction`, and a report that still holds one is not made.
- **No memory contents.** A crash trace names functions; it is not a memory dump.

What the numbers can still say: the plate's size, length and frame rate, the lens, and the camera's motion. Together
they may let someone who knows the production recognise the shot. If that matters, tick **Move, turn and scale the
solved scene at random** (`--randomise-world`): the solve replays the same, the layout of the set is hidden, and
ground, survey points and dummies are left out.

## Reading a report

It is a gzip-compressed JSON document. `gunzip -c problem.lcreport` (or any unzip tool) shows it as plain text, or
`librecam-report inspect problem.lcreport [--json]`. The format is in `docs/report/format.md`.

## Size

Typically 1 to 5 MB. A 2K shot of 223 frames with 115 trackers, every flagged frame measured and the probe run, came
to 1.8 MB. The project (tracks and solve) is most of it and grows with trackers times frames; score maps are capped at
400 and the whole file at 25 MB (score maps are dropped, least telling first, to fit).

## Sending a report

E-mail the file to **ping@hifx.io**, attached, with a line about what you were doing. The dialog shows the address
after saving (with a button to copy it) and `librecam-report make` prints it. Please do not attach a report to a public
issue: it holds no pixels or names, but it is still a description of your shot.

A build can be made to show another address: `-DLIBRECAM_REPORT_EMAIL=reports@example.org` (forks).

## Local probes

Some problems can only be looked at with the pixels. Those checks run on your machine, against your project, and only
their results (numbers) go into the report: see `docs/report/probes.md`.

## Alpha and v1

Through the alpha every release builds with problem reports on (`LIBRECAM_PROBLEM_REPORTS`, default `ON`): the Help
menu entry, the in-memory recorder of recent actions and the crash offer. For v1 this becomes optional (off by default,
or a setting); the file format and the tools stay.

## For developers

- Code: `src/report/` (the report, score maps, flags, probes, crash trace parsing), `src/app/report/` (the dialog and
  the session glue), `src/app/report_tool/` (`librecam-report`), `src/app/crash_report.cpp` (the crash handlers for
  Windows, macOS and Linux).
- Tests: `tests/report/report_test.cpp`, `tests/app/crash_report_test.cpp`, `tools/report_ingest/test_ingest.py`.
- Digesting reports into work: `docs/report/ingest.md`.
