# Release checklist (v1)

The machine part is `python tools/gate/run_release_gate.py`. It exits 0 only when everything below is
green, lists every SKIPPED item prominently, and writes `build/release-report.json`.

## What it runs
1. Every sprint gate that exists (`tools/gate/run_s*_gate.py`). A missing script, or one that cannot run,
   fails the release gate.
2. Hygiene: doc links, no network calls outside the downloader.
3. The licence audit (`tools/legal/audit_licences.py`) and the packaging manifest tests, which check that
   every shipped library has a notices row and that Qt is dynamic.
4. The register in `docs/finalTests.md`: every row needs a recorded PASS for the commit being released.
   Update a row's "Last run" cell after running it (date, platform, commit, PASS or FAIL). A row with no
   pass for this commit fails the gate; `--allow-stale` accepts an earlier commit's pass and is for
   rehearsal only.

## By hand, before tagging
* Build and run the full suite in Release on Linux **and on Windows** (`docs/dev/windows.md`); run the slow
  set (`ctest --preset linux-slow`, `windows-slow`) and record both in `docs/finalTests.md`.
* Build the packages (`packaging/windows`, `packaging/linux`) from the tagged commit, run the manifest
  tests against the staged tree (`LIBRECAM_STAGE`), and start the app on a clean machine.
* Read `docs/security/review-v1.md`: every High and Medium finding is fixed or accepted by the owner.
* Read the SKIPPED list in the report and decide each one.
* Tag, publish, and do not push or publish before the owner says so.
