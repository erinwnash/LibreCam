# Testing

Test first. Every behaviour has a Catch2 test written before the code, and numerical tests state
their tolerance and why. Accuracy is measured against synthetic truth, never asserted.

## Running

```
cmake --preset linux-debug && cmake --build --preset linux-debug     # windows-debug on Windows
ctest --preset linux-debug                                           # the default set
ctest --preset linux-debug -R graph                                  # one area by name
python -I -m pytest tools tests/python                               # Python tooling
```

The default set excludes tests labelled `slow`. Never run the slow set in a Debug build.

## Where tests live

| Folder | Covers |
|---|---|
| `tests/core` | The core library: solver, lens models, priors, covariance, graph, rigs, I/O. |
| `tests/track`, `tests/calib`, `tests/gpu` | The matching libraries. The GPU tests compare every kernel with its CPU twin. |
| `tests/export` | Exporters, with round-trip readers where a format has one. |
| `tests/app` | The application's Qt-free logic, one file per area, and a few Python tests of the plugin contract. |
| `tests/cli`, `tests/validate`, `tests/python` | The programs and the Python module. |
| `tests/support` | Shared helpers, notably `synth_scene.hpp`: a deterministic synthetic shot with known truth. |
| `tools/**/test_*.py` | The Python tools: synthetic generators, gates, database checks, hygiene, legal, regression filing. |

A test name starts with its area and a colon, `lens_panel: ...`, because the work orders select
tests with `ctest -R area`. If `-R your_area` finds nothing, the names are wrong.

## Conventions

- One behaviour per test case; tag `[area][topic]`.
- Synthetic data is seeded; a seed constant is written as such (`NOLINT` with the reason).
- A test that needs files writes them under the system temp folder and removes them.
- Include project headers before Catch2 when they pull in Ceres: both define `CHECK`, and the last
  include wins. A `CHECK` that silently became a glog macro aborts instead of reporting.
- Debug builds are slow for solver and lens tests. Keep a test under a few seconds; if it cannot be,
  make it cheaper before tagging it `[slow]`.

## Static analysis and format

Every chunk is clean under `clang-format` and `clang-tidy` on the files it touches. The `linux-debug`
preset runs the `bugprone-*` checks as errors during the build; the full set (modernize,
performance, naming) is swept at the end of each sprint. Do not silence a check without a one-line
reason in the `NOLINT` comment. `docs/coding-standards.md` has the style rules.

## Gates

A sprint ends with a gate script in `tools/gate/` that runs the machine-checkable exit criteria and
exits 0 on a pass, 1 on a failure and 2 on a setup problem. Gates that need a Release build say so.
A gate that cannot run something prints `SKIPPED` and says why; it never reports a pass for work it
did not do.

## Checks that are not tests

| Command | What it checks |
|---|---|
| `python tools/hygiene/check_network_calls.py` | No network use outside the database downloader (`docs/privacy.md`). |
| `python tools/hygiene/check_doc_links.py` | Markdown links and anchors resolve. |
| `python tools/legal/audit_licences.py` | Third-party licences are recorded and allowed. |
| `python -I tools/db/validate_lens_db.py` | The lens database matches its schema. |
| `python tools/db/submit_check.py` | A community lens submission is acceptable. |

## Deferred tests

Slow or platform-specific checks are registered in `docs/finalTests.md` with when to run them.

## Regression cases

A shot that failed in the field becomes a case under `tests/regress/` with
`tools/regress/add_case.py`; the policy is in `docs/process/regression-cases.md`.
