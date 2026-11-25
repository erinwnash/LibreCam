# S10 Tough-Shot Walkthrough Gate

Status: Sprint S10 gate.

## Scenario

Load a hard-shot plate, autotrack, solve, find the worst trackers, fix them, re-solve, save.
The route is the `ROUTE` list in `tools/gate/run_s10_gate.py`: one command ID per step, each tagged
`key`, `palette` or `menu`.

## Budgets

| Budget | Value | Meaning |
|---|---|---|
| Commands | 20 | Total commands the route may use (currently 14). |
| Menu steps | 0 | Every step must be a key binding or a palette command. A `menu` step fails the gate. |
| Time | 120 s | Wall clock for a live run. |

Changing a budget is a deliberate edit to the script and this table, in the same commit.

## Running

```bash
python tools/gate/run_s10_gate.py          # static: budgets + command IDs exist
python tools/gate/run_s10_gate.py --live   # also drives librecam_gui offscreen
pytest tools/gate/test_run_s10_gate.py
```

Exit: 0 pass, 1 gate failure, 2 setup error.

## Static mode

Fails if the route is over budget, uses a `menu` step, or names a command ID that no source file in
`src/app` contains. This catches a renamed or removed command.

## Live mode (not yet satisfiable)

Runs `librecam_gui --s10-gate <dir>` offscreen with the time budget, then checks the screenshots
in `out/gate/s10/`: `01_loaded`, `02_solved`, `03_worst_trackers`, `04_fixed`, `05_resolved`.
The app has no `--s10-gate` driver yet (`src/app/main.cpp` takes no arguments), so live mode cannot
pass today; the driver is still to be written. Owner review of the screenshots depends on it.

## Review checklist (once live)

- Each screenshot shows the state its name says.
- The deviation list is sorted worst-first and the fixed tracker has left the top of it.
- Solve RMS in `05_resolved` is no worse than in `02_solved`.
- Estimated values carry the estimated label.
