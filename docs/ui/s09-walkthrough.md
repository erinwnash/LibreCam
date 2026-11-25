# Desktop UI walkthrough: the tracking workflow

A headless run of the interactive tracking workflow, saving a screenshot at each step for a person to review. It cannot
run yet: the GUI has no driver mode for it.

## Steps
1. Open a plate.
2. Place a manual tracker (pattern and search boxes).
3. Resize the boxes, set a key, nudge by subpixel steps.
4. Track forward with per-frame feedback and the path drawn.
5. Auto-track around the manual tracks, which stay locked.
6. Clean: find low-confidence tracks, prune, mark invalid ranges.
7. Solve and save.

## Running (once the driver exists)
```
python tools/gate/run_s09_gate.py      # screenshots in out/gate/s09/
```

## What to check
- Each screenshot shows the state its name says.
- Manual tracks survive the auto-track unchanged.
- Pruned tracks are gone from the list and the plate; invalid ranges show on the timeline.
- Estimated values carry the estimated label; colours come from `Theme` only.
