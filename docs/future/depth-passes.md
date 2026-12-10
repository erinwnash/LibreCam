# Side-loaded depth passes, and a rough scene from depth

Users bring their own depth images (a render's depth pass, a model run elsewhere, stereo, a scan projected into the
camera). LibreCam reads them, shows them and uses them as cues. It bundles and runs no depth model. Everything derived
from a pass is `estimated`.

## Built (2026-11-22)

| Step | What | Code |
|---|---|---|
| 1 Side-load | File > Load Depth Pass Beside the Plate: meaning (Z, ray distance, inverse, relative), unit, "no depth" value, sky cutoff, frame offset. Saved with the project; the files are inputs, so the output guard refuses writes to them. View > Depth pass colours the plate. | `depth_pass.*`, `Session::set_depth_pass` |
| 2 Align | Per frame, a robust scale (and a shift for inverse or relative depth) between the pass and the solved points. Reports the scale over the shot, jumps, a reversed pass and a likely mislabel. Changes nothing in the solve. | `depth_align.*` |
| 3 Cues | Flags tracks whose depth disagrees with the pass, or whose mismatch drifts (a moving-object hint). No track is changed. | `depth_track_cues` |
| 4 Scale sources | Survey distances, the focus distance and the pass's own scale side by side, the best named, disagreement flagged. Nothing is applied to the world. | `scale_sources.*` |
| 5 Rough scene | Aligned depth unprojected through the solved cameras, fused in voxels (seen in 3 or more frames, depth edges left out), ground and up guessed, PLY export. | `depth_fusion.*` |
| 6 Solve term | Opt-in weak term. It helped only with the lens known and weak tracks, and hurt with a mislabelled pass, so it is refused unless the focal length is entered, an earlier solve exists and the alignment check passes. | `depth_term.*` |

The step 2 thresholds (10 % wander, 15 % jump, 15 % poor fit) are estimated, not measured on real plates.

Added 2026-12-10: the rough scene is unprojected through the lens; one frame's pass as a surface (PLY); a scale
source applied to the world (one undo step); the fused cloud shown in the 3D view.

## Not built

- A named EXR channel (the first channel is read), a validity matte, more than one pass per plate.
- A scale inferred from priors (camera height, known object sizes).
- A fused or watertight mesh, colour, a decimated copy for the solve.
- Inverse and relative depth, a drifting scale and first-pass use in the solve term.

## Risks

- **Mislabelled passes** will be the commonest failure; the alignment residual must catch them.
- **Edges, glass, sky, moving objects**: depth from images bleeds and drifts. The rough scene has holes there and says so.
- **Flicker**: passes made frame by frame vary; the scale report shows it, and smoothing is optional.
- **A scale from priors is weak** and must never be shown as measured.
- **The pass's own licence** (whatever made it) is the user's to check; the import dialog should say so.

Every step is measured on the synthetic harness, which renders exact depth, including noisy and wrongly labelled
passes. A real scan, when there is one, replaces the rough scene (`docs/future/lidar-data.md`).
