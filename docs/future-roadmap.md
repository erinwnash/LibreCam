# Future roadmap

A plain running list of work beyond the first build alpha. It is not a work-order queue: nothing here
is scheduled. Add new items at the end of the relevant section, or add
a section. Each item says what it is, why it waits, and what it depends on.

Dated entries are the owner's direction at the time.

## Input and output

- **Movie decoding and preview-movie encoding** (tabled 2026-11-11). Most tracking is done on frames, so
  plates are image sequences for now. FFmpeg is signed off: LGPL-only build, linked dynamically, notices
  shipped (`THIRD_PARTY_NOTICES.md`). Builds on the image source. Detailed requirements:
  `docs/future/movie-decoding.md`.
- **Nuke scene (.nk) export for several Nuke versions** (2026-11-11). One export per target version,
  each version with its own golden file checked against a scene the owner supplies; unchecked
  versions are marked `unverified`. Tracker nodes from the selected trackers or all of them. Planned
  in the export module. Plain tracker and point data (CSV, Nuke-compatible ASCII, PLY and others) already exist
 .
- **Side-loaded depth passes, and a rough scene and set from depth after the solve** (2026-11-21, owner's
  direction). Users load their own depth images beside the footage, made however they like (a render's depth
  pass, a model run elsewhere, stereo, a scan projected into the camera), as depth cues: an overlay, flags where a
  track disagrees with the depth, help separating moving objects, and later a weak constraint for low-parallax
  shots. The aim is a rough lidar-like estimate of the scene and set after the solve: unproject the depth through
  the solved camera, fuse it over the frames, export a rough point cloud, mesh, ground plane and proxy geometry.
  The scale comes from the best source available, reported side by side: survey distances first, then a known
  focal plane distance (the in-focus region is at the focus distance), then the depth pass's own metric scale,
  then a likely scale inferred from the tracking and the lens (weak, always labelled a guess). LibreCam ships and
  runs no depth model. Depends on the survey constraints and, for a real scan to replace the estimate, the
  scan work below. Phasing, risks and the synthetic-harness oracle: `docs/future/depth-passes.md`.
- **Further export formats** as asked: other compositors, DCCs and point-cloud formats.
- **Linear keys in the package scripts** (2026-11-24, owner's direction). The Maya, Blender and Nuke exports key the
  camera every frame with the package's default spline interpolation, which can overshoot slightly between frames;
  motion blur samples between frames, so linear keys (or an option for them) would follow the solved path exactly.
  USD and Alembic are unaffected (one sample per frame, interpolated linearly by the reader). **Done on the FRM branch (2026-12-08):**
  linear keys by default in Maya, Blender, Houdini and Nuke, `"keys": "spline"` for the old behaviour.

## Solving

- **Zoom and focus breathing in the undistorted plate (0.0.4).** The undistort disk cache and the QC undistorted
  view use one lens and one camera for the whole shot, so on a zoom or a focus pull every frame but one is
  undistorted with the wrong map. They need a map per frame (or per distinct focal length and focus), keyed and
  cached like the single one (`Session::undistort_frame`), the way the lens export already writes a map per frame.
  **Done on the FRM branch (2026-12-08):** the zoom curve is kept with the project after a solve; the undistorted
  view and the disk cache use a map per focal length; every exporter keys the focal length on a zoom.

- **Reliable focal length for low-parallax shots.** With almost no camera translation the focal length
  cannot be recovered from the points (measured 1.5% error, and the reported uncertainty is far too
  small there). The weak-geometry warnings are raised; the estimate and its uncertainty need work
  (degenerate-motion handling). Metadata priors and the focal initialiser are the first
  places to look.
- **Minimal solvers for focal length plus radial distortion** to seed the unknown-lens pipeline
  (Hruby et al. CVPR 2023, Nakano ICCV 2023, Ornhag et al. WACV 2021). Would replace or extend the
  two-view focal initialisation. Measure on the S04 gate.
- **Square-root bundle adjustment and related reduced-system methods** (RootBA, CVPR 2021; Power
  Bundle Adjustment, CVPR 2023, both cited from memory and to be verified) for the GPU solver and
  large shots. Relevant to the S13 scale work.
- **Larger lens candidate sets** in the `thorough` solve profile, including the smooth warp.
- **Frame pairs chosen by parallax in the global strategy** (2026-11-24, owner's direction). The global strategy
  pairs frames at fixed strides up to 21, tuned on synthetic handheld shots. On a slow, steady move the parallax at
  those strides is far too small for a two-view fit (a real 223-frame plate: 0.02 deg at stride 1, 0.42 at 21,
  1.1 at 55, 2.0 at 100), so nearly every pair is refused and the first pass places only a handful of frames. Pick
  each frame's partners by measured parallax instead (look further ahead until about a degree), as keyframe-based
  global solvers do. Until then `solve_shot` (auto) checks a global solve that places under half the shot against
  the incremental one and keeps the better, so such shots still solve. Vet on that plate: frames placed by the
  first pass, final rms, and the camera against the incremental solve. **Coded on the FRM branch (2026-12-08), not yet vetted on that plate.**
- **LIDAR and scan data: alignment and use in the solve** (2026-11-21, owner's request). A scan of the set
  carries real scale and geometry, which the plate alone cannot give. First use: align the solved scene to
  the scan (marked point pairs in closed form, then registration) so the world, up and scale come from the
  set. Then a scan reprojection check in QC (also an independent check of the lens), scan-snapped points as
  solve terms (which also bears on the low-parallax focal length item above), and later the camera recovered
  from the scan for shots the tracker cannot follow. Readers (E57, LAS/LAZ, PLY) and registration libraries
  need licence checks first; scans are read-only inputs. Depends on the alignment tools, the survey
  constraints and the solve terms that exist now, and on handling very large clouds (octree, double
  precision origin). Discussion, phasing and risks: `docs/future/lidar-data.md`.

## Optional neural and ML features

Rules: optional plugins, never in the solve path, outputs are proposals marked `estimated`, no weights
bundled, no non-commercial licences, every feature measured against the classical baseline on a
corpus with truth and never allowed to make the baseline worse. Inference runtime behind the plugin
boundary (for example ONNX Runtime, MIT). Model licences are checked before a model is even listed.

In order of expected value for the risk:

1. **Automatic mattes for autotrack regions.** A segmentation model proposes masks for people,
   vehicles and sky; the result is a stored matte sequence the user edits (as autotrack mattes are today).
2. **Hard-shot correspondences.** Learned feature matchers and point trackers to seed two-view
   initialisation, cross wide baselines and bridge occlusions or blur. Sub-pixel positions still come
   from the classical refinement.
3. **Single-image priors.** Predicted focal length, gravity direction and rough distortion as wide
   priors with `estimated` provenance, checked for calibration like the S04 gate.
4. **Track and range reliability proposals.** A small model over track features (quality scores,
   forward-backward error, texture) ranking which tracks and ranges to suggest gating.
   Proposals only.
5. **Shot analysis** suggesting a fast or thorough profile; mostly rules, ML optional.
6. **Denoise and deblur proxies** for finding matches. Never used for the measured positions.
7. **Surface suggestions** from monocular depth or normals for the surface add-in.

Depth models and their licences (assessed 2026-11-21, from the licence files and model cards; not legal advice):

- **Depth Pro 2 (Apple): not usable.** The code licence is a custom Apple licence (not OSI; a "personal,
  non-exclusive" grant, subcomponents listed separately). The weights licence (`LICENSE_MODEL`, "Apple Machine
  Learning Research Model License") limits use to "non-commercial scientific research and academic
  development" and excludes "product development or use in any commercial product or service". Model
  derivatives (fine-tunes) carry the same limit, the grant is revocable, and it is silent on outputs, so
  depth maps for commercial work are not authorised. Do not bundle, depend on, or steer users to it. Even
  evaluating it for LibreCam is arguably product development; ask counsel before running it at all.
- **Candidates to check before anything is added (each licence is the weights' own, read from the model card):**
  Depth Anything V2 Small (Apache-2.0; the Base and Large checkpoints are CC-BY-NC-4.0 and excluded);
  MoGe-2 (code MIT, DINOv2 part Apache-2.0; weights said to be MIT, unverified); older permissive
  monocular models (MiDaS, DPT: MIT) as a baseline. Run any of them behind the plugin boundary, never in the
  solve path, outputs `estimated`, and measured against the classical baseline first (rules above).

Not planned: learned replacements for bundle adjustment, covariance or the gates; anything that moves
or deletes tracks without the user.

Later: dense reconstruction, meshing and optional depth estimation as plugins, each with a model-weight
licence review.

## Pipeline integration

A studio's production-tracking system should be able to set where a shot's files go and what they are called,
from a plugin, without a rebuild. Today a script can only drive a headless `librecam.Session` (open, track, solve,
save, export with a `"name"` and a folder); the Script console works on a copy of the project, so it cannot change
the open window. To make a real pipeline plugin possible (2026-11-26):

1. **Python plugin loader.** Bind the plugin host (`docs/sdk/README.md`) so a Python file can add a menu item and a
   panel (pick the shot or task) and register hooks: on open, on save, before export, after export.
2. **Project pipeline settings.** A block in the project with the save folder, the export folder and a name template
   (`{shot}_{task}_v{version:03}` and the like). The Export panel reads it as its defaults, a plugin sets it, and
   what was filled in from a template is shown as such.
3. **Scripts on the live session.** Scripts and plugins act on the open project (with undo), not a copy.
4. **Wider bindings.** Camera and lens get/set, export profiles and the menu commands by id, so a plugin can do
   what the window does (the ledger in `docs/api/command_parity.json` is the checklist).

## Interface

- Most use will be in the GUI, so the CLI stays small and lightly tested (owner direction, 2026-11-11).
- Everything the GUI does stays scriptable from Python; the export functions and profiles need
  their bindings as the UI grows.

## Built on the FRM branch (2026-12-08; coded and unit-tested in source, not yet built or run)

The owner asked for the roadmap and a feature list to be built in the FRM worktree, as LibreCam's
own work, code first with no build. Everything below needs the build pass, the tests run, and the tracking and solver
changes vetted against the old code on the owner's real plate before it ships.

- **Hard-surface tracking.** Rigid objects are refined after the structure-from-motion: frames placed by PnP, a
  robust bundle adjustment with outliers set aside and gate proposals, known object points (a survey or CAD of the
  part) that fix scale and place a part its tracks alone cannot, and lost trackers looked for where the object's
  motion carries them (`rigid_object.hpp`). Flat surfaces (a screen, a sign, a wall) are solved as a plane in 2D
  with no camera solve: per-frame homographies carried through tracks that come and go, refined together, a corner
  pin out to Nuke (`planar_group.hpp`). Solved moving objects now export with the camera to Maya, Blender, Houdini
  (keyed transform, points parented) and Nuke (an Axis per object).
- **Live connection and MCP.** Scripts > Live Connection: a localhost-only JSON-RPC socket with a token, off by
  default, driving the open window (status, project, track, solve, export, pipeline settings, objects, planes, every
  menu command by path, a window grab). `tools/live/librecam_live.py` (client) and `tools/live/librecam_mcp.py`
  (MCP server with an opt-in persistent Python session). `docs/live/README.md`; listed in `docs/privacy.md`.
  This covers pipeline item 3 in part (the open project, not a copy; undo only where the menus have it).
- **Pipeline settings** (pipeline item 2): save and export folders and a name template kept with the project, the
  Export panel's defaults, settable from Python and the live connection.
- **COLMAP export** (cameras, images, points3D text, undistorted when a lens is solved) and **PLY proxy meshes**.
- **ML plugin boundary and head tracking.** Scripts > ML Plugins runs an installed landmarks plugin (a separate
  process; no model or weights shipped). Plugins whose code or weights licence is not permissive are refused before
  listing. Landmarks come in as estimated trackers in their own object group, with the plugin's template as known
  points, so the rigid solve tracks a head (`docs/ml/plugins.md`).
- **Camera tables.** `tools/db/import_camera_table.py` imports an outside camera database behind the same licence
  gate, every figure estimated.
- **Transform manipulator.** Move, rotate and scale handles on proxies in the 3D view, in world, local or view
  space, with snapping; Q, W, E and R as in the 3D packages.

- **Deforming objects and rotomation** (branch `feat/deform-rotomation`, 2026-12-09). A face as an object group
  solved in two layers: its rigid motion (the hard-surface solve, with a landmarks template as known rigid points)
  plus a few shared modes of deformation weighted per frame, the depth of the deformation reported as estimated
  (`deform_object.hpp`). Rigs of joints with offsets, locked axes and limits, fitted to the trackers bound to them
  with the animator's keys held and unmeasured joints reported (`articulated.hpp`). Calculate > Deforming Objects
  and Rotomation, and Python (`docs/user/rotomation.md`). Still to do: posing the rig in the viewer, export of the rig to the 3D packages and of the deforming points as a
  point cache, and a test on a real plate.
- **Markerless mocap alignment** (same branch, 2026-12-09). A skeleton clip from a learned capture tool (BVH, or
  joint positions as LibreCam mocap JSON; `tools/mocap/npz_to_librecam.py` converts NumPy archives) put onto the
  tracks through the solved camera: the similarity and the time offset (searched, then to a fraction of a frame), as
  a world clip or riding the camera, with an optional smooth drift correction; trackers bound to joints by hand or
  found from where the clip puts its joints; the skeleton drawn over the plate; an aligned BVH and joint JSON in the
  camera exports' axes (`mocap_align.hpp`, `docs/user/mocap.md`). Added 2026-12-10: per-joint refinement against the
  tracks with planted feet held (`mocap_refine.hpp`), the model's 2D joints as bound points, a USD skeleton export,
  and a synthetic demo shot. Still to do: a test on a real tracker's output and plate, the skeleton in the 3D view,
  retargeting a clip onto a rotomation rig (keys and all; the refinement is its own solver and does not make one),
  moving a kept alignment when the world is rescaled or re-levelled (align again for now).

Also built: COLMAP masks from the exclusion matte; set-scan alignment, phase 1 (docs/future/lidar-data.md). Still open from the list: Nuke Tracker nodes (syntax unverified without a golden scene), movie decoding,
LIDAR alignment, the solver research items, more ML plugin kinds (mattes, correspondences).

## Open questions

- Which Nuke versions to support first, and where the golden `.nk` scenes come from.
- Which learned models pass the licence rule (check each one's weights, not just its code).
