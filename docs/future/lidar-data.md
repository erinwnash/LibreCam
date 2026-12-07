# LIDAR and scan data: alignment and use in the solve

Status: phase 1 coded on the FRM branch (2026-12-08, not yet built): PLY/XYZ/PTS reading (src/core/scan.cpp), thinning, marked-pair alignment with per-pair residuals, scaled trimmed ICP, Calc > Align world to a set scan, and the Python calls load_scan / align_to_scan. E57, LAS, the viewer, solve terms and the QC overlay are still to do.

## Why it is worth having

A scan of the set is the one input that carries real scale and real geometry. The solve from the plate alone
gets neither: scale is arbitrary unless a survey distance fixes it, and the weak cases (low parallax, a
locked-off or nodal shot, a lateral dolly) cannot separate focal length, distortion and depth. A scan removes
those ambiguities instead of working around them.

What it can do for us, from least to most ambitious:

1. **World and scale.** Align the solved camera and points to the scan once. The scan's axes and units become the
   world (ground, up, metres), so the solve is delivered in the set's own coordinates and every export lines up
   with the scan-derived geometry the other departments already have. This is the survey constraint (PAR-77) with
   thousands of points instead of three.
2. **Absolute check of the solve.** Project the scan into the plate through the solved camera and look at where
   edges and corners land. Residuals across the frame show scale drift, a wrong focal length, and distortion
   that the tracks alone could not show. This is the independent measurement the distortion check wants: a lens
   is believed when the scan agrees, not only when the tracks do.
3. **Constraints in the solve.** Tracked points that sit on a surface are pulled onto the scan (a point-to-surface
   residual, the same kind of term as the surface add-in). With a few such points the focal length of a
   low-parallax shot becomes measurable, which is an open item in the roadmap.
4. **Camera from the scan.** Per-frame pose by matching the plate to the scan (2D features to 3D scan points,
   solved as PnP and then refined), for shots the tracker cannot follow: heavy blur, little texture, long
   occlusions. The scan acts as the map.
5. **Geometry for the rest of the pipeline.** Ground plane and up from the scan, proxy geometry from meshes
   cut from it, depth for occlusion in previews.

## Alignment: how the plate and the scan are brought together

The solved scene is a sparse cloud in an arbitrary similarity (rotation, translation, scale). The scan is dense
and metric. Aligning means finding the similarity between them.

- **Manual, to start.** The user marks a few pairs: a point in the plate (or a solved point) and the same place in
  the scan. Three or more pairs give the similarity in closed form (Umeyama), and the residual per pair says which
  pair was bad. This reuses the alignment tools already in the app (`librecam/alignment.hpp`) and works on any
  scan, with no assumptions about overlap.
- **Refinement by registration.** From a manual or rough start, iterative closest point between the solved
  points (and later the camera frustum's visible scan) and the scan, with scale as a free parameter and a robust
  loss so moving objects do not drag it. Point-to-plane distances where the scan has normals.
- **Automatic start** (later). Global registration from local descriptors and RANSAC when there is no manual
  start. Worth doing only if manual pairs prove to be a bottleneck.
- **Up and units.** Take them from the scan's metadata or the user, never guess. The project is Z up; a scan
  that is Y up or in millimetres is converted at import and the conversion is recorded in the project.
- **Provenance.** A scale or world taken from a scan is `measured` (with the registration residual as its
  uncertainty); one the user aligned by eye is `estimated`, as everything guessed is.

## Using it in the solve

The solver already takes extra named residual terms (`solve_terms.hpp`), so scan information enters as terms and
the pinhole solve stays as it is:

- **Scan-snapped points:** a point-to-surface term for chosen points, weighted by how well the scan is known there.
- **Alignment as a prior:** the similarity to the scan as a soft constraint on the camera path (position, up).
- **Scan reprojection check** in QC: an overlay of the scan's edges or depth discontinuities on the plate, plus
  a number per frame, so a bad alignment or a drifting solve is seen at once.

Whatever the scan says, the tracks keep the last word on the picture and the scan keeps it on scale: when they
disagree the report says so with numbers instead of one silently overriding the other. This is the same rule the
distortion check follows.

## What has to be built

1. **Reading scans.** E57 (the open interchange standard), LAS/LAZ (surveying), PLY and plain text (PTS, XYZ), and
   meshes (OBJ, PLY) as a surface. Libraries to look at first, licences to be checked before anything is added
   (`THIRD_PARTY_NOTICES.md`): libE57Format, LASzip, PDAL, and for registration Open3D or PCL. Nothing is bundled
   without the licence check, and read-only: a scan is an input and the output guard never writes to it.
2. **Handling the size.** A set scan is tens to hundreds of millions of points. It needs a spatial index
   (octree), levels of detail for the viewer, and a decimated copy for the solve. Coordinates must be kept in
   double precision with a local origin: georeferenced scans are millions of metres from zero and lose their
   precision in float.
3. **Viewer.** Show the scan in the 3D view with the solved camera and points, coloured by intensity, height or
   scan colour; clip boxes; and the alignment pairs.
4. **Alignment tools.** The pair-based alignment first, then registration, then the report of residuals.
5. **Solve terms and QC overlay,** as above.
6. **Export.** The aligned scan's frame becomes the export's world, with the up axis and unit stated in the
   report. Scans themselves are not re-exported.

## Order of work

1. Import and view (E57, LAS, PLY), with the double-precision origin handling, and the pair-based alignment
   producing the world and scale. This alone replaces hand-measured survey constraints for most shots.
2. Registration refinement and the alignment report.
3. The scan reprojection check in QC, and the lens check against the scan.
4. Scan-snapped points as solve terms, measured on the synthetic harness (a synthetic scene is its own scan)
   before any real shot.
5. Camera from the scan for the shots the tracker cannot do.

Each step is measured against the synthetic validation harness first: the synthetic scene gives the truth for
alignment error, for the focal length recovered with and without the scan, and for what a wrong alignment does to
the solve.

## Risks and open questions

- **Time difference.** A scan is a moment; plates are shot later. Moved props, people and vegetation are not in
  the scan or are in the wrong place, so registration needs the robust loss and the report must show which
  points disagreed.
- **Scanner and plate do not share a viewpoint.** Occlusion: parts of the set the scan never saw. The check has
  to ignore plate regions with no scan behind them.
- **Registration that looks right and is not.** A symmetric room, a long corridor: the similarity can slide
  along the axis. The residual does not show it; independent pairs do. The tool should say when the geometry is
  degenerate, as the solve does for weak geometry.
- **Memory and time** at scan sizes (see above).
- **Licences** of the readers and of any registration library.
- **Questions for the owner:** where the scans come from (terrestrial scanner, phone depth sensor, photogrammetry
  export), which formats arrive, typical size, whether panorama photos come with them, and whether the first use
  is world and scale (step 1) or camera recovery (step 5).
