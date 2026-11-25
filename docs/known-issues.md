# Known issues

Problems known in the current release (0.0.1), with what to do about them. Report others through the issue tracker
(see the README); attach the file from **Help > Report a Problem...**.

## Platforms

- **Windows is a portable zip, lightly tested.** It is not code-signed, so SmartScreen may warn on first run. There
  is no installer yet. The unit tests have not been run on the Windows build; only a smoke run and a synthetic
  track and solve were done. If it will not start, install the Microsoft Visual C++ Redistributable (x64).
- **macOS is not built yet.**
- **Plates must be image sequences.** Movie files (MOV, MP4) are not read yet; convert them to an EXR, DPX, TIFF or
  PNG sequence first.

## Tracking

- **A point that runs off the edge of the frame can be "picked up again" at the edge.** When a point leaves the
  picture and tracking carries on past it, the pick-up step can accept a match pinned at the frame's edge on a few
  later frames. Those frames are wrong. Put an **End** key on the last good frame of a point that leaves the
  picture (or switch the bad frames off). A stricter rule was tried and made other edge cases worse, so it is not in
  this release.
- **A track that slowly slides off its feature is not flagged.** If a point drifts onto a neighbouring feature while
  still fitting the solve well, its error stays low and nothing points it out. Watch long tracks over busy texture
  and switch off the stretch where they slide.
- **Projects tracked before 2026-11-24** may show single dead frames between good ones (a mark that jumps for one
  frame). They now show in place; to mend them, right-click the points and use **Fill Dead Frames**, or track
  them again.

## Solving

- **The global solve strategy is weak on slow, steady camera moves.** It compares frames at most 21 apart, and on a
  slow move there is too little parallax there, so its first pass places only a few frames. The solve now checks
  such a result against the incremental strategy and keeps the better one, so the shot still solves; it just takes
  longer. A proper fix (pairing frames by parallax) is on the roadmap.
- **Focal length is unreliable on low-parallax shots.** With almost no camera translation the focal length cannot
  be recovered from the points, and the reported uncertainty is too small. Enter the focal length when it is known.
- **Lens distortion solved from the tracks is an estimate**, not a measurement, and is labelled as such. Use a lens
  grid or a known profile for work that needs it exact.

## Export

- **The Nuke exports are unverified.** No scene saved by Nuke has been compared with them yet. The classic 3D
  script and, above all, the Nuke 15+ script (its GeoImport node) should be checked against the plate before use.
- **The Maya, Blender and Houdini scripts have not been run inside those applications.** Check the camera against
  the plate.
- **Camera keys in the package scripts use the package's spline interpolation**, which can overshoot a tiny amount
  between frames; motion blur follows that curve. USD and Alembic are not affected.
- **The 0.0.1 builds export upside down** (USD, Alembic, Nuke, Maya, Houdini, Blender): the camera is below the
  ground. The fix missed the 0.0.1 tag; it is in the next release. Export again with that.
- **STMaps from 0.0.1 and earlier are flipped top to bottom in compositors**: their green counted from the top, and
  compositors read it from the bottom. Write them again with the next release. The OFX plugin was never affected.
- **Refine in 0.0.1 and earlier could move the lens centre** even with *Lens centre: Fixed*, so repeated refines
  walked it off the middle. Check **Calc > Camera details**; after upgrading use **Calc > Reset lens centre to the middle**, then solve again.
- **STMaps written beside a Nuke script before 2026-11-24 have no overscan**, whatever the Export tab said, so the
  undistorted plate is cropped and a redistort cannot restore its edges. Export them again: the maps now use the
  Export tab's overscan, and the tab shows how much the lens needs to keep every plate pixel.
