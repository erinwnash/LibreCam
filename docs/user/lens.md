# Lens distortion

A real lens bends straight lines. LibreCam can fit that bend from the tracks, or start from a lens
you measured.

## Without a measurement
Track and Solve fits a lens only when it clearly explains the tracks better than none; the panel says
`ESTIMATED from the tracks` and exports carry that flag. A lens fitted from tracks alone is a guess
from the shot, not a measurement.

Once a lens has been solved (or adjusted), the Distortion page shows its values in the term rows, locked: they are
worked out from the tracks, not typed. **Edit** on a row unlocks one value; it locks again when you click away, and
the lens takes what you typed (solve or refine again to use it with the tracks). Before there is a lens, the rows are
the starting values for the adjustment and can be typed freely.

## With a measured lens
Shoot a flat checkerboard through the lens at several angles, reaching the corners of the frame, then:

```
librecam-grid-check <folder of grid images> --scan --profile-out lens.json
```

It finds the board, calibrates, and writes a profile. The printed report has `params_sigma`: how well
each parameter was pinned. A board that never reached the corners leaves the higher radial terms free,
with a large sigma; shoot again before trusting them.

Load it with **Calc > Load Lens Profile** before solving.

![A solve that started from a measured lens: the panel says solved from a profile and this shot](img/lens-profile.png)

The profile is a **starting point and a soft prior, never the answer**. A lens attaches a little
differently each time and can sit slightly rotated or decentred compared with grid day, so the shot is
allowed to correct it. The status line says how far it moved, in units of how well the calibration knew
each parameter: under 1 the shot agrees; well over 1 the profile is stale for this shot (a re-mounted
lens, or another zoom or focus setting). The stored lens is marked solved, never given.

## Seeing and using the straight picture
**View > Undistorted** shows the plate and its markers with the lens removed.

![The same shot with the lens removed](img/undistorted.png)

For CG work, the Distortion section of the Export tab writes float EXR frames with the lens removed (**Write the
undistorted plate...**), at the plate's size plus the project's **overscan** (set and locked on the Distortion page: pixels on every side, a
percent of the plate, or a final size). Render against them at that size, then **Redistort a Render** puts the lens back at the
plate's own size, so the result lies over the original footage. STMaps follow the same rule: the undistort map is
overscanned, the redistort map is the plate's size ([export.md](export.md)). It refuses to write into the render's own folder, and to redistort a render of
a different size than the plate.
