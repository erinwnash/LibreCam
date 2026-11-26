## Comp

{{#lens}}The STMaps are 32-bit float, read as raw data: no colour transform, no premultiply, no resize. Their UV
origin is bottom-left (Nuke's convention); pixels the lens cannot reach are NaN with alpha 0. Renders are undistorted: the redistort map turns them into the plate's
{{W}} x {{H}}; then merge over the plate.

| Render | Before the redistort |
|---|---|
| Crop ({{OW}} x {{OH}}) | Nothing |
| Data window (display {{W}} x {{H}}, data {{OW}} x {{OH}}) | Make the overscan frame: format {{OW}} x {{OH}}, image moved {{l}} px right and {{b}} px up (y up) |

Fusion, Flame and After Effects: render with the **crop** method. How their STMap tools treat a data window is not
documented; a crop render is an ordinary {{OW}} x {{OH}} image everywhere.

**Nuke.** Read the render. Data window only: Crop, box `{{nuke_box}}`, *reformat* on. Then STMap: src = render,
stmap = Read `{{redistort}}` (*raw* on), UV channels `rgb`. Out: {{W}} x {{H}}.

**Fusion** (18 or later). Install the ST-Map fuse (github.com/robinbenito/Fusion-STMap, MIT): `STMap.fuse` into
`Fusion\Fuses` (Resolve: `DaVinci Resolve\Fusion\Fuses`), restart.
- Loader: the render. Loader: `{{redistort}}`, no gamma or colour conversion (in Resolve, colour management off for
  this clip).
- ST-Map (Transform > Distort): Source = render, ST Map = the map. U Channel Red, V Channel Green, Invert U and
  Invert V off. Out: {{W}} x {{H}} (the map's size).
- No plugin: Channel Booleans to copy the map's red and green into the U and V aux channels, then the Texture tool
  (background = map, foreground = render). (unverified)

**Flame** (2025 or later). Batch:
- Import the render. Import `{{redistort}}` with no colour transform (tagged Raw / UV), 32-bit fp.
- STMap node (All Nodes bin): Front = render, STMap = the map. Frame mode **Use Entire Front Frame** (the map is
  smaller than the render and its values cover the render from 0 to 1). Repeat Off. Filter Linear or the default
  Mitchell-Netravali. Out: {{W}} x {{H}} (the map's size).
- Earlier versions: the UVWarp32 Matchbox does the same.

**After Effects.** 32 bpc project, linear working space.
- Import the render. Import `{{redistort}}`; Interpret Footage > Colour: Preserve RGB (no input profile).
- PixMap (wunkolo.itch.io/pixmap, free, 32-bit) or STMapper (aescripts, paid): applied to the map layer, texture
  layer = render, U from Red, V from Green. The map is bottom-up: flip V (PixMap scale V -1; STMapper's flip) if the
  result is upside down. Comp {{W}} x {{H}}. (unverified)

**Check.** `{{undistort}}` on the plate gives the straight plate at {{OW}} x {{OH}}: a crop render, or a data window
render made into the overscan frame, lies exactly over it.
{{/lens}}{{^lens}}No lens: merge the render over the plate as it is.
{{/lens}}
---
Written from each program's documentation. Lines marked (unverified) have not been checked in that program; the
camera values are checked by LibreCam's tests.
