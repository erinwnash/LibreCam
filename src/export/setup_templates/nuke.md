## Nuke ({{nuke_kind}})

**Open** `{{camera_path}}`. `LibreCam_camera` is the solve (plate camera, {{W}} x {{H}}).

{{#lens}}**Render.** Built in: connect the plate to `plate_in` (the undistort STMap makes the straight plate,
{{OW}} x {{OH}}). The scene renders through `LibreCam_render_camera` (the camera, film back grown to the overscan) at
format `LibreCam_overscan` ({{OW}} x {{OH}}); `redistort_render` puts the lens back at {{W}} x {{H}}. Merge it over
the plate. Renders from other packages go through the same redistort (below).
{{/lens}}{{^lens}}**Render.** ScanlineRender through `LibreCam_camera` at {{W}} x {{H}}; merge over the plate.
{{/lens}}
{{#check}}**Check.** Script Editor: run `tools/verify/nuke_check_export.py`. It reads `{{check_file}}` and reports PASS
when every point lands within 0.5 px of the solve.
{{/check}}
