# {{title}}: camera and render setup ({{target}})

Written by LibreCam {{version}} with this export. The values are this solve's: do not change them.

| | |
|---|---|
| Plate (display window) | {{W}} x {{H}} |
{{#lens}}| Overscan | left {{l}}, top {{t}}, right {{r}}, bottom {{b}} px: {{OW}} x {{OH}} |
| EXR data window (y down) | ({{dw_x0}}, {{dw_y0}}) to ({{dw_x1}}, {{dw_y1}}); display window (0, 0) to ({{W1}}, {{H1}}) |
{{/lens}}| Focal length | {{focal}} mm |
| Film back | {{fbw}} x {{fbh}} mm, {{fb_state}}{{#overscan}}; overscan camera {{ofbw}} x {{ofbh}} mm{{/overscan}} |
| Frames | {{first}} to {{last}}, {{fps}} fps |
| Lens | {{lens}} |
| Camera file | `{{camera_file}}`{{#overscan}} (plate camera); `{{overscan_file}}` (overscan camera){{/overscan}} |
{{#lens}}| STMaps | `{{undistort}}`: plate to straight {{OW}} x {{OH}}. `{{redistort}}`: straight {{OW}} x {{OH}} to plate {{W}} x {{H}} |
{{/lens}}
{{#lens}}**Workflow.** Render CG undistorted with the overscan, put the lens back in comp with the redistort STMap, merge
over the plate. Two ways to render the overscan:

- **Data window (preferred).** Plate camera at {{W}} x {{H}}; the renderer adds the overscan outside the display
  window. One EXR: display window {{W}} x {{H}}, data window {{OW}} x {{OH}}.
- **Crop.** Overscan camera at {{OW}} x {{OH}}, for renderers that cannot write a data window. The image is simply
  bigger.
{{/lens}}{{^lens}}**Workflow.** No lens was solved: the camera is the plate's own. Render at {{W}} x {{H}} and merge over
the plate.
{{/lens}}
