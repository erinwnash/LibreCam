## Blender

**Camera.** `blender --python "{{camera_path}}"`, or Scripting > Open > Run Script. It makes the scene camera
`LibreCam`, an empty per point, and sets {{W}} x {{H}} at 100 %, frames {{first}} to {{last}}.

{{#lens}}**Render: crop only.** Cycles and EEVEE cannot write pixels outside the display window. Run
`{{overscan_path}}` instead: same camera, {{OW}} x {{OH}}. Output OpenEXR, Float (Full). Keep the plate camera for
layout over the undistorted plate. Leave Blender's own lens distortion (Movie Clip) off: the lens is in the STMaps.
{{/lens}}
{{#check}}**Check.** `blender --background --python "{{camera_path}}" --python tools/verify/blender_check_export.py --
"{{check_path}}"` prints PASS when every point lands within 0.5 px of the solve.
{{/check}}
