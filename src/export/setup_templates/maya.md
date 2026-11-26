## Maya

**Camera.** Script Editor, MEL tab: `source "{{camera_path}}";` It makes camera `LibreCam` and a locator per point and
sets Render Settings to {{W}} x {{H}}. The film aspect matches the image, so the resolution gate fit does not
matter.{{#overscan}} `{{overscan_path}}` makes the overscan camera (also `LibreCam`) and sets {{OW}} x {{OH}}: use one
or the other.{{/overscan}}

{{#lens}}**Render, data window (Arnold).** Plate camera at {{W}} x {{H}}. Set the render region past the image: Arnold
options `region_min_x` {{dw_x0}}, `region_min_y` {{dw_y0}}, `region_max_x` {{dw_x1}}, `region_max_y` {{dw_y1}} (in
MtoA, the overscan or region settings under Render Settings > Arnold Renderer, by version). The EXR keeps them as the
data window. (unverified)

**Render, crop (any renderer).** Source `{{overscan_file}}` instead; Render Settings {{OW}} x {{OH}}.
{{/lens}}
