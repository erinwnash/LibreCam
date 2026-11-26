## USD: Houdini Solaris / Karma, other USD renderers

**Camera.** Sublayer or reference `{{camera_path}}`. Camera prim `/LibreCam/camera`.{{#overscan}} `{{overscan_path}}`
has the overscan camera at the same prim path: load one file, never both.{{/overscan}}

{{#lens}}**Render, data window (Karma).** Karma Render Settings LOP:
- Camera `/LibreCam/camera` (the default `/cameras/camera1` does not exist here and renders black).
- Resolution Mode Manual, {{W}} x {{H}}, pixel aspect 1.
- Data window NDC (the RenderSettings prim's `dataWindowNDC`): `{{ndc}}`.
- Output EXR. Its header should read display window (0, 0) to ({{W1}}, {{H1}}), data window as above.

**Render, crop.** Load `{{overscan_file}}` instead, Resolution {{OW}} x {{OH}}, data window NDC `0 0 1 1`.

**Other USD renderers.** The same `resolution` and `dataWindowNDC` on the RenderSettings prim where the renderer
honours it; otherwise the crop method.
{{/lens}}{{^lens}}**Render.** Karma Render Settings LOP: Camera `/LibreCam/camera`, Resolution {{W}} x {{H}}.
{{/lens}}
