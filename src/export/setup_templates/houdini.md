## Houdini

**Camera.** Python Source Editor: `exec(open(r"{{camera_path}}").read())`. It makes `/obj/LibreCam` (resolution {{W}} x
{{H}}) and a null per point. Nulls do not render: put geometry on them to test.{{#overscan}} `{{overscan_path}}` makes
the overscan camera (also `/obj/LibreCam`, {{OW}} x {{OH}}): use one or the other.{{/overscan}} For Solaris and Karma,
the USD export is the direct route.

{{#lens}}**Render, data window (Mantra).** Plate camera. Add the Overscan render property (`vm_overscan`) to the
camera or ROP: {{mantra_x}} {{mantra_y}} px. It is the same on both sides, so it covers the overscan and may add a few
pixels; comp uses only the box below.

**Render, data window (Karma).** Karma Render Settings, data window NDC `{{ndc}}`, as in the USD sheet.

**Render, crop.** Overscan camera at {{OW}} x {{OH}}.
{{/lens}}
