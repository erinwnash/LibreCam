## Alembic

**Camera.** Import `{{camera_path}}` (camera, points and locators laid out as the USD export). Alembic carries no
render resolution: set {{W}} x {{H}}. After import, confirm focal length {{focal}} mm and film back {{fbw}} x {{fbh}}
mm (Alembic stores centimetres; the importer converts).{{#overscan}} `{{overscan_path}}` is the overscan camera: film
back {{ofbw}} x {{ofbh}} mm, resolution {{OW}} x {{OH}}.{{/overscan}}

{{#lens}}**Render.** Data window where the renderer supports it (the values above; the Maya, Houdini and USD sheets
give Arnold, Mantra and Karma), else the crop method with the overscan camera.
{{/lens}}
