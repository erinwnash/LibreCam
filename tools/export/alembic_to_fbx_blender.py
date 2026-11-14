"""Turn a LibreCam Alembic file into an FBX with your own copy of Blender.

    blender --background --python tools/export/alembic_to_fbx_blender.py -- camera.abc camera.fbx

LibreCam does not write or bundle FBX (the FBX SDK is proprietary and was ruled out). This script
only drives Blender's own Alembic importer and FBX exporter. It has not been run by the project:
no Blender is installed on the development machine. See docs/export/fbx-recipe.md.
"""
import sys


def main(argv):
    if "--" not in argv or len(argv) - argv.index("--") != 3:
        print("usage: blender --background --python alembic_to_fbx_blender.py -- in.abc out.fbx")
        return 2
    source, target = argv[argv.index("--") + 1:]

    import bpy  # only available inside Blender

    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.wm.alembic_import(filepath=source, as_background_job=False)
    scene = bpy.context.scene
    frames = [fc.range() for obj in scene.objects if obj.animation_data and obj.animation_data.action
              for fc in obj.animation_data.action.fcurves]
    if frames:
        scene.frame_start = int(min(f[0] for f in frames))
        scene.frame_end = int(max(f[1] for f in frames))
    # Plain camera and empties: no mesh export, bake the animation so every frame is a key.
    bpy.ops.export_scene.fbx(
        filepath=target,
        use_selection=False,
        object_types={"CAMERA", "EMPTY"},
        bake_anim=True,
        bake_anim_use_all_actions=False,
        bake_anim_step=1.0,
        axis_forward="-Z",
        axis_up="Y",
    )
    print("wrote", target)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
