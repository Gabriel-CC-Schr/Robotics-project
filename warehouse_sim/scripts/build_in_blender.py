"""Run in Blender's Scripting workspace to recreate warehouse geometry.
Open this script in Blender, then press Run Script; save warehouse.blend.
It reads ../geometry_manifest.json from the packaged project folder.
"""
from pathlib import Path
import json
import bpy

# Locate the project folder automatically when loaded as a Blender text file.
# If running from an unsaved internal Blender text editor, set PROJECT_ROOT
# to the extracted warehouse_sim folder instead.
PROJECT_ROOT = Path(__file__).resolve().parents[1]
manifest_path = PROJECT_ROOT / 'geometry_manifest.json'
if not manifest_path.exists():
    raise FileNotFoundError(f'Expected geometry_manifest.json at {manifest_path}. Set PROJECT_ROOT explicitly.')
manifest=json.loads(manifest_path.read_text(encoding='utf-8'))

bpy.ops.object.select_all(action='SELECT')
bpy.ops.object.delete(use_global=False)
for collection in list(bpy.data.collections):
    if collection.name != 'Collection':
        bpy.data.collections.remove(collection)

collections={}
materials={}
for part in manifest['objects']:
    group=part['group']
    if group not in collections:
        c=bpy.data.collections.new(group)
        bpy.context.scene.collection.children.link(c)
        collections[group]=c
    rgba=tuple(part['rgba'])
    if rgba not in materials:
        mat=bpy.data.materials.new(name=f'Material_{len(materials):02d}')
        mat.diffuse_color=rgba
        materials[rgba]=mat
    bpy.ops.mesh.primitive_cube_add(size=1, location=part['xyz'])
    obj=bpy.context.object
    obj.name=f"{group}__{part['name']}"
    obj.dimensions=part['size']
    bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
    obj.data.materials.append(materials[rgba])
    for collection in tuple(obj.users_collection):
        collection.objects.unlink(obj)
    collections[group].objects.link(obj)

bpy.context.scene.unit_settings.system='METRIC'
bpy.context.scene.unit_settings.scale_length=1
bpy.context.scene.render.engine='BLENDER_EEVEE_NEXT'
# Keep source geometry independent of Gazebo: SDF world is built with the
# separate build_warehouse.py script from identical geometry_manifest.json.
print('Created', len(manifest['objects']), 'warehouse geometry parts')
print('Save this scene as warehouse.blend. Export not required to test Gazebo SDF.')
