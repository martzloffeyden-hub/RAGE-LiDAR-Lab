"""Create two original skinned parts with separately attached bound geometry."""

import json
from math import cos, radians, sin
from pathlib import Path
import sys

import bpy
from mathutils import Vector


TET_POINTS = ((-.12, 0, 0), (.12, 0, 0), (0, .22, 0), (0, .05, .16))


def geometry(name, locations):
    vertices, faces = [], []
    for center in locations:
        start = len(vertices)
        vertices += [center + Vector(p) for p in TET_POINTS]
        faces += [[start + i for i in face] for face in ((0, 2, 1), (0, 1, 3), (1, 2, 3), (2, 0, 3))]
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata(vertices, [], faces)
    mesh.update()
    return mesh


def make_fixture(name):
    arm = bpy.data.objects.new(name, bpy.data.armatures.new(name))
    bpy.context.collection.objects.link(arm)
    arm.sollum_type = SollumType.FRAGMENT
    bpy.context.view_layer.objects.active = arm
    arm.select_set(True)
    bpy.ops.object.mode_set(mode="EDIT")
    root = arm.data.edit_bones.new("chassis")
    root.head, root.tail = (0, 0, 0), (0, .40, 0)
    joint = arm.data.edit_bones.new("lab_knuckle")
    joint.head, joint.tail = (0, 1, 0), (0, 1.4, 0)
    joint.parent = root
    bpy.ops.object.mode_set(mode="OBJECT")
    bones = ("chassis", "lab_knuckle")
    locations = (Vector((0, 0, 0)), Vector((0, 1, 0)))
    for bone in bones:
        arm.data.bones[bone].sollumz_use_physics = True

    drawable = create_empty_object(SollumType.DRAWABLE, name + "_render")
    drawable.parent = arm
    mesh = geometry(name + "_skin", locations)
    skin = create_blender_object(SollumType.DRAWABLE_MODEL, mesh.name, mesh)
    skin.parent = drawable
    skin.sz_lods.get_lod(LODLevel.HIGH).mesh = mesh
    skin.sz_lods.active_lod_level = LODLevel.HIGH
    mesh.materials.append(create_shader("default.sps"))
    uv = mesh.uv_layers.new(name="UVMap 0")
    colors = mesh.color_attributes.new(name="Color 1", type="BYTE_COLOR", domain="CORNER")
    for loop in mesh.loops:
        p = mesh.vertices[loop.vertex_index].co
        uv.data[loop.index].uv = (p.x + .5, p.y + p.z)
        colors.data[loop.index].color = (1, 1, 1, 1)
    for i, bone in enumerate(bones):
        skin.vertex_groups.new(name=bone).add(list(range(4 * i, 4 * i + 4)), 1.0, "REPLACE")
    skin.modifiers.new("Fixture", "ARMATURE").object = arm

    composite = create_empty_object(SollumType.BOUND_COMPOSITE)
    composite.parent = arm
    for i, bone in enumerate(bones):
        bounds_mesh = geometry(bone + "_proxy", [locations[0]])
        proxy = create_blender_object(SollumType.BOUND_GEOMETRY, bounds_mesh.name, bounds_mesh)
        proxy.parent = composite
        bounds_mesh.materials.append(create_collision_material_from_index(0))
        proxy.child_properties.mass = (20.0, 3.0)[i]
        add_child_of_bone_constraint(proxy, arm, bone)
    bpy.context.view_layer.update()


def evaluated_vertices(obj):
    evaluated = obj.evaluated_get(bpy.context.evaluated_depsgraph_get())
    return [evaluated.matrix_world @ v.co for v in evaluated.data.vertices]


def clear_scene():
    for obj in list(bpy.context.scene.objects):
        bpy.data.objects.remove(obj, do_unlink=True)


def verify(dest):
    name = "lab_articulated_proxy"
    make_fixture(name)
    status = bpy.ops.sollumz.export_assets(
        directory=str(dest), direct_export=True, use_custom_settings=True, target_formats={"NATIVE"},
        target_versions={"GEN8"}, limit_to_selected=True, export_ytyps=False, export_ymaps=False,
        export_ytds=False)
    yft = dest / (name + ".yft")
    assert status == {"FINISHED"} and yft.read_bytes()[:4] == b"RSC7"
    clear_scene()
    assert bpy.ops.sollumz.import_assets(
        directory=str(dest), files=[{"name": yft.name}], import_as_asset=False) == {"FINISHED"}
    arm, = [o for o in bpy.context.scene.objects if o.sollum_type == SollumType.FRAGMENT]
    skin_parts = [o for o in bpy.context.scene.objects if o.sollum_type == SollumType.DRAWABLE_MODEL]
    proxies = {}
    for obj in bpy.context.scene.objects:
        if obj.sollum_type == SollumType.BOUND_GEOMETRY:
            constraint = get_child_of_constraint(obj)
            assert constraint is not None and constraint.target == arm
            proxies[constraint.subtarget] = obj
    assert set(proxies) == {"chassis", "lab_knuckle"}
    assert abs(proxies["chassis"].child_properties.mass - 20) < .001
    assert abs(proxies["lab_knuckle"].child_properties.mass - 3) < .001
    objects = {"render": skin_parts, **{bone: [proxy] for bone, proxy in proxies.items()}}
    rest = {name: [v for obj in parts for v in evaluated_vertices(obj)] for name, parts in objects.items()}
    root_points = [Vector(p) for p in TET_POINTS]
    child_points = [v + Vector((0, 1, 0)) for v in root_points]
    expected_rest = {"render": root_points + child_points, "chassis": root_points, "lab_knuckle": child_points}
    p = arm.pose.bones["lab_knuckle"]
    p.rotation_mode = "XYZ"
    angle = radians(18)
    p.location = Vector((.12, 0, 0))
    p.rotation_euler.z = angle
    bpy.context.view_layer.update()

    def moved(v):
        x, y, z = v.x, v.y - 1, v.z
        return Vector((x * cos(angle) - y * sin(angle) + .12,
                       x * sin(angle) + y * cos(angle) + 1, z))

    output = {"bone_count": len(arm.data.bones), "proxy_count": len(proxies), "render_parts": len(skin_parts),
              "pose_translation_m": .12, "pose_rotation_deg": 18}
    for role, parts in objects.items():
        actual = [v for obj in parts for v in evaluated_vertices(obj)]
        assert len(actual) == len(rest[role]) and len(actual) >= 4
        child_vertices = sum(v.y > .5 for v in rest[role])
        valid_partition = {"render": 4 <= child_vertices <= len(actual) - 4,
                           "chassis": child_vertices == 0,
                           "lab_knuckle": child_vertices == len(actual)}
        assert valid_partition[role], (role, [tuple(v) for v in rest[role]])
        pairs = list(zip(rest[role], actual))
        errors = [(moved(before) - after).length if before.y > .5 else (before - after).length
                  for before, after in pairs]
        expected = expected_rest[role]
        rest_error = max(max(min((a - b).length for b in other) for a in points)
                         for points, other in ((rest[role], expected), (expected, rest[role])))
        output[role] = {"max_rest_error_m": rest_error, "max_error_m": max(errors),
                        "max_motion_m": max((before - after).length for before, after in pairs)}
        assert rest_error < 0.00001, (role, output[role])
        assert output[role]["max_error_m"] < 0.00001, (role, output[role])
    assert output["chassis"]["max_motion_m"] < 1e-7 and output["lab_knuckle"]["max_motion_m"] > .1
    (dest / "roundtrip.json").write_text(json.dumps(output, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(output), flush=True)


if __name__ == "__main__":
    output_directory = Path(sys.argv[sys.argv.index("--") + 1]).resolve()
    output_directory.mkdir(parents=True, exist_ok=True)
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.preferences.addon_enable(module="Sollumz")
    from Sollumz.sollumz_properties import LODLevel, SollumType
    from Sollumz.tools.blenderhelper import (add_child_of_bone_constraint, create_blender_object,
                                            create_empty_object, get_child_of_constraint)
    from Sollumz.ydr.shader_materials import create_shader
    from Sollumz.ybn.collision_materials import create_collision_material_from_index
    verify(output_directory)
