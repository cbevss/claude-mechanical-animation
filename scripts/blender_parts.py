"""bpy helpers for mechanism rigs: extruded outlines, coil springs, drivers, keyframes, render setup.

Imported by build_mechanism.py and apply_rig.py inside Blender 5.0 or newer (slotted actions).
"""
from __future__ import annotations

import math

import bpy
from bpy_extras import anim_utils
from mathutils import Matrix, Vector
from mathutils.geometry import tessellate_polygon

import spring as spring_math

TAU = 2.0 * math.pi


class RigError(RuntimeError):
    """A rig could not be built the way it was asked for."""


def reset_scene(fps: int, frames: int):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.render.fps = fps
    scene.frame_start, scene.frame_end = 1, frames
    return scene


def material(name: str, colour, metallic: float = 0.0, roughness: float = 0.5, emission: float = 0.0):
    mat = bpy.data.materials.get(name)
    if mat:
        return mat
    mat = bpy.data.materials.new(name)
    shader = mat.node_tree.nodes["Principled BSDF"]
    shader.inputs["Base Color"].default_value = (*colour, 1.0)
    shader.inputs["Metallic"].default_value = metallic
    shader.inputs["Roughness"].default_value = roughness
    if emission:
        shader.inputs["Emission Color"].default_value = (*colour, 1.0)
        shader.inputs["Emission Strength"].default_value = emission
    return mat


def link(obj, parent=None):
    bpy.context.scene.collection.objects.link(obj)
    if parent is not None:
        obj.parent = parent
    return obj


def empty(name: str, location=(0, 0, 0), parent=None):
    obj = bpy.data.objects.new(name, None)
    obj.location = location
    obj.empty_display_size = 0.2
    return link(obj, parent)


def circle(radius: float, centre=(0.0, 0.0), points: int = 48):
    return [(centre[0] + radius * math.cos(TAU * i / points), centre[1] + radius * math.sin(TAU * i / points))
            for i in range(points)]


def bolt_circle(count: int, orbit: float, radius: float, phase: float = 0.0):
    return [circle(radius, (orbit * math.cos(phase + TAU * i / count), orbit * math.sin(phase + TAU * i / count)), 24)
            for i in range(count)]


def capsule(a, b, radius: float, points: int = 16):
    """Outline of a bar with rounded ends from a to b."""
    angle = math.atan2(b[1] - a[1], b[0] - a[0])
    out = []
    for centre, start in ((b, angle - math.pi / 2), (a, angle + math.pi / 2)):
        out += [(centre[0] + radius * math.cos(start + math.pi * i / points),
                 centre[1] + radius * math.sin(start + math.pi * i / points)) for i in range(points + 1)]
    return out


def plate(name: str, outline, thickness: float, mat, holes=(), location=(0, 0, 0), bevel: float = 0.0,
          parent=None):
    """Extrude a 2D outline (with holes) along Z, centred on the object origin."""
    loops = [list(outline)] + [list(h) for h in holes]
    flat = [p for loop in loops for p in loop]
    count, half = len(flat), thickness / 2.0
    verts = [(x, y, half) for x, y in flat] + [(x, y, -half) for x, y in flat]
    triangles = tessellate_polygon([[Vector((x, y, 0.0)) for x, y in loop] for loop in loops])
    faces = []
    for tri in triangles:
        a, b, c = (flat[i] for i in tri)
        if (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]) < 0:
            tri = tri[::-1]
        faces.append(tuple(tri))
        faces.append(tuple(i + count for i in reversed(tri)))
    start = 0
    for number, loop in enumerate(loops):
        n = len(loop)
        area = sum(loop[i - 1][0] * loop[i][1] - loop[i][0] * loop[i - 1][1] for i in range(n))
        outward = (area > 0) == (number == 0)  # outer loop must run CCW, holes CW
        for i in range(n):
            a, b = start + i, start + (i + 1) % n
            if not outward:
                a, b = b, a
            faces.append((a, a + count, b + count, b))
        start += n
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata(verts, [], faces)
    mesh.validate()
    mesh.materials.append(mat)
    obj = bpy.data.objects.new(name, mesh)
    obj.location = location
    if bevel > 0:
        mod = obj.modifiers.new("bevel", "BEVEL")
        mod.width, mod.segments = bevel, 2
        mod.limit_method = "ANGLE"
    return link(obj, parent)


def disc(name: str, radius: float, thickness: float, mat, location=(0, 0, 0), parent=None, bevel=0.0):
    return plate(name, circle(radius), thickness, mat, location=location, parent=parent, bevel=bevel)


def box(name: str, size, mat, location=(0, 0, 0), parent=None, bevel=0.02):
    w, h, d = size
    outline = [(-w / 2, -h / 2), (w / 2, -h / 2), (w / 2, h / 2), (-w / 2, h / 2)]
    return plate(name, outline, d, mat, location=location, parent=parent, bevel=bevel)


def _tube(points, radius: float, sides: int):
    verts = []
    for i, point in enumerate(points):
        p = Vector(point)
        tangent = (Vector(points[min(i + 1, len(points) - 1)]) - Vector(points[max(i - 1, 0)])).normalized()
        radial = Vector((-p.x, -p.y, 0.0)).normalized()
        normal = (radial - tangent * radial.dot(tangent)).normalized()
        binormal = tangent.cross(normal)
        for j in range(sides):
            a = TAU * j / sides
            verts.append(p + (normal * math.cos(a) + binormal * math.sin(a)) * radius)
    faces = []
    for i in range(len(points) - 1):
        for j in range(sides):
            a, b = i * sides + j, i * sides + (j + 1) % sides
            faces.append((a, b, b + sides, a + sides))
    faces.append(tuple(range(sides))[::-1])
    faces.append(tuple((len(points) - 1) * sides + j for j in range(sides)))
    return verts, faces


def coil_spring(name: str, wire: float, diameter: float, active: float, free: float, minimum: float, mat,
                location=(0, 0, 0), sides: int = 10, per_turn: int = 28):
    """Spring along local +Y with a 'compress' shape key: 0 = free length, 1 = `minimum` length.

    Scaling a helix squashes the wire cross-section; a shape key between two true helices does not.
    """
    spring_math.coil_check(wire, diameter, active, free, minimum)

    def build(length):
        points = [(x, y, z) for x, y, z in spring_math.coil_points(wire, diameter, active, length, per_turn)]
        verts, faces = _tube(points, wire / 2.0, sides)
        return [Vector((v.x, v.z, -v.y)) for v in verts], faces  # coil axis Z -> Y

    verts, faces = build(free)
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata(verts, [], faces)
    mesh.materials.append(mat)
    for polygon in mesh.polygons:
        polygon.use_smooth = True
    obj = link(bpy.data.objects.new(name, mesh))
    obj.location = location
    obj.shape_key_add(name="Basis", from_mix=False)
    key = obj.shape_key_add(name="compress", from_mix=False)
    squashed, _ = build(minimum)
    for index, co in enumerate(squashed):
        key.data[index].co = co
    obj["free_length"], obj["min_length"] = free, minimum
    return obj


def add_driver(target, data_path: str, expression: str, variables: dict, index: int = -1):
    """Scripted driver. `variables` maps a name to (id_object, data_path).

    Refuses expressions Blender would truncate or could only run with Python auto-execution on.
    """
    curve = target.driver_add(data_path, index) if index >= 0 else target.driver_add(data_path)
    driver = curve.driver
    driver.type = "SCRIPTED"
    for name, (obj, path) in variables.items():
        variable = driver.variables.new()
        variable.name = name
        variable.type = "SINGLE_PROP"
        variable.targets[0].id = obj
        variable.targets[0].data_path = path
    driver.expression = expression
    if driver.expression != expression:
        raise RigError(f"Blender truncated a {len(expression)} character expression on {target.name}")
    if not driver.is_simple_expression:
        raise RigError(f"not a simple expression, would need auto-run scripts: {expression}")
    return curve


def lookup_driver(target, data_path: str, index: int, expression: str, variables: dict, table):
    """Driver whose own F-curve is a lookup table: the expression gives x, the table gives the value."""
    curve = add_driver(target, data_path, expression, variables, index)
    while len(curve.keyframe_points):
        curve.keyframe_points.remove(curve.keyframe_points[0], fast=True)
    curve.keyframe_points.add(len(table))
    for point, (x, y) in zip(curve.keyframe_points, table):
        point.co = (x, y)
        point.interpolation = "LINEAR"
    curve.update()
    return curve


def write_keys(obj, data_path: str, values, index: int = 0, start: int = 1, interpolation: str = "LINEAR"):
    """One key per frame through the slotted-action API (Action.fcurves was removed in 5.0)."""
    data = obj.animation_data or obj.animation_data_create()
    if data.action is None:
        data.action = bpy.data.actions.new(f"{obj.name}Action")
    if data.action_slot is None:
        data.action_slot = data.action.slots.new(id_type=obj.id_type, name=obj.name)
    bag = anim_utils.action_ensure_channelbag_for_slot(data.action, data.action_slot)
    curve = bag.fcurves.find(data_path, index=index)
    if curve:
        bag.fcurves.remove(curve)
    curve = bag.fcurves.new(data_path, index=index)
    curve.keyframe_points.add(len(values))
    for offset, (point, value) in enumerate(zip(curve.keyframe_points, values)):
        point.co = (start + offset, value)
        point.interpolation = interpolation
    curve.update()
    return curve


def control(name: str, **channels):
    """An empty holding one animated custom property per mechanism input."""
    obj = empty(name)
    for key, values in channels.items():
        obj[key] = float(values[0])
        write_keys(obj, f'["{key}"]', values)
    return obj


def set_origin(obj, world_point):
    """Move an object's origin to a pivot without moving its geometry or its children."""
    if obj.type != "MESH":
        raise RigError(f"{obj.name}: set_origin needs a mesh object")
    if obj.data.users > 1:
        obj.data = obj.data.copy()
    bpy.context.view_layer.update()
    children = [(child, child.matrix_world.copy()) for child in obj.children]
    local = obj.matrix_world.inverted() @ Vector(world_point)
    obj.data.transform(Matrix.Translation(-local), shape_keys=True)
    matrix = obj.matrix_world.copy()
    matrix.translation = Vector(world_point)
    obj.matrix_world = matrix
    bpy.context.view_layer.update()
    for child, world in children:
        child.matrix_world = world


def studio(width: float, centre=(0.0, 0.0), tilt_deg: float = 12.0, samples: int = 24,
           resolution=(640, 360), lens: float = 85.0, background=(0.028, 0.031, 0.038)):
    """Camera framing `width` units around `centre`, two area lights and a CPU Cycles setup."""
    scene = bpy.context.scene
    camera_data = bpy.data.cameras.new("cam")
    camera_data.lens = lens
    camera = link(bpy.data.objects.new("cam", camera_data))
    distance = width * lens / camera_data.sensor_width
    tilt = math.radians(tilt_deg)
    camera.location = (centre[0], centre[1] - distance * math.sin(tilt), distance * math.cos(tilt))
    camera.rotation_euler = (tilt, 0.0, 0.0)
    scene.camera = camera
    for name, offset, energy, size in (("key", (-0.6, 0.55, 0.7), 14.0, 0.35), ("rim", (0.8, -0.1, 0.35), 6.0, 0.2)):
        light = bpy.data.lights.new(name, "AREA")
        light.size = size * width
        light.energy = energy * width * width
        lamp = link(bpy.data.objects.new(name, light))
        lamp.location = (centre[0] + offset[0] * width, centre[1] + offset[1] * width, offset[2] * width)
        direction = Vector((centre[0], centre[1], 0.0)) - lamp.location
        lamp.rotation_euler = direction.to_track_quat("-Z", "Y").to_euler()
    world = bpy.data.worlds.new("world")
    world.node_tree.nodes["Background"].inputs["Color"].default_value = (*background, 1.0)
    scene.world = world
    scene.render.engine = "CYCLES"
    scene.cycles.device = "CPU"
    scene.cycles.samples = samples
    scene.cycles.use_denoising = True
    scene.cycles.seed = 7
    scene.render.use_persistent_data = True  # keeps the scene in memory between animation frames
    scene.render.resolution_x, scene.render.resolution_y = resolution
    scene.render.resolution_percentage = 100
    scene.render.image_settings.file_format = "PNG"
    return camera
