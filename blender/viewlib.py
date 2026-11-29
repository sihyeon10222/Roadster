"""Render helpers. exec() this inside Blender. Scene units: 1 BU = 1 mm."""
import bpy, math
from mathutils import Vector

def setup_scene():
    sc = bpy.context.scene
    sc.unit_settings.system = 'METRIC'
    sc.unit_settings.scale_length = 0.001
    sc.unit_settings.length_unit = 'MILLIMETERS'
    return sc

def get_col(name):
    c = bpy.data.collections.get(name)
    if not c:
        c = bpy.data.collections.new(name)
        bpy.context.scene.collection.children.link(c)
    return c

def bbox(objs):
    mn = Vector((1e9,)*3); mx = Vector((-1e9,)*3)
    for o in objs:
        for c in o.bound_box:
            w = o.matrix_world @ Vector(c)
            for i in range(3):
                mn[i] = min(mn[i], w[i]); mx[i] = max(mx[i], w[i])
    return mn, mx

VIEWS = {  # name: direction FROM target TO camera
    'side': (0, -1, 0), 'front': (-1, 0, 0), 'rear': (1, 0, 0), 'top': (0, 0, 1), 'bottom': (0, 0, -1),
    'f34': (-1, -0.9, 0.45), 'r34': (1, -0.9, 0.5), 'r34low': (1, -0.8, -0.35), 'high': (-0.6, -0.8, 1.0),
    'f34low': (-1, -0.75, 0.18), 'r34high': (1, -0.7, 0.8), 'fhigh': (-1, 0, 0.9), 'parts': (-0.45, -1, 0.75),
}

def render(path, view='f34', objs=None, ortho=True, res=(1400, 800), margin=1.12, show_only=None, look='tech'):
    """Workbench render of the given objects from a named view. show_only: collection names to show."""
    sc = bpy.context.scene
    objs = objs or [o for o in sc.objects if o.type == 'MESH' and o.visible_get()]
    mn, mx = bbox(objs); ctr = (mn + mx) / 2; size = (mx - mn)
    d = Vector(VIEWS[view] if isinstance(view, str) else view).normalized()
    cam = bpy.data.objects.get('ViewCam')
    if not cam:
        cam = bpy.data.objects.new('ViewCam', bpy.data.cameras.new('ViewCam'))
        sc.collection.objects.link(cam)
    cam.data.type = 'ORTHO' if ortho else 'PERSP'
    cam.data.clip_start = 1; cam.data.clip_end = 100000
    R = size.length
    cam.location = ctr + d * R * 3
    up = Vector((1, 0, 0)) if abs(d.z) > 0.99 else Vector((0, 0, 1))
    q = (-d).to_track_quat('-Z', 'Y')
    cam.rotation_euler = q.to_euler()
    if abs(d.z) > 0.99:
        cam.rotation_euler = (0, 0, -math.pi/2) if d.z > 0 else (math.pi, 0, math.pi/2)
    # fit ortho scale to projected bbox
    bpy.context.view_layer.update()
    inv = cam.matrix_world.inverted()
    xs = []; ys = []
    for o in objs:
        for c in o.bound_box:
            p = inv @ (o.matrix_world @ Vector(c)); xs.append(p.x); ys.append(p.y)
    w = max(xs) - min(xs); h = max(ys) - min(ys)
    # recentre
    off = cam.matrix_world.to_3x3() @ Vector(((max(xs)+min(xs))/2, (max(ys)+min(ys))/2, 0))
    cam.location += off
    asp = res[0] / res[1]
    cam.data.ortho_scale = max(w, h * asp) * margin
    cam.data.lens = 85
    sc.camera = cam
    sc.render.engine = 'BLENDER_WORKBENCH'
    sh = sc.display.shading
    sh.light = 'STUDIO'; sh.color_type = 'MATERIAL'
    sh.show_cavity = look == 'tech'; sh.cavity_type = 'BOTH'
    sh.show_shadows = False; sh.show_object_outline = look == 'tech'
    sh.background_type = 'VIEWPORT'; sh.background_color = (0.03, 0.03, 0.035) if look == 'photo' else (0.22, 0.22, 0.22)
    sc.render.resolution_x, sc.render.resolution_y = res
    sc.render.resolution_percentage = 100
    sc.render.film_transparent = False
    sc.render.image_settings.file_format = 'PNG'
    sc.render.filepath = path
    bpy.ops.render.render(write_still=True)
    return path

def mat(name, rgba):
    m = bpy.data.materials.get(name) or bpy.data.materials.new(name)
    m.diffuse_color = rgba
    return m
